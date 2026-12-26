//! Bounded CBMC (`cargo kani`) formal verification suite for `miser`.

use crate::battery::{is_battery_safe_for_flash_write, BatteryChemistry, BatterySamplerPolicy};
use crate::claim_window::ClaimWindow;
use crate::clocks::{
    clamp_sleep_clock_ppm, plan_sleep_clocks, BoardClocks, LowFreqClockDiscovery, SleepClockState,
    XtalProbeOutcome, MAX_SLEEP_CLOCK_PPM, MIN_SLEEP_CLOCK_PPM, RTC_CLOCK_RETENTION_WORDS,
};
use crate::dormant::{DormantPeripheral, PeripheralDormancy, RailGateError, RailPowerGate};
use crate::lease::{
    AtomicSlotGuard, ExclusiveOwner, PortableExclusiveOwner, MAX_ATOMIC_SLOT_GENERATION,
};
use crate::pins::{PinError, PinReservationSet, PIN_UNUSED};
use crate::retention::{RetentionError, RtcBlockTag, RtcRetentionSlot};
use crate::rtc_margin::{
    CalibratedGuardState, Confidence, Coverage, RtcMarginEstimator, RtcPolicy,
    CALIBRATED_GUARD_HARD_EXPIRY_US, CALIBRATED_GUARD_REFRESH_US, CALIBRATED_GUARD_RETRY_US,
    RC_CALIBRATED_FLOOR_PPM, RC_STOCK_FALLBACK_PPM, RTC_MARGIN_PAYLOAD_WORDS,
};
use crate::sleep_lock::SleepLock;
use crate::sleep_plan::{
    AdaptivePollCadence, IdleSleepTracker, InputPull, PowerLatchMode, PowerRailConfig,
    ResolvedDigitalInput, SleepHoldPin, SleepPinPlan, MAX_DIGITAL_INPUTS, MAX_SLEEP_HOLD_PINS,
};
use crate::storage::{
    plan_slot_commit, select_active_slot, step_boot_streak, BootLog, ConfigLoadChoice,
    FailedSectors, NorFlashRegion, PersistentConfigStore, SlotHeader, SlotSummary, StorageError,
    WordProgram, BOOT_ENTRY_ERASED, BOOT_ENTRY_HEALTHY, BOOT_LOG_ENTRIES,
    BOOT_LOOP_DEFAULTS_THRESHOLD, BOOT_LOOP_THRESHOLD, SECTOR_SIZE, SLOT_HEADER_LEN, STORE_SECTORS,
};
use crate::tlv::{TlvError, TlvReader, TlvWriter};
use crate::wake_hooks::{
    HookOutcome, HookSpec, WakePhase, WakeQueue, WakeScheduler, MAX_AGED_PRIORITY,
};

struct ProofDormantHook;
impl PeripheralDormancy<u8> for ProofDormantHook {
    fn sleep(&mut self, p: &mut u8) {
        *p = 0;
    }
    fn wake(&mut self, p: &mut u8) {
        *p = 1;
    }
}

/// Proof #1: `ExclusiveOwner`, `PortableExclusiveOwner`, and `ClaimWindow` fencing & rollover.
#[kani::proof]
fn proof_leases_and_claim_window_fencing() {
    let val: u16 = kani::any();
    let owner = ExclusiveOwner::new(val);
    let mut l1 = match owner.try_lease() {
        Some(l) => l,
        None => panic!("unleased owner must grant lease"),
    };
    assert!(owner.is_leased() && owner.try_lease().is_none());
    *l1 = val.wrapping_add(1);
    drop(l1);
    assert!(!owner.is_leased());

    let mut p_owner = PortableExclusiveOwner::new(val);
    {
        let mut pl = match p_owner.try_lease() {
            Some(l) => l,
            None => panic!("unleased portable owner must grant lease"),
        };
        *pl = val.wrapping_sub(1);
    }
    assert!(!p_owner.is_leased());

    let mut win = ClaimWindow::new();
    let t1 = match win.begin() {
        Some(t) => t,
        None => panic!("idle window must begin"),
    };
    assert!(win.begin().is_none());
    win.cancel();
    let t2 = match win.begin() {
        Some(t) => t,
        None => panic!("cancelled window must begin"),
    };
    assert!(!win.complete(t1));
    assert!(win.complete(t2) && !win.is_active());
}

/// Proof #2: `DormantPeripheral`, `RailPowerGate` overflow/underflow, and `PinReservationSet`.
#[kani::proof]
fn proof_dormancy_rail_gate_and_pin_uniqueness() {
    let wake_on_drop: bool = kani::any();
    if wake_on_drop {
        let mut dp = DormantPeripheral::<u8, ProofDormantHook, true>::new(9, ProofDormantHook);
        assert!(dp.is_sleeping() && *dp.inner_ref() == 0);
        {
            let active = dp.wake();
            assert!(*active == 1);
        }
        assert!(dp.is_sleeping());
        let (v, _) = dp.into_inner();
        assert!(v == 1);
    } else {
        let dp = DormantPeripheral::<u8, ProofDormantHook, false>::new(9, ProofDormantHook);
        let (v, _) = dp.into_inner();
        assert!(v == 0);
    }

    let active_high: bool = kani::any();
    let mut gate = RailPowerGate::new(active_high);
    assert!(gate.release() == Err(RailGateError::AlreadyReleased));
    assert!(gate.acquire() == Ok(active_high));
    assert!(gate.release() == Ok(!active_high));

    let a: u8 = kani::any();
    let b: u8 = kani::any();
    let mut pins = PinReservationSet::<1>::new();
    assert!(pins.reserve(PIN_UNUSED).is_ok() && pins.count() == 0);
    let ra = pins.reserve(a);
    assert!(ra.is_ok());
    let rb = pins.reserve(b);
    if b == PIN_UNUSED {
        assert!(rb.is_ok());
    } else if a != PIN_UNUSED && a == b {
        assert!(rb == Err(PinError::DuplicatePin(b)));
    } else if a != PIN_UNUSED {
        assert!(rb == Err(PinError::ReservationTableFull));
    }
    kani::cover!(a != PIN_UNUSED && a == b, "duplicate pin rejected");
}

/// Proof #3: `BatterySamplerPolicy` active-load + post-TX holdoff across `u16::MAX -> 0`
/// wraparound, 4-sample ring rotation (killing frozen-index bugs!), and EMA bounds.
#[kani::proof]
fn proof_battery_sampler_rotation_holdoff_and_ema_bounds() {
    let holdoff: u64 = kani::any();
    let interval: u64 = kani::any();
    let shift: u8 = kani::any();
    let seq0: u16 = kani::any();
    kani::assume(holdoff > 0 && holdoff <= 5_000 && interval > 0 && interval <= 5_000);

    let mut pol = BatterySamplerPolicy::new(holdoff, interval, shift);
    assert!(pol.ema_alpha_shift() >= 1 && pol.ema_alpha_shift() <= 4);

    // Active load blocks sampling; completion across u16 wraparound arms holdoff.
    pol.sync_load_state(true, seq0, 1_000);
    assert!(!pol.can_sample(1_000) && pol.record_sample(1_000, 3_800).is_none());
    pol.sync_load_state(false, seq0.wrapping_add(1), 1_200);
    assert!(!pol.can_sample(1_200 + holdoff - 1));

    // Feed 5 samples: 3 initial high readings followed by 2 low readings; ring MUST rotate
    // so median3 drops to the new low value on sample 5!
    let hi: u16 = kani::any();
    let lo: u16 = kani::any();
    kani::assume(lo < hi && hi <= 5_000);
    let mut t = 1_200 + holdoff;
    assert!(pol.record_sample(t, hi) == Some(hi));
    t += interval;
    assert!(pol.record_sample(t, hi) == Some(hi));
    t += interval;
    assert!(pol.record_sample(t, hi) == Some(hi));
    t += interval;
    let e4 = pol.record_sample(t, lo).expect("sample 4 accepted");
    assert!(e4 == hi); // median(lo, hi, hi) == hi (single low spike still filtered!)
    t += interval;
    let e5 = pol.record_sample(t, lo).expect("sample 5 accepted");
    // Now 2 of 3 window slots hold `lo`, so median MUST drop to `lo` and match exact rounded EMA!
    let alp = pol.ema_alpha_shift() as u32;
    let expected_e5 =
        (((hi as u32) * ((1u32 << alp) - 1) + (lo as u32) + (1u32 << (alp - 1))) >> alp) as u16;
    assert!(e5 == expected_e5 && e5 >= lo && e5 <= hi);
    if hi - lo > (1u16 << (alp - 1)) {
        assert!(e5 < hi);
    }

    let mv: u16 = kani::any();
    assert!(is_battery_safe_for_flash_write(BatteryChemistry::LiIon, mv) == (mv >= 3_300));
    kani::cover!(seq0 == u16::MAX, "u16 load_seq wraparound");
    kani::cover!(hi - lo > 8 && e5 < hi, "ring rotation pulls EMA down");
}

/// Proof #4: Two-level `SleepLock` / `SleepGuard` (`Light` vs `Deep`) multi-nested out-of-order drops.
#[kani::proof]
fn proof_sleep_lock_nested_light_and_deep_guards() {
    let lock = SleepLock::new();
    let hd1: bool = kani::any();
    let hd2: bool = kani::any();
    let hl1: bool = kani::any();
    let hl2: bool = kani::any();

    {
        let gd1 = if hd1 {
            Some(lock.acquire_no_deep_sleep())
        } else {
            None
        };
        let gd2 = if hd2 {
            Some(lock.acquire_no_deep_sleep())
        } else {
            None
        };
        let gl1 = if hl1 {
            Some(lock.acquire_no_light_sleep())
        } else {
            None
        };
        let gl2 = if hl2 {
            Some(lock.acquire_no_light_sleep())
        } else {
            None
        };

        assert!(lock.can_light_sleep() == !(hl1 || hl2));
        assert!(lock.can_deep_sleep() == !(hl1 || hl2 || hd1 || hd2));
        drop(gd1);
        drop(gl1);
        assert!(lock.can_light_sleep() == !hl2);
        assert!(lock.can_deep_sleep() == !(hl2 || hd2));
        drop(gd2);
        drop(gl2);
    }
    assert!(
        lock.can_deep_sleep() && lock.active_light_guards() == 0 && lock.active_deep_guards() == 0
    );
    kani::cover!(hd1 && hd2 && !hl1 && !hl2, "deep-only allows light sleep");
    kani::cover!(hl1 && hl2, "nested light inhibits all sleep");
}

/// Proof #5: `WakeScheduler` unified `Overlap`/`PostWake` headroom margin, BLE/radio-exempt
/// `per_wake_budget_us` enforcement, multi-wake aging `< 255` ceiling, and overrun suspension.
#[kani::proof]
#[kani::unwind(5)]
fn proof_wake_scheduler_headroom_exempt_budget_aging_and_overruns() {
    let qid: u8 = kani::any();
    let mut wq = WakeQueue::new();
    assert!(wq.enqueue(qid) == (qid < 32));
    let mask = wq.take_mask();
    assert!(wq.is_empty());
    if qid < 32 {
        assert!(mask == (1u32 << qid));
    }

    let safety_margin: u32 = kani::any();
    let wake_budget: u32 = kani::any();
    let budget_us: u32 = kani::any();
    let min_headroom: u32 = kani::any();
    let headroom: u32 = kani::any();
    let is_overlap: bool = kani::any();
    kani::assume(safety_margin <= 5_000 && wake_budget <= 5_000);
    kani::assume(
        budget_us > 0 && budget_us <= 5_000 && min_headroom <= 5_000 && headroom <= 15_000,
    );

    let phase = if is_overlap {
        WakePhase::Overlap
    } else {
        WakePhase::PostWake
    };
    let mut sched = WakeScheduler::<2>::new(wake_budget, safety_margin);
    assert!(sched.register(HookSpec {
        id: 2,
        priority: 254,
        phase,
        interval_ms: 100,
        budget_us,
        min_radio_headroom_us: min_headroom,
        max_overruns: 2,
    }));

    let req = sched.required_headroom_us(2);
    let plan = sched.plan_wake(100, 0, Some(headroom));
    let hr_ok = min_headroom == 0 || headroom >= req;
    let b_ok = is_overlap || wake_budget == 0 || budget_us <= wake_budget;
    let st = sched.stats(2).expect("registered");

    if is_overlap {
        assert!(plan.overlap.contains(2) == hr_ok);
        assert!(st.skipped_headroom == u16::from(!hr_ok) && st.skipped_budget == 0);
    } else if hr_ok && b_ok {
        assert!(plan.post_wake.contains(2) && plan.planned_post_wake_us == budget_us);
    } else {
        assert!(!plan.post_wake.contains(2) && plan.planned_post_wake_us == 0);
        if !hr_ok {
            assert!(st.skipped_headroom == 1 && st.skipped_budget == 0);
        } else {
            assert!(st.skipped_headroom == 0 && st.skipped_budget == 1);
        }
    }

    // Multi-wake aging saturation check: priority-254 hook skipped across 3 tight-budget wakes
    // NEVER preempts a priority-255 hook!
    let mut age_sched = WakeScheduler::<2>::new(100, 0);
    assert!(age_sched.register(HookSpec {
        id: 1,
        priority: 255,
        phase: WakePhase::PostWake,
        interval_ms: 100,
        budget_us: 100,
        min_radio_headroom_us: 0,
        max_overruns: 0,
    }));
    assert!(age_sched.register(HookSpec {
        id: 2,
        priority: 254,
        phase: WakePhase::PostWake,
        interval_ms: 100,
        budget_us: 100,
        min_radio_headroom_us: 0,
        max_overruns: 2,
    }));
    let p1 = age_sched.plan_wake(100, 0, None);
    assert!(p1.post_wake.as_slice() == [1]);
    let _ = age_sched.record_completion(1, 100, 50);
    let p2 = age_sched.plan_wake(200, 0, None);
    assert!(p2.post_wake.as_slice() == [1]);
    let _ = age_sched.record_completion(1, 200, 50);
    let p3 = age_sched.plan_wake(300, 0, None);
    assert!(p3.post_wake.as_slice() == [1]);
    assert!(MAX_AGED_PRIORITY == 254);

    // Non-consecutive overrun streak reset + suspension + unsuspend.
    assert!(age_sched.record_completion(2, 300, 150) == HookOutcome::Overran);
    assert!(age_sched.record_completion(2, 400, 80) == HookOutcome::Completed);
    assert!(age_sched.record_completion(2, 500, 150) == HookOutcome::Overran);
    assert!(age_sched.record_completion(2, 600, 150) == HookOutcome::Suspended);
    assert!(age_sched.unsuspend(2));

    kani::cover!(
        !is_overlap && min_headroom == 0 && !b_ok,
        "exempt hook bounded by wake_budget"
    );
    kani::cover!(is_overlap && !hr_ok, "overlap bounded by safety margin");
}

/// Proof #6: Real torn-write prefix rejection (`cut in 1..=(N+2)` over an already-valid block!),
/// 128-bit single-bit-flip rejection, and strict `SleepClockState` flag validation.
#[kani::proof]
fn proof_rtc_retention_real_torn_writes_bitflips_and_clock_flags() {
    // 1. Real torn-write proof over an already-valid block in RAM: cutting write_committed at
    // ANY intermediate step `cut in 1..=(N+2)` MUST fail closed with `EmptyOrTorn`!
    const N: usize = 2;
    let old_payload: [u32; N] = [kani::any(), kani::any()];
    let new_payload: [u32; N] = [kani::any(), kani::any()];
    let mut ram = [0u32; N + 2];
    assert!(RtcRetentionSlot::<N>::encode_to_slice(
        RtcBlockTag::CLOCK_PLAN,
        1,
        &old_payload,
        &mut ram
    ));
    assert!(RtcRetentionSlot::<N>::validate(&ram, RtcBlockTag::CLOCK_PLAN, 1) == Ok(old_payload));

    let cut: usize = (kani::any::<usize>() % (N + 2)) + 1; // 1..=4 (all intermediate steps before final commit #5)
    let mut step = 0usize;
    RtcRetentionSlot::<N>::write_committed(
        RtcBlockTag::CLOCK_PLAN,
        1,
        &new_payload,
        |idx, val| {
            if step < cut {
                ram[idx] = val;
            }
            step += 1;
        },
        || {},
    );
    assert!(step == N + 3);
    assert!(
        RtcRetentionSlot::<N>::validate(&ram, RtcBlockTag::CLOCK_PLAN, 1)
            == Err(RetentionError::EmptyOrTorn)
    );

    // 2. SleepClockState roundtrip, strict flag validation, & 128-bit single-bit-flip rejection.
    let raw_ppm: u16 = kani::any();
    let clamped = clamp_sleep_clock_ppm(raw_ppm);
    assert!(clamped >= MIN_SLEEP_CLOCK_PPM && clamped <= MAX_SLEEP_CLOCK_PPM);

    let has_xtal: bool = kani::any();
    let probe_sel: u8 = kani::any();
    let probe = match probe_sel % 3 {
        0 => XtalProbeOutcome::Skipped,
        1 => XtalProbeOutcome::Oscillating,
        _ => XtalProbeOutcome::TimedOut,
    };
    let clocks = BoardClocks {
        lfclk: if has_xtal {
            LowFreqClockDiscovery::ProbeExternalXtal32k {
                xtal_accuracy_ppm: raw_ppm,
                rc_accuracy_ppm: MAX_SLEEP_CLOCK_PPM,
            }
        } else {
            LowFreqClockDiscovery::InternalRcOnly {
                accuracy_ppm: raw_ppm,
            }
        },
        hf_xtal_ble_lp_fallback: kani::any(),
    };
    let plan = plan_sleep_clocks(clocks, probe);
    let mut state = SleepClockState::from_plan(plan);
    let period_q19: u32 = kani::any();
    let _ = state.record_rc_cal(period_q19);

    let mut words = [0u32; RTC_CLOCK_RETENTION_WORDS];
    assert!(state.save_to_storage(&mut words));
    let restored = SleepClockState::load_from_storage(&words);
    assert!(restored.is_ok());

    let bit_idx: usize = kani::any();
    kani::assume(bit_idx < 128);
    let mut flipped = words;
    flipped[bit_idx / 32] ^= 1u32 << (bit_idx % 32);
    assert!(RtcRetentionSlot::<2>::validate(&flipped, RtcBlockTag::CLOCK_PLAN, 1).is_err());

    // Arbitrary raw payload words that violate clock invariants (e.g. unknown bit or EXT_XTAL + period != 0)
    // are rejected with InvalidPayload even when checksum is valid!
    let mut bad_words = [0u32; RTC_CLOCK_RETENTION_WORDS];
    assert!(RtcRetentionSlot::<2>::encode_to_slice(
        RtcBlockTag::CLOCK_PLAN,
        1,
        &[(1u32 << 19) | (1u32 << 17) | 30, 99],
        &mut bad_words,
    ));
    assert!(SleepClockState::restore_retention(&bad_words) == Err(RetentionError::InvalidPayload));

    kani::cover!(cut == 1, "torn immediately after header invalidate");
    kani::cover!(cut == N + 2, "torn immediately before header commit");
}

fn check_tlv_preflight<const LEN: usize, const CAP: usize>() {
    let tag: u8 = kani::any();
    let val: [u8; LEN] = kani::any();
    let init_byte: u8 = kani::any();
    let mut out = [init_byte; CAP];
    let wr = {
        let mut writer = TlvWriter::new(&mut out);
        let res = writer.write_tlv(tag, &val);
        if 2 + LEN <= CAP {
            assert!(res.is_ok() && writer.len() == 2 + LEN);
        } else {
            assert!(res == Err(TlvError::BufferTooSmall) && writer.len() == 0);
        }
        res
    };
    if wr.is_ok() {
        let mut reader = TlvReader::new(&out[..2 + LEN]);
        match reader.next_tlv() {
            Ok(Some((rt, rv))) => assert!(rt == tag && rv == val),
            _ => panic!("written TLV must decode"),
        }
    } else if CAP > 0 {
        // Failed preflight must leave destination buffer untouched!
        let w: usize = kani::any();
        kani::assume(w < CAP);
        assert!(out[w] == init_byte);
    }
}

/// Proof #7: TLV cursor preflight atomicity & NOR `"MHCF"`/`"MHB1"` boot-loop rollback.
#[kani::proof]
fn proof_tlv_preflight_and_nor_storage_rollback() {
    check_tlv_preflight::<4, 6>(); // exact capacity
    check_tlv_preflight::<4, 5>(); // 1 byte short -> non-mutation
    check_tlv_preflight::<0, 2>(); // zero-length payload

    let existing: u32 = kani::any();
    let next: u32 = kani::any();
    assert!(WordProgram::can_program(existing, next) == ((next & !existing) == 0));

    let streak0: u16 = kani::any();
    let word: u32 = kani::any();
    match step_boot_streak(streak0, word) {
        None => assert!(word == BOOT_ENTRY_ERASED),
        Some(0) => assert!(word == BOOT_ENTRY_HEALTHY),
        Some(s) => assert!(s == streak0.saturating_add(1)),
    }

    let seq_a: u32 = kani::any();
    let seq_b: u32 = kani::any();
    let streak: u16 = kani::any();
    kani::assume(seq_a > 0 && seq_b > 0);
    let sa = Some(SlotSummary {
        seq: seq_a,
        len: 16,
    });
    let sb = Some(SlotSummary {
        seq: seq_b,
        len: 16,
    });
    let sel = select_active_slot(sa, sb, streak);
    if seq_a == seq_b || streak >= BOOT_LOOP_DEFAULTS_THRESHOLD {
        assert!(
            sel.choice == ConfigLoadChoice::CompiledDefaults
                && sel.failed_sectors == FailedSectors::BOTH
        );
    } else if streak >= BOOT_LOOP_THRESHOLD {
        let older = if seq_a > seq_b {
            PersistentConfigStore::SECTOR_B
        } else {
            PersistentConfigStore::SECTOR_A
        };
        match sel.choice {
            ConfigLoadChoice::Rollback { sector, .. } => assert!(sector == older),
            _ => panic!("must rollback"),
        }
    }
    let commit = plan_slot_commit(sa, sb, true, false, true);
    if seq_a == seq_b {
        assert!(commit == Err(StorageError::InvalidHeader));
    } else if seq_a.max(seq_b) == u32::MAX {
        assert!(commit == Err(StorageError::SequenceExhausted));
    } else {
        assert!(commit.is_ok());
    }
    kani::cover!(
        streak >= BOOT_LOOP_THRESHOLD && streak < BOOT_LOOP_DEFAULTS_THRESHOLD && seq_a != seq_b,
        "rollback selected"
    );
    kani::cover!(
        seq_a.max(seq_b) == u32::MAX && seq_a != seq_b,
        "sequence exhausted"
    );
}

/// Proof #8: `SleepPinPlan` count-clamping, enabled-wake validation, and exact 64-bit retained mask.
#[kani::proof]
#[kani::unwind(10)]
fn proof_sleep_pin_plan_clamping_and_retained_mask() {
    let hold_pin: u8 = kani::any();
    let wake_pin: u8 = kani::any();
    let wake_enabled: bool = kani::any();
    let rail_pin: u8 = kani::any();
    let extra_pin: u8 = kani::any();
    let hold_count: usize = kani::any();
    let wake_count: usize = kani::any();
    let has_analog: bool = kani::any();
    let latch_sel: u8 = kani::any();

    let mut plan = SleepPinPlan::empty();
    plan.power_rail = Some(PowerRailConfig {
        pin: rail_pin,
        active_low: kani::any(),
    });
    plan.power_latch = match latch_sel % 3 {
        0 => PowerLatchMode::None,
        1 => PowerLatchMode::HoldPin {
            enable_pin: 13,
            button_pin: Some(3),
        },
        _ => PowerLatchMode::Dff {
            data_pin: 14,
            clock_pin: 15,
        },
    };
    plan.sleep_holds[0] = Some(SleepHoldPin {
        pin: hold_pin,
        high: kani::any(),
    });
    plan.sleep_hold_count = hold_count;
    plan.wake_inputs[0] = Some(ResolvedDigitalInput::unconditional(
        0,
        wake_pin,
        InputPull::Up,
        true,
        wake_enabled,
    ));
    plan.wake_input_count = wake_count;
    plan.has_analog_wake = has_analog;

    assert!(plan.sleep_holds().len() <= MAX_SLEEP_HOLD_PINS);
    assert!(plan.wake_inputs().len() <= MAX_DIGITAL_INPUTS);

    let has_wake = wake_count > 0 && wake_enabled;
    let has_wake_47 = has_wake && wake_pin <= 47;
    let has_latch = !matches!(plan.power_latch, PowerLatchMode::None);
    assert!(plan.can_enter_deep_sleep() == (has_wake || has_analog || has_latch));
    assert!(plan.can_enter_deep_sleep_for_max_pin(47) == (has_wake_47 || has_analog || has_latch));

    let mut expected_mask = 0u64;
    if rail_pin < 64 {
        expected_mask |= 1u64 << rail_pin;
    }
    if extra_pin < 64 {
        expected_mask |= 1u64 << extra_pin;
    }
    if hold_count > 0 && hold_pin < 64 {
        expected_mask |= 1u64 << hold_pin;
    }
    if has_wake && wake_pin < 64 {
        expected_mask |= 1u64 << wake_pin;
    }
    if matches!(plan.power_latch, PowerLatchMode::HoldPin { .. }) {
        expected_mask |= (1u64 << 13) | (1u64 << 3);
    } else if matches!(plan.power_latch, PowerLatchMode::Dff { .. }) {
        expected_mask |= (1u64 << 14) | (1u64 << 15);
    }

    let mask = plan.retained_pin_mask(&[extra_pin]);
    assert!(mask == expected_mask);

    kani::cover!(hold_count > MAX_SLEEP_HOLD_PINS, "hold_count clamped");
    kani::cover!(
        wake_count > 0 && !wake_enabled && !has_analog && !has_latch,
        "disabled wake_input rejected for deep sleep"
    );
    kani::cover!(
        plan.can_enter_deep_sleep() && !plan.can_enter_deep_sleep_for_max_pin(47),
        "out-of-range MCU wake pin rejected by max_pin gate"
    );
}

/// Proof #9: `IdleSleepTracker` gating/reset/saturation and `AdaptivePollCadence` boost decay.
#[kani::proof]
fn proof_idle_sleep_tracker_and_adaptive_cadence() {
    let t1: u32 = kani::any();
    let t2: u32 = kani::any();
    let stay_awake: bool = kani::any();
    let timeout_ms: u16 = kani::any();
    let deep_s: u16 = kani::any();
    let min_wake_s: u16 = kani::any();
    let mut tracker = IdleSleepTracker::new();
    let r1 = tracker.tick(t1, stay_awake, timeout_ms, deep_s, min_wake_s);
    let min_wake_ms = u32::from(min_wake_s).saturating_mul(1000);
    let expect_r1 = !stay_awake
        && deep_s > 0
        && timeout_ms > 0
        && t1 >= u32::from(timeout_ms)
        && t1 >= min_wake_ms;
    assert!(r1 == expect_r1);
    let r2 = tracker.tick(t2, false, timeout_ms, deep_s, min_wake_s);
    let expect_idle2 = if stay_awake {
        t2
    } else {
        t1.saturating_add(t2)
    };
    let expect_up2 = t1.saturating_add(t2);
    let expect_r2 = deep_s > 0
        && timeout_ms > 0
        && expect_idle2 >= u32::from(timeout_ms)
        && expect_up2 >= min_wake_ms;
    assert!(r2 == expect_r2);

    let fast_ms: u32 = kani::any();
    let slow_ms: u32 = kani::any();
    let boost_ms: u32 = kani::any();
    let active: bool = kani::any();
    let elapsed_ms: u32 = kani::any();
    kani::assume(fast_ms < slow_ms);
    let mut cadence = AdaptivePollCadence::new(fast_ms, slow_ms, boost_ms);
    let i1 = cadence.next_interval_ms(active, elapsed_ms);
    if active {
        assert!(i1 == fast_ms);
        assert!(cadence.next_interval_ms(false, boost_ms) == slow_ms);
    } else if boost_ms.saturating_sub(elapsed_ms) > 0 {
        assert!(i1 == fast_ms);
    } else {
        assert!(i1 == slow_ms);
    }

    kani::cover!(r1, "idle tracker allows deep sleep");
    kani::cover!(!active && i1 == slow_ms, "cadence relaxes to slow_ms");
}

/// Proof #10: `RtcMarginEstimator` 19-word retention bijection/corruption rejection,
/// `observe_at` ppm clamping & wraparound gap reset, and `CalibratedGuardState` fencing.
#[kani::proof]
#[kani::unwind(33)]
#[kani::solver(kissat)]
fn proof_rtc_margin_estimator_bounds_retention_and_calibrated_guard() {
    // 1. 19-word retention payload decode validation & universal-index 608-bit bijection.
    let raw: [u32; RTC_MARGIN_PAYLOAD_WORDS] = kani::any();
    let cov = if kani::any() {
        Coverage::P99
    } else {
        Coverage::P999
    };
    let conf = if kani::any() {
        Confidence::C95
    } else {
        Confidence::C99
    };
    let policy = RtcPolicy {
        coverage: cov,
        confidence: conf,
    };

    let decoded = RtcMarginEstimator::decode_retention_payload(&raw, policy);
    if let Some(est) = decoded {
        assert!(est.policy() == policy);
        let summary = est.estimate();
        let ppm = est.effective_ppm();
        assert!(ppm <= RC_STOCK_FALLBACK_PPM);
        assert!(summary.samples <= 16_384);
        assert!(raw[1] <= RC_STOCK_FALLBACK_PPM && raw[2] <= RC_STOCK_FALLBACK_PPM);
        assert!((raw[0] >> 24) == 0 && ((raw[0] >> 16) & 0xFF) < 8);
        assert!(raw[9] <= 8192 && raw[15] <= 8192);
        // Universal witness over all 19 words avoids 76-byte memcmp loop unrolling!
        let reenc = est.encode_retention_payload();
        let w: usize = kani::any();
        kani::assume(w < RTC_MARGIN_PAYLOAD_WORDS);
        assert!(reenc[w] == raw[w]);
    }

    // 2. Live Q19 observation bounds, timestamp wraparound gap reset, and retention roundtrip
    // (retention intentionally clears transient pre-sleep previous_period/previous_ms).
    let mut live = RtcMarginEstimator::new(policy);
    let new_q19: u32 = kani::any();
    let t0: u32 = kani::any();
    let dt: u32 = kani::any();
    let est_obs = live.observe_at(t0, 1u32 << 19, new_q19, 65_000);
    let eff = live.effective_ppm();
    assert!(eff >= RC_CALIBRATED_FLOOR_PPM && eff <= RC_STOCK_FALLBACK_PPM);
    if let Some(f) = est_obs.fast_ppm {
        assert!(f >= RC_CALIBRATED_FLOOR_PPM && f < RC_STOCK_FALLBACK_PPM);
    }
    let _ = live.observe_at(t0.wrapping_add(dt), new_q19, 1u32 << 19, 65_000);
    let eff2 = live.effective_ppm();
    assert!(eff2 >= RC_CALIBRATED_FLOOR_PPM && eff2 <= RC_STOCK_FALLBACK_PPM);
    let enc = live.encode_retention_payload();
    let restored = match RtcMarginEstimator::decode_retention_payload(&enc, policy) {
        Some(r) => r,
        None => panic!("live encoded RtcMarginEstimator must decode"),
    };
    assert!(restored.estimate() == live.estimate() && restored.effective_ppm() == eff2);

    // 3. CalibratedGuardState generation-fenced staging, refresh, hard expiry, and retry.
    let mut guard = CalibratedGuardState::new();
    let t_req: u64 = kani::any();
    let t_now: u64 = kani::any();
    let gen0: u32 = kani::any();
    let gen1: u32 = kani::any();
    let idle: bool = kani::any();

    guard.record_staged(t_req, gen0);
    let rem = guard.sync(t_now, gen1, idle);
    if !idle {
        assert!(rem.is_none() && !guard.is_measurement_due(t_now));
    } else if gen1 == gen0 {
        assert!(rem.is_none());
        assert!(
            guard.is_measurement_due(t_now)
                == (t_now.saturating_sub(t_req) >= CALIBRATED_GUARD_RETRY_US)
        );
    } else {
        let elapsed = t_now.saturating_sub(t_req);
        if elapsed >= CALIBRATED_GUARD_HARD_EXPIRY_US {
            assert!(rem.is_none() && guard.is_measurement_due(t_now));
        } else {
            assert!(rem == Some(CALIBRATED_GUARD_HARD_EXPIRY_US - elapsed));
            assert!(guard.is_measurement_due(t_now) == (elapsed >= CALIBRATED_GUARD_REFRESH_US));
        }
    }

    kani::cover!(decoded.is_some(), "valid 19-word retention payload decoded");
    kani::cover!(
        idle && gen1 != gen0 && t_now.saturating_sub(t_req) < CALIBRATED_GUARD_HARD_EXPIRY_US,
        "staged RC guard promoted on generation advance"
    );
}

/// Proof #11: `ClaimWindow` `u32::MAX -> 1` generation rollover and `AtomicSlotGuard`
/// `0x7FFF_FFFF -> 1` 31-bit generation rollover fencing.
#[kani::proof]
#[kani::unwind(2)]
fn proof_claim_window_u32_max_rollover_and_atomic_slot_guard() {
    let gen0: u32 = kani::any();
    let mut win = ClaimWindow::with_generation_for_proof(gen0);
    let tok1 = match win.begin() {
        Some(t) => t,
        None => panic!("idle ClaimWindow must begin"),
    };
    let expected1 = if gen0 == u32::MAX { 1 } else { gen0 + 1 };
    assert!(tok1.raw() == expected1 && tok1.raw() != 0);
    assert!(win.begin().is_none());
    win.cancel();

    let tok2 = match win.begin() {
        Some(t) => t,
        None => panic!("cancelled ClaimWindow must begin"),
    };
    let expected2 = if expected1 == u32::MAX {
        1
    } else {
        expected1 + 1
    };
    assert!(tok2.raw() == expected2 && tok2.raw() != tok1.raw());
    assert!(!win.complete(tok1) && win.is_active());
    assert!(win.complete(tok2) && !win.is_active());

    let ag0: u32 = kani::any();
    kani::assume(ag0 <= MAX_ATOMIC_SLOT_GENERATION);
    let guard = AtomicSlotGuard::with_generation_for_proof(ag0);
    let expected_ag1 = if ag0 == MAX_ATOMIC_SLOT_GENERATION {
        1
    } else {
        ag0 + 1
    };
    let g1 = {
        let lease1 = match guard.try_acquire() {
            Some(l) => l,
            None => panic!("unlocked AtomicSlotGuard must acquire"),
        };
        assert!(lease1.generation().get() == expected_ag1);
        assert!(guard.is_leased() && guard.try_acquire().is_none());
        assert!(guard.is_generation_active(lease1.generation()));
        lease1.generation()
    };
    assert!(!guard.is_leased() && !guard.is_generation_active(g1));
    let lease2 = match guard.try_acquire() {
        Some(l) => l,
        None => panic!("released AtomicSlotGuard must re-acquire"),
    };
    assert!(lease2.generation() != g1);

    kani::cover!(gen0 == u32::MAX, "ClaimWindow u32::MAX -> 1 rollover");
    kani::cover!(
        ag0 == MAX_ATOMIC_SLOT_GENERATION,
        "AtomicSlotGuard 31-bit MAX -> 1 rollover"
    );
}

/// Compact 3-sector NOR flash mock (`CAP` bytes modeled at the start of config sectors A/B,
/// plus sparse boot-log words) with power-loss tear injection at an exact byte/op boundary.
struct TornNorMock<const CAP: usize> {
    slots: [[u8; CAP]; 2],
    boot_magic: u32,
    boot_tail_start: usize,
    boot_words: [u32; 8],
    tear_countdown: Option<usize>,
}

impl<const CAP: usize> TornNorMock<CAP> {
    const fn new() -> Self {
        Self {
            slots: [[0xFFu8; CAP]; 2],
            boot_magic: BOOT_ENTRY_ERASED,
            boot_tail_start: 0,
            boot_words: [BOOT_ENTRY_ERASED; 8],
            tear_countdown: None,
        }
    }

    fn consume_step(&mut self) -> bool {
        match self.tear_countdown {
            None => true,
            Some(0) => false,
            Some(n) => {
                self.tear_countdown = Some(n - 1);
                true
            }
        }
    }
}

impl<const CAP: usize> NorFlashRegion for TornNorMock<CAP> {
    fn sector_count(&self) -> usize {
        STORE_SECTORS
    }

    fn read(&self, sector: usize, offset: usize, out: &mut [u8]) -> Result<(), StorageError> {
        if sector >= STORE_SECTORS || offset.saturating_add(out.len()) > SECTOR_SIZE {
            return Err(StorageError::OutOfBounds);
        }
        if sector < 2 {
            let mut i = 0usize;
            while i < out.len() {
                let pos = offset + i;
                out[i] = if pos < CAP {
                    self.slots[sector][pos]
                } else {
                    0xFF
                };
                i += 1;
            }
            return Ok(());
        }
        if offset == 0 && out.len() == 4 {
            out.copy_from_slice(&self.boot_magic.to_le_bytes());
            return Ok(());
        }
        if offset >= 4 && out.len() == 4 && (offset - 4).is_multiple_of(4) {
            let idx = (offset - 4) / 4;
            let w = if idx < self.boot_tail_start {
                BOOT_ENTRY_HEALTHY
            } else if idx - self.boot_tail_start < self.boot_words.len() {
                self.boot_words[idx - self.boot_tail_start]
            } else {
                BOOT_ENTRY_ERASED
            };
            out.copy_from_slice(&w.to_le_bytes());
            return Ok(());
        }
        Err(StorageError::Unaligned)
    }

    fn erase_sector(&mut self, sector: usize) -> Result<(), StorageError> {
        if sector >= STORE_SECTORS {
            return Err(StorageError::OutOfBounds);
        }
        if !self.consume_step() {
            return Err(StorageError::VerifyFailed);
        }
        if sector < 2 {
            self.slots[sector] = [0xFFu8; CAP];
        } else {
            self.boot_magic = BOOT_ENTRY_ERASED;
            self.boot_tail_start = 0;
            self.boot_words = [BOOT_ENTRY_ERASED; 8];
        }
        Ok(())
    }

    fn program_word(
        &mut self,
        sector: usize,
        offset: usize,
        word: u32,
    ) -> Result<(), StorageError> {
        if sector != 2 || !offset.is_multiple_of(4) || offset.saturating_add(4) > SECTOR_SIZE {
            return Err(StorageError::Unaligned);
        }
        if !self.consume_step() {
            return Err(StorageError::VerifyFailed);
        }
        if offset == 0 {
            self.boot_magic = WordProgram::apply(self.boot_magic, word)?;
            return Ok(());
        }
        let idx = (offset - 4) / 4;
        if idx >= self.boot_tail_start && idx - self.boot_tail_start < self.boot_words.len() {
            let rel = idx - self.boot_tail_start;
            self.boot_words[rel] = WordProgram::apply(self.boot_words[rel], word)?;
            return Ok(());
        }
        Err(StorageError::OutOfBounds)
    }

    fn program_bytes(
        &mut self,
        sector: usize,
        offset: usize,
        data: &[u8],
    ) -> Result<(), StorageError> {
        if sector >= 2 || offset.saturating_add(data.len()) > CAP {
            return Err(StorageError::OutOfBounds);
        }
        let mut i = 0usize;
        while i < data.len() {
            if !self.consume_step() {
                return Err(StorageError::VerifyFailed);
            }
            if (data[i] & !self.slots[sector][offset + i]) != 0 {
                return Err(StorageError::IllegalBitRise);
            }
            self.slots[sector][offset + i] &= data[i];
            i += 1;
        }
        Ok(())
    }
}

/// Proof #12: Universal `SlotHeader` torn-prefix rejection (even when `crc16 == 0xFFFF`!),
/// payload-before-header `PersistentConfigStore` recovery, and `BootLog` full-sector rollover.
#[kani::proof]
#[kani::unwind(18)]
fn proof_persistent_config_store_real_torn_commits_and_boot_log_rollover() {
    // 1. Universal torn 16-byte header prefix proof (zero CRC bit-blasting):
    // For ANY valid SlotHeader (any non-zero seq, any valid payload_len, ANY crc16 including 0xFFFF!),
    // programming only `cut` bytes (`0 <= cut < 16`) onto erased `0xFF` NOR flash MUST fail closed
    // in `SlotHeader::decode` because the trailing `reserved == 0` bytes (`14..16`) remain incomplete!
    let seq: u32 = kani::any();
    let payload_len: u16 = kani::any();
    let crc16: u16 = kani::any();
    kani::assume(seq > 0 && (payload_len as usize) <= SECTOR_SIZE - SLOT_HEADER_LEN);
    let valid_hdr = SlotHeader {
        magic: *b"MHCF",
        seq,
        payload_len,
        flags: 0,
        crc16,
        reserved: 0,
    };
    let encoded = valid_hdr.encode();
    assert!(SlotHeader::decode(&encoded) == Ok(valid_hdr));

    let cut: usize = kani::any();
    kani::assume(cut < SLOT_HEADER_LEN);
    let mut torn_hdr = [0xFFu8; SLOT_HEADER_LEN];
    let mut h = 0usize;
    while h < cut {
        torn_hdr[h] &= encoded[h];
        h += 1;
    }
    assert!(SlotHeader::decode(&torn_hdr).is_err());

    // Arbitrary 16-byte raw header acceptance requires seq > 0, flags == 0, reserved == 0.
    let raw_hdr: [u8; SLOT_HEADER_LEN] = kani::any();
    if let Ok(decoded) = SlotHeader::decode(&raw_hdr) {
        assert!(decoded.seq > 0 && decoded.flags == 0 && decoded.reserved == 0);
    }

    // 2. Concrete payload-before-header torn commit on `PersistentConfigStore`:
    // tearing after `erase_sector` + full payload write (before header commit) preserves Sector A!
    const V1: [u8; 4] = [0xA5, 0x5A, 0x3C, 0xC3];
    const V2: [u8; 4] = [0x12, 0x34, 0x56, 0x78];
    let mut flash = TornNorMock::<32>::new();
    let mut store = match PersistentConfigStore::open(&mut flash) {
        Ok(s) => s,
        Err(_) => panic!("initial open must succeed"),
    };
    assert!(store.record_boot_start(&mut flash) == Ok(1));
    assert!(store.mark_boot_healthy(&mut flash).is_ok());
    let mut verify = [0u8; 8];
    assert!(
        store.commit_config(&mut flash, BatteryChemistry::LiIon, 3_900, &V1, &mut verify)
            == Ok((PersistentConfigStore::SECTOR_A, 1))
    );

    // Tear second commit after erase (step 0) + 4 payload bytes (steps 1..=4), before header (step 5):
    let mut boot2 = PersistentConfigStore::open(&mut flash).unwrap();
    assert!(boot2.record_boot_start(&mut flash) == Ok(1));
    assert!(boot2.mark_boot_healthy(&mut flash).is_ok());
    flash.tear_countdown = Some(5);
    assert!(boot2
        .commit_config(&mut flash, BatteryChemistry::LiIon, 3_900, &V2, &mut verify)
        .is_err());
    assert!(!boot2.committed_this_boot());

    flash.tear_countdown = None;
    let mut boot3 = PersistentConfigStore::open(&mut flash).unwrap();
    let mut loaded = [0u8; 4];
    assert!(
        boot3.load_active(&flash, &mut loaded)
            == ConfigLoadChoice::Primary {
                sector: PersistentConfigStore::SECTOR_A,
                seq: 1,
                len: 4,
            }
    );
    assert!(loaded == V1);

    // 3. BootLog full-sector rollover at `next_slot == BOOT_LOG_ENTRIES` preserves capped streak.
    let prior_unhealthy: u16 = kani::any();
    kani::assume(prior_unhealthy <= 10);
    let mut roll_flash = TornNorMock::<32>::new();
    let mut log = BootLog::with_state_for_proof(2, BOOT_LOG_ENTRIES, prior_unhealthy);

    let carry = prior_unhealthy.min(BOOT_LOOP_DEFAULTS_THRESHOLD);
    assert!(log.record_boot_start(&mut roll_flash) == Ok(carry + 1));
    assert!(log.next_slot() == (carry as usize) + 1);
    let reopened = match BootLog::open(&mut roll_flash, 2) {
        Ok(l) => l,
        Err(_) => panic!("reopened rolled-over boot log must succeed"),
    };
    assert!(
        reopened.unhealthy_streak() == carry + 1 && reopened.next_slot() == (carry as usize) + 1
    );

    kani::cover!(
        crc16 == 0xFFFF && cut == 14,
        "torn after crc16==0xFFFF but before reserved==0 trailer"
    );
    kani::cover!(
        prior_unhealthy > BOOT_LOOP_DEFAULTS_THRESHOLD,
        "boot-log rollover caps carry at 6"
    );
}

#[kani::proof]
fn proof_radio_cadence_transitions() {
    use crate::cadence::{RadioCadence, RadioCadenceConfig, RadioCadenceState};

    let idle: u32 = kani::any();
    let active: u32 = kani::any();
    let grace: u32 = kani::any();
    kani::assume(active > 0 && active < idle);
    kani::assume(grace > 0 && grace <= 60_000);

    let now_ms: u64 = kani::any();
    kani::assume(now_ms <= u64::MAX - u64::from(grace));

    let mut cadence = RadioCadence::new(RadioCadenceConfig {
        idle_poll_ms: idle,
        active_poll_ms: active,
        grace_ms: grace,
    });
    assert!(cadence.poll_interval_ms(now_ms) == idle);
    assert!(!cadence.is_high_energy(now_ms));
    assert!(cadence.grace_deadline_ms().is_none());

    assert!(cadence.on_activity(now_ms, true) == active);
    assert!(cadence.poll_interval_ms(now_ms.saturating_add(u64::from(grace))) == active);
    assert!(cadence.is_high_energy(now_ms.saturating_add(u64::from(grace))));

    assert!(cadence.on_refresh_start() == idle);
    assert!(cadence.state() == RadioCadenceState::Idle);
    assert!(!cadence.is_high_energy(now_ms));
    kani::cover!(cadence.state() == RadioCadenceState::Idle);

    assert!(cadence.on_transfer_done(now_ms) == active);
    assert!(cadence.grace_deadline_ms() == Some(now_ms + u64::from(grace)));
    let before = now_ms + u64::from(grace) - 1;
    assert!(cadence.is_high_energy(before));
    let at_deadline = now_ms + u64::from(grace);
    assert!(!cadence.is_high_energy(at_deadline));
    assert!(cadence.state() == RadioCadenceState::Idle);
    kani::cover!(cadence.grace_deadline_ms().is_none());
}

#[kani::proof]
fn proof_active_window_tracker_accounting() {
    use crate::sleep_lock::ActiveWindowTracker;

    let t0: u64 = kani::any();
    let d1: u64 = kani::any();
    let gap: u64 = kani::any();
    let d2: u64 = kani::any();
    kani::assume(d1 <= 1_000_000 && gap <= 1_000_000 && d2 <= 1_000_000);
    kani::assume(t0 <= u64::MAX - d1 - gap - d2);

    let mut tr = ActiveWindowTracker::new();
    assert!(!tr.is_active() && tr.total_active_ms(t0) == 0 && tr.max_window_ms(t0) == 0);

    // First window: idempotent re-enter preserves start time.
    tr.on_enter(t0);
    tr.on_enter(t0 + d1);
    assert!(tr.is_active());
    assert!(tr.current_window_ms(t0 + d1) == d1);
    assert!(tr.total_active_ms(t0 + d1) == d1);
    assert!(tr.max_window_ms(t0 + d1) == d1);

    tr.on_exit(t0 + d1);
    // Repeated exit is a no-op.
    tr.on_exit(t0 + d1 + gap);
    assert!(!tr.is_active());
    assert!(tr.completed_windows() == 1);
    assert!(tr.total_active_ms(t0 + d1 + gap) == d1);
    assert!(tr.max_window_ms(t0 + d1 + gap) == d1);

    // Second window: live total and max include the open window.
    let t2 = t0 + d1 + gap;
    tr.on_enter(t2);
    assert!(tr.total_active_ms(t2 + d2) == d1 + d2);
    let expected_max = if d2 > d1 { d2 } else { d1 };
    assert!(tr.max_window_ms(t2 + d2) == expected_max);
    tr.on_exit(t2 + d2);
    assert!(tr.completed_windows() == 2);
    assert!(tr.total_active_ms(t2 + d2) == d1 + d2);
    assert!(tr.max_window_ms(t2 + d2) == expected_max);

    kani::cover!(d2 > d1, "second window sets new max");
    kani::cover!(d1 > d2, "first window remains max");
}

/// Proof #15 (HYP-01): `RtcAllocator` non-overlap, capacity bounds, zero-tag rejection,
/// streaming `RtcSlotHandle::stash`/`restore` bijection, and 4-phase torn-write rejection.
#[kani::proof]
fn proof_rtc_allocator_non_overlap_bounds_and_torn_write() {
    use crate::retention::{RtcAllocator, RtcStorable, RtcWordBank};

    struct InvalidTagBlock;
    impl RtcStorable for InvalidTagBlock {
        const TAG: RtcBlockTag = RtcBlockTag(0);
        const VERSION: u8 = 1;
        const PAYLOAD_WORDS: usize = 1;
        fn payload_word(&self, _idx: usize) -> u32 {
            0
        }
        fn decode_from_words(_read_word: impl Fn(usize) -> u32) -> Result<Self, RetentionError> {
            Ok(Self)
        }
    }

    #[derive(Clone, Copy, PartialEq, Eq)]
    struct PairBlock(u32, u32);
    impl RtcStorable for PairBlock {
        const TAG: RtcBlockTag = RtcBlockTag(0x10);
        const VERSION: u8 = 1;
        const PAYLOAD_WORDS: usize = 2;
        fn payload_word(&self, idx: usize) -> u32 {
            if idx == 0 {
                self.0
            } else {
                self.1
            }
        }
        fn decode_from_words(read_word: impl Fn(usize) -> u32) -> Result<Self, RetentionError> {
            Ok(Self(read_word(0), read_word(1)))
        }
    }

    #[derive(Clone, Copy, PartialEq, Eq)]
    struct SingleBlock(u32);
    impl RtcStorable for SingleBlock {
        const TAG: RtcBlockTag = RtcBlockTag(0x11);
        const VERSION: u8 = 2;
        const PAYLOAD_WORDS: usize = 1;
        fn payload_word(&self, _idx: usize) -> u32 {
            self.0
        }
        fn decode_from_words(read_word: impl Fn(usize) -> u32) -> Result<Self, RetentionError> {
            Ok(Self(read_word(0)))
        }
    }

    // 1. Tag 0 fails closed without advancing cursor.
    let mut alloc = RtcAllocator::new(7);
    assert!(alloc.carve::<InvalidTagBlock>().is_err());
    assert!(alloc.used_words() == 0 && alloc.remaining_words() == 7);

    // 2. Carve two non-overlapping slots (4w + 3w = 7w exact capacity); 3rd fails closed.
    let Ok(h1) = alloc.carve::<PairBlock>() else {
        panic!("first carve must succeed");
    };
    let Ok(h2) = alloc.carve::<SingleBlock>() else {
        panic!("second carve must succeed");
    };
    assert!(usize::from(h1.base_word()) + h1.word_len() <= usize::from(h2.base_word()));
    assert!(alloc.used_words() == 7 && alloc.remaining_words() == 0);
    assert!(alloc.carve::<SingleBlock>().is_err());
    assert!(alloc.used_words() == 7);

    // 3. Stashing into h1 does not disturb h2, and vice versa.
    let mut bank = [0u32; 7];
    let p1 = PairBlock(kani::any(), kani::any());
    let s1 = SingleBlock(kani::any());
    assert!(h1.stash(&mut bank, &p1).is_ok());
    assert!(h2.stash(&mut bank, &s1).is_ok());
    assert!(h1.restore(&bank) == Ok(p1));
    assert!(h2.restore(&bank) == Ok(s1));

    // 4. Stashing into a too-small bank fails closed without mutating the bank.
    let mut small_bank = [0xAAu32; 6];
    assert!(h2.stash(&mut small_bank, &s1) == Err(RetentionError::BankTooSmall));
    let w: usize = kani::any();
    kani::assume(w < 6);
    assert!(small_bank[w] == 0xAAu32);

    // 5. Real 4-phase torn-write prefix rejection on h1 over an already-valid bank.
    struct TornBank<'a> {
        words: &'a mut [u32; 7],
        cut: usize,
        step: usize,
    }
    impl RtcWordBank for TornBank<'_> {
        fn len_words(&self) -> usize {
            7
        }
        fn read_word(&self, index: usize) -> u32 {
            self.words[index]
        }
        fn write_word(&mut self, index: usize, value: u32) {
            if self.step < self.cut {
                self.words[index] = value;
            }
            self.step += 1;
        }
    }
    let cut: usize = (kani::any::<usize>() % 4) + 1; // 1..=4 (before final header commit #5)
    let p2 = PairBlock(kani::any(), kani::any());
    {
        let mut torn = TornBank {
            words: &mut bank,
            cut,
            step: 0,
        };
        assert!(h1.stash(&mut torn, &p2).is_ok());
        assert!(torn.step == 5);
    }
    assert!(h1.restore(&bank) == Err(RetentionError::EmptyOrTorn));
    // Neighboring slot h2 remains completely intact!
    assert!(h2.restore(&bank) == Ok(s1));

    kani::cover!(cut == 1, "torn right after header invalidate");
    kani::cover!(cut == 4, "torn right before header commit");
}

/// Proof #16 (HYP-02): `DeepSleepPermit` fails closed on every unwakeable or sleep-locked
/// combination and cleanly separates unconditional vs powered-subsystem wake pins and power latch.
#[kani::proof]
#[kani::unwind(10)]
fn proof_deep_sleep_permit_and_wake_pin_split() {
    use crate::sleep_lock::{DeepSleepDenyReason, DeepSleepPermit, DeepSleepWakeContext};

    let hold_light: bool = kani::any();
    let hold_deep: bool = kani::any();
    let timer_wake_capable: bool = kani::any();
    let timer_armed: bool = kani::any();
    let autonomous_subsys_awake: bool = kani::any();
    let allow_latch: bool = kani::any();
    let has_analog: bool = kani::any();
    let has_latch: bool = kani::any();
    let wake_pin: u8 = kani::any();
    let max_wake_pin: u8 = kani::any();
    let wake_enabled: bool = kani::any();
    let is_powered_subsys: bool = kani::any();

    let lock = SleepLock::new();
    let _gl = if hold_light {
        Some(lock.acquire_no_light_sleep())
    } else {
        None
    };
    let _gd = if hold_deep {
        Some(lock.acquire_no_deep_sleep())
    } else {
        None
    };

    let mut plan = SleepPinPlan::empty();
    plan.has_analog_wake = has_analog;
    if has_latch {
        plan.power_latch = PowerLatchMode::HoldPin {
            enable_pin: 13,
            button_pin: None,
        };
    }
    plan.wake_inputs[0] = Some(if is_powered_subsys {
        ResolvedDigitalInput::powered_subsystem(0, wake_pin, InputPull::None, false, wake_enabled)
    } else {
        ResolvedDigitalInput::unconditional(0, wake_pin, InputPull::Up, true, wake_enabled)
    });
    plan.wake_input_count = 1;

    let ctx = DeepSleepWakeContext {
        max_wake_pin,
        timer_wake_capable,
        timer_armed,
        autonomous_subsys_awake,
        allow_power_latch_shutdown: allow_latch,
    };

    let res = DeepSleepPermit::try_new(&lock, &plan, ctx);
    let locked = hold_light || hold_deep;
    let in_range_wake = wake_enabled && wake_pin <= max_wake_pin;
    let unconditional_ok = has_analog || (in_range_wake && !is_powered_subsys);
    let subsys_ok = autonomous_subsys_awake && in_range_wake && is_powered_subsys;
    let latch_ok = allow_latch && has_latch;

    if locked {
        assert!(res.is_err());
        let Err(reason) = res else {
            panic!("locked must fail");
        };
        assert!(reason == DeepSleepDenyReason::SleepLocked);
    } else if timer_armed && !timer_wake_capable {
        let Err(reason) = res else {
            panic!("unsupported timer must fail");
        };
        assert!(reason == DeepSleepDenyReason::TimerWakeUnsupported);
    } else if timer_armed || unconditional_ok || subsys_ok || latch_ok {
        let Ok(permit) = res else {
            panic!("wakeable deep sleep must mint permit");
        };
        assert!(permit.timer_armed() == timer_armed && permit.max_wake_pin() == max_wake_pin);
    } else {
        let Err(reason) = res else {
            panic!("unwakeable deep sleep must fail closed");
        };
        assert!(reason == DeepSleepDenyReason::NoWakeSource);
    }

    kani::cover!(locked, "sleep locked rejected");
    kani::cover!(
        !locked && timer_armed && !timer_wake_capable,
        "nRF System OFF with armed timer rejected"
    );
    kani::cover!(
        !locked
            && !timer_armed
            && !unconditional_ok
            && in_range_wake
            && is_powered_subsys
            && !autonomous_subsys_awake
            && !latch_ok,
        "powered-subsystem wake rejected when subsystem is asleep"
    );
    kani::cover!(
        !locked && !timer_armed && !unconditional_ok && subsys_ok && !latch_ok,
        "powered-subsystem wake accepted when subsystem is awake"
    );
    kani::cover!(
        !locked && !timer_armed && !unconditional_ok && !subsys_ok && has_latch && !allow_latch,
        "power latch rejected for wakeable deep sleep"
    );
}

/// Proof #17 (HYP-03): Unclamped RC accuracy (`> 500 ppm -> MainXtalDivided`),
/// `RtcClockRetention` (`RtcStorable`) roundtrip, and `BleCompanionController` idle policy.
#[kani::proof]
fn proof_ble_sleep_clock_unclamped_rc_retention_and_idle_policy() {
    use crate::clocks::{
        BleCompanionController, BleIdleAction, BleIdlePolicy, BleSleepClockChoice,
        RtcClockRetention, RtcSlowClockChoice,
    };
    use crate::retention::RtcAllocator;

    let raw_rc_ppm: u16 = kani::any();
    let xtal_ppm: u16 = kani::any();
    let hf_fallback: bool = kani::any();
    let has_xtal: bool = kani::any();
    let probe_sel: u8 = kani::any();
    let probe = match probe_sel % 3 {
        0 => XtalProbeOutcome::Skipped,
        1 => XtalProbeOutcome::Oscillating,
        _ => XtalProbeOutcome::TimedOut,
    };

    let clocks = BoardClocks {
        lfclk: if has_xtal {
            LowFreqClockDiscovery::ProbeExternalXtal32k {
                xtal_accuracy_ppm: xtal_ppm,
                rc_accuracy_ppm: raw_rc_ppm,
            }
        } else {
            LowFreqClockDiscovery::InternalRcOnly {
                accuracy_ppm: raw_rc_ppm,
            }
        },
        hf_xtal_ble_lp_fallback: hf_fallback,
    };

    let plan = plan_sleep_clocks(clocks, probe);
    assert!(plan.ble_sca_ppm >= MIN_SLEEP_CLOCK_PPM && plan.ble_sca_ppm <= MAX_SLEEP_CLOCK_PPM);

    if has_xtal && probe == XtalProbeOutcome::Oscillating {
        assert!(
            plan.uses_ext_xtal32k && plan.rtc_slow_clock == RtcSlowClockChoice::ExternalXtal32k
        );
        assert!(!plan.needs_rc_calibration);
        assert!(matches!(
            plan.ble_sleep_clock,
            BleSleepClockChoice::ExternalXtal32k { .. }
        ));
    } else {
        assert!(!plan.uses_ext_xtal32k && plan.rtc_slow_clock == RtcSlowClockChoice::InternalRc);
        assert!(plan.needs_rc_calibration);
        let expected_rc = if raw_rc_ppm == 0 {
            MAX_SLEEP_CLOCK_PPM
        } else {
            raw_rc_ppm
        };
        assert!(plan.accuracy_ppm == expected_rc);
        if hf_fallback || expected_rc > MAX_SLEEP_CLOCK_PPM {
            assert!(plan.ble_sleep_clock == BleSleepClockChoice::MainXtalDivided);
        } else {
            assert!(
                plan.ble_sleep_clock
                    == BleSleepClockChoice::InternalRc {
                        accuracy_ppm: expected_rc
                    }
            );
        }
    }

    // RtcClockRetention roundtrip through RtcAllocator + RtcSlotHandle.
    let mut bank = [0u32; RTC_CLOCK_RETENTION_WORDS];
    let mut alloc = RtcAllocator::for_bank(&bank);
    let Ok(slot) = alloc.carve::<RtcClockRetention>() else {
        panic!("clock slot must fit");
    };
    let period: u32 = kani::any();
    let ret = RtcClockRetention::new(plan, Some(period));
    assert!(slot.stash(&mut bank, &ret).is_ok());
    let Ok(restored) = slot.restore(&bank) else {
        panic!("valid clock retention must restore");
    };
    assert!(restored.plan.uses_ext_xtal32k == plan.uses_ext_xtal32k);
    assert!(restored.plan.ble_sleep_clock == plan.ble_sleep_clock);
    assert!(restored.plan.ble_sca_ppm == plan.ble_sca_ppm);
    if plan.uses_ext_xtal32k || period == 0 {
        assert!(restored.last_rc_period_q19.is_none());
    } else {
        assert!(restored.last_rc_period_q19 == Some(period));
    }

    // BleIdlePolicy & BleCompanionController transitions.
    let timeout_ms: u32 = kani::any();
    let now_ms: u64 = kani::any();
    let elapsed_ms: u64 = kani::any();
    kani::assume(timeout_ms > 0 && timeout_ms <= 600_000);
    kani::assume(elapsed_ms <= 1_000_000 && now_ms <= u64::MAX - elapsed_ms);
    let policy = BleIdlePolicy::for_ble_clock(plan.ble_sleep_clock, timeout_ms);
    let mut ctrl = BleCompanionController::new(policy);
    assert!(ctrl.evaluate(now_ms) == BleIdleAction::None);
    ctrl.on_connect(now_ms);
    let act = ctrl.evaluate(now_ms + elapsed_ms);
    if plan.ble_sleep_clock == BleSleepClockChoice::MainXtalDivided
        && elapsed_ms >= u64::from(timeout_ms)
    {
        assert!(act == BleIdleAction::Disconnect);
    } else {
        assert!(act == BleIdleAction::None);
    }

    kani::cover!(
        !plan.uses_ext_xtal32k && !hf_fallback && raw_rc_ppm > MAX_SLEEP_CLOCK_PPM,
        "unclamped RC > 500 ppm forces MainXtalDivided"
    );
    kani::cover!(
        act == BleIdleAction::Disconnect,
        "MainXtalDivided disconnects after idle timeout"
    );
    kani::cover!(
        plan.uses_ext_xtal32k && act == BleIdleAction::None,
        "ExternalXtal32k stays connected"
    );
}
