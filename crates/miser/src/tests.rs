use crate::battery::{BatteryChemistry, BatterySamplerPolicy};
use crate::clocks::{
    plan_sleep_clocks, BoardClocks, SleepClockState, XtalProbeOutcome, RTC_CLOCK_RETENTION_WORDS,
};
use crate::retention::{
    RetentionError, RtcBlockTag, RtcMarginRetention, RtcRetentionSlot, RTC_MARGIN_RETENTION_WORDS,
};
use crate::rtc_margin::{Confidence, Coverage, RtcMarginEstimator, RtcPolicy};
use crate::sleep_lock::SleepLock;
use crate::storage::{ConfigLoadChoice, InMemoryNorFlash, PersistentConfigStore, SLOT_HEADER_LEN};
use crate::wake_hooks::{HookOutcome, HookSpec, WakePhase, WakeScheduler};

#[test]
fn battery_sampler_rotates_past_three_samples_and_tracks_discharge() {
    let mut pol = BatterySamplerPolicy::new(500, 1_000, 1);
    assert_eq!(pol.record_sample(1_000, 4_200), Some(4_200));
    assert_eq!(pol.record_sample(2_000, 4_200), Some(4_200));
    assert_eq!(pol.record_sample(3_000, 4_200), Some(4_200));
    // Sample 4: single low reading is median-filtered (median(3600, 4200, 4200) == 4200).
    assert_eq!(pol.record_sample(4_000, 3_600), Some(4_200));
    // Sample 5: second low reading rotates slot 1 so median drops to 3600 and EMA drops!
    assert_eq!(pol.record_sample(5_000, 3_600), Some(3_900));
    assert_eq!(pol.record_sample(6_000, 3_600), Some(3_750));
}

#[test]
fn persistent_config_store_probes_streaming_crc_and_scrubs_fallback_buffer() {
    let mut flash = InMemoryNorFlash::<3>::new();
    let mut store = PersistentConfigStore::open(&mut flash).unwrap();
    store.record_boot_start(&mut flash).unwrap();

    let mut big_buf = [0xAAu8; 160];
    let loaded = store.load_active(&flash, &mut big_buf);
    assert_eq!(loaded, ConfigLoadChoice::CompiledDefaults);
    assert!(big_buf.iter().all(|&b| b == 0));

    store.mark_boot_healthy(&mut flash).unwrap();
    let payload_v1 = [0x55u8; 96];
    let mut verify_v1 = [0u8; 96 + SLOT_HEADER_LEN];
    assert_eq!(
        store
            .commit_config(
                &mut flash,
                BatteryChemistry::LiIon,
                3_850,
                &payload_v1,
                &mut verify_v1,
            )
            .unwrap(),
        (PersistentConfigStore::SECTOR_A, 1)
    );

    // Next boot: commit smaller 16 B payload using a tiny verify_buf; probe_slot MUST
    // still see the existing 96 B slot A (seq=1) via streaming CRC and advance to seq=2!
    let mut store2 = PersistentConfigStore::open(&mut flash).unwrap();
    store2.record_boot_start(&mut flash).unwrap();
    let _ = store2.load_active(&flash, &mut big_buf);
    store2.mark_boot_healthy(&mut flash).unwrap();
    let payload_v2 = [0x77u8; 16];
    let mut tiny_verify = [0u8; 16 + SLOT_HEADER_LEN];
    assert_eq!(
        store2
            .commit_config(
                &mut flash,
                BatteryChemistry::LiIon,
                3_850,
                &payload_v2,
                &mut tiny_verify,
            )
            .unwrap(),
        (PersistentConfigStore::SECTOR_B, 2)
    );
}

#[test]
fn retention_rejects_every_intermediate_torn_cut_and_restores_packed_rtc_margin() {
    let mut ram = [0u32; 4];
    assert!(RtcRetentionSlot::<2>::encode_to_slice(
        RtcBlockTag::CLOCK_PLAN,
        1,
        &[11, 22],
        &mut ram,
    ));
    for cut in 1..=4 {
        let mut candidate = ram;
        let mut step = 0usize;
        RtcRetentionSlot::<2>::write_committed(
            RtcBlockTag::CLOCK_PLAN,
            1,
            &[33, 44],
            |idx, val| {
                if step < cut {
                    candidate[idx] = val;
                }
                step += 1;
            },
            || {},
        );
        assert_eq!(
            RtcRetentionSlot::<2>::validate(&candidate, RtcBlockTag::CLOCK_PLAN, 1),
            Err(RetentionError::EmptyOrTorn)
        );
    }

    let policy = RtcPolicy {
        coverage: Coverage::P99,
        confidence: Confidence::C95,
    };
    let mut est = RtcMarginEstimator::new(policy);
    let mut period = 1_000_000u32;
    for i in 1..=305u32 {
        let next = if i % 2 == 0 {
            period + 800
        } else {
            period - 800
        };
        let _ = est.observe_at(i * 1_000, period, next, 5_000);
        period = next;
    }
    let mut margin_words = [0u32; RTC_MARGIN_RETENTION_WORDS];
    assert!(RtcMarginRetention::save_to(&mut margin_words, &est));
    let restored = RtcMarginRetention::load_from(&margin_words, policy).unwrap();
    assert_eq!(restored.estimate().margin_ppm, est.estimate().margin_ppm);
}

#[test]
fn wake_scheduler_and_clock_retention_enforce_headroom_exempt_budget_and_flags() {
    let plan = plan_sleep_clocks(
        BoardClocks::from_has_ext_xtal32k(false, 20),
        XtalProbeOutcome::Skipped,
    );
    let mut clk = SleepClockState::from_plan(plan);
    let mut sched = WakeScheduler::<4>::new(500, 300);
    assert!(clk.sync_rc_cal_hook(&mut sched, 30_000, 400));
    // Headroom-exempt hook (min_radio_headroom_us == 0) whose budget (600) exceeds per_wake_budget_us (500).
    assert!(sched.register(HookSpec {
        id: 3,
        priority: 250,
        phase: WakePhase::PostWake,
        interval_ms: 1_000,
        budget_us: 600,
        min_radio_headroom_us: 0,
        max_overruns: 2,
    }));
    let wp = sched.plan_wake(1_000, 0, Some(1_600));
    assert!(wp.overlap.contains(0));
    assert!(!wp.post_wake.contains(3));
    assert_eq!(sched.stats(3).unwrap().skipped_budget, 1);
    assert_eq!(
        sched.record_completion(0, 1_000, 350),
        HookOutcome::Completed
    );
    assert!(clk.record_rc_cal(16_384_000));

    let mut words = [0u32; RTC_CLOCK_RETENTION_WORDS];
    assert!(clk.save_to_storage(&mut words));
    assert!(SleepClockState::load_from_storage(&words).is_ok());

    let lock = SleepLock::new();
    let g = lock.acquire_no_deep_sleep().expect("acquire deep");
    assert!(lock.can_light_sleep() && !lock.can_deep_sleep());
    drop(g);
    assert!(lock.can_deep_sleep());
}

#[test]
fn sleep_pin_plan_clamps_counts_and_idle_audit_preserves_raw_detail() {
    use crate::dormant::{IdleAuditReport, IdleLeakFlags};
    use crate::sleep_plan::{
        AdaptivePollCadence, IdleSleepTracker, InputPull, PowerLatchMode, PowerRailConfig,
        ResolvedDigitalInput, SleepHoldPin, SleepPinPlan, MAX_DIGITAL_INPUTS, MAX_SLEEP_HOLD_PINS,
    };

    let mut plan = SleepPinPlan::empty();
    assert!(!plan.can_enter_deep_sleep());
    // Non-zero wake_input_count with empty/disabled slots or out-of-range MCU pin MUST NOT allow deep sleep.
    plan.wake_input_count = 2;
    assert!(!plan.can_enter_deep_sleep());
    plan.wake_inputs[0] = Some(ResolvedDigitalInput::unconditional(
        0,
        50,
        InputPull::Up,
        true,
        false,
    ));
    assert!(!plan.can_enter_deep_sleep());
    assert_eq!(plan.retained_pin_mask(&[]), 0);
    plan.wake_inputs[0].as_mut().unwrap().wake_enabled = true;
    assert!(plan.can_enter_deep_sleep());
    assert!(!plan.can_enter_deep_sleep_for_max_pin(47));
    plan.power_rail = Some(PowerRailConfig {
        pin: 43,
        active_low: false,
    });
    plan.power_latch = PowerLatchMode::HoldPin {
        enable_pin: 13,
        button_pin: Some(3),
    };
    plan.sleep_holds[0] = Some(SleepHoldPin { pin: 5, high: true });
    plan.sleep_holds[MAX_SLEEP_HOLD_PINS - 1] = Some(SleepHoldPin {
        pin: 64,
        high: false,
    });
    plan.sleep_hold_count = u8::MAX;
    plan.wake_inputs[0] = Some(ResolvedDigitalInput::unconditional(
        0,
        4,
        InputPull::Up,
        true,
        true,
    ));
    plan.wake_input_count = (MAX_DIGITAL_INPUTS + 5) as u8;

    assert!(plan.can_enter_deep_sleep());
    assert_eq!(plan.sleep_holds().len(), MAX_SLEEP_HOLD_PINS);
    assert_eq!(plan.wake_inputs().len(), MAX_DIGITAL_INPUTS);
    let mask = plan.retained_pin_mask(&[25, 70]);
    for pin in [43u8, 13, 3, 5, 4, 25] {
        assert_ne!(mask & (1u64 << pin), 0);
    }
    assert_eq!(
        mask,
        (1u64 << 43) | (1u64 << 13) | (1u64 << 3) | (1u64 << 5) | (1u64 << 4) | (1u64 << 25)
    );

    let mut tracker = IdleSleepTracker::new();
    assert!(!tracker.tick(5_000, false, 4_000, 60, 10));
    assert!(!tracker.tick(6_000, true, 4_000, 60, 10));
    assert!(tracker.tick(4_000, false, 4_000, 60, 10));

    let mut cadence = AdaptivePollCadence::new(50, 250, 100);
    assert_eq!(cadence.next_interval_ms(false, 50), 50);
    assert_eq!(cadence.next_interval_ms(false, 50), 250);
    assert_eq!(cadence.next_interval_ms(true, 250), 50);

    let mut flags = IdleLeakFlags::NONE;
    flags.set(IdleLeakFlags::GPIO_HIGH_ACC);
    flags.set(IdleLeakFlags::POWER_OR_CLOCK);
    let report = IdleAuditReport::with_raw_detail(flags, 0x0014_0400);
    assert!(!report.is_clean());
    assert_eq!(report.raw_detail, 0x0014_0400);
    assert!(flags.contains(IdleLeakFlags::GPIO_HIGH_ACC));
    assert!(flags.contains(IdleLeakFlags::POWER_OR_CLOCK));
}

#[test]
fn hyp01_rtc_allocator_streams_clock_margin_and_client_slots_bit_compatible() {
    use crate::clocks::{BleSleepClockChoice, LowFreqClockDiscovery, RtcClockRetention};
    use crate::retention::{RtcAllocator, RtcStorable, RtcWordBank};

    #[derive(Debug, PartialEq, Eq)]
    struct ClientBlock([u32; 3]);
    impl RtcStorable for ClientBlock {
        const TAG: RtcBlockTag = RtcBlockTag(0x10);
        const VERSION: u8 = 1;
        const PAYLOAD_WORDS: usize = 3;
        fn payload_word(&self, idx: usize) -> u32 {
            self.0[idx]
        }
        fn decode_from_words(read_word: impl Fn(usize) -> u32) -> Result<Self, RetentionError> {
            Ok(Self([read_word(0), read_word(1), read_word(2)]))
        }
    }

    // Single shared bank holding RtcClockRetention (4w) + RtcMarginEstimator (21w) + ClientBlock (5w) = 30 words.
    let mut bank = [0u32; 30];
    let mut alloc = RtcAllocator::for_bank(&bank);
    let clk_slot = alloc.carve::<RtcClockRetention>().unwrap();
    let margin_slot = alloc.carve::<RtcMarginEstimator>().unwrap();
    let client_slot = alloc.carve::<ClientBlock>().unwrap();
    assert_eq!(clk_slot.base_word(), 0);
    assert_eq!(margin_slot.base_word(), 4);
    assert_eq!(client_slot.base_word(), 25);
    assert_eq!(alloc.remaining_words(), 0);
    assert_eq!(
        alloc.carve::<ClientBlock>().unwrap_err(),
        RetentionError::BankTooSmall
    );

    let plan = plan_sleep_clocks(
        BoardClocks {
            lfclk: LowFreqClockDiscovery::InternalRcOnly { accuracy_ppm: 631 },
            hf_xtal_ble_lp_fallback: false,
        },
        XtalProbeOutcome::Skipped,
    );
    assert_eq!(plan.accuracy_ppm, 631);
    assert_eq!(plan.ble_sleep_clock, BleSleepClockChoice::MainXtalDivided);
    assert_eq!(plan.ble_sca_ppm, 500);

    let clk_ret = RtcClockRetention::new(plan, Some(16_384_000));
    clk_slot.stash(&mut bank, &clk_ret).unwrap();
    let restored_clk = clk_slot.restore(&bank).unwrap();
    assert_eq!(restored_clk.last_rc_period_q19, Some(16_384_000));
    assert_eq!(
        restored_clk.plan.ble_sleep_clock,
        BleSleepClockChoice::MainXtalDivided
    );

    let policy = RtcPolicy {
        coverage: Coverage::P99,
        confidence: Confidence::C95,
    };
    let mut est = RtcMarginEstimator::new(policy);
    let _ = est.observe_at(1_000, 1_000_000, 1_000_500, 5_000);
    margin_slot.stash(&mut bank, &est).unwrap();

    // Verify bit-for-bit compatibility with legacy RtcMarginRetention!
    let mut legacy = [0u32; RTC_MARGIN_RETENTION_WORDS];
    assert!(RtcMarginRetention::save_to(&mut legacy, &est));
    assert_eq!(&bank[4..25], &legacy[..]);
    assert_eq!(
        margin_slot.restore(&bank).unwrap().estimate(),
        est.estimate()
    );

    let cli = ClientBlock([0xDEAD_BEEF, 0xCAFE_BABE, 42]);
    let mut bank_slice: &mut [u32] = &mut bank[..];
    client_slot.stash(&mut bank_slice, &cli).unwrap();
    assert_eq!(client_slot.restore(&bank_slice), Ok(cli));
    assert_eq!(bank_slice.len_words(), 30);
}

#[test]
fn hyp02_and_hyp03_deep_sleep_permit_and_od139_ble_idle_policy() {
    use crate::clocks::{
        BleCompanionController, BleIdleAction, BleIdlePolicy, BleSleepClockChoice,
        LowFreqClockDiscovery,
    };
    use crate::sleep_lock::{DeepSleepDenyReason, DeepSleepPermit, DeepSleepWakeContext};
    use crate::sleep_plan::{InputPull, PowerLatchMode, ResolvedDigitalInput, SleepPinPlan};

    // PoweredSubsystem wake pin (e.g., LoRa DIO1) only permits deep sleep when autonomous_subsys_awake == true.
    let mut plan = SleepPinPlan::empty();
    plan.wake_inputs[0] = Some(ResolvedDigitalInput::powered_subsystem(
        0,
        10,
        InputPull::None,
        false,
        true,
    ));
    plan.wake_input_count = 1;
    assert!(!plan.has_unconditional_external_wake_up_to(21));
    assert!(plan.has_powered_subsystem_wake_up_to(21));
    assert!(!plan.can_enter_wakeable_deep_sleep_for_max_pin(21, false, false, false));
    assert!(plan.can_enter_wakeable_deep_sleep_for_max_pin(21, false, false, true));

    // Power latch alone is NOT wakeable deep sleep unless allow_power_latch_shutdown is true.
    let mut latch_only = SleepPinPlan::empty();
    latch_only.power_latch = PowerLatchMode::HoldPin {
        enable_pin: 13,
        button_pin: None,
    };
    let lock = SleepLock::new();
    assert_eq!(
        DeepSleepPermit::try_new(
            &lock,
            &latch_only,
            DeepSleepWakeContext::wakeable(47, false, false, false),
        )
        .unwrap_err(),
        DeepSleepDenyReason::NoWakeSource
    );
    assert!(DeepSleepPermit::try_new(
        &lock,
        &latch_only,
        DeepSleepWakeContext {
            max_wake_pin: 47,
            timer_wake_capable: false,
            timer_armed: false,
            autonomous_subsys_awake: false,
            allow_power_latch_shutdown: true,
        },
    )
    .is_ok());

    // nRF52840 System OFF with timer_armed == true MUST fail closed with TimerWakeUnsupported.
    assert_eq!(
        DeepSleepPermit::try_new(
            &lock,
            &plan,
            DeepSleepWakeContext::wakeable(47, false, true, true),
        )
        .unwrap_err(),
        DeepSleepDenyReason::TimerWakeUnsupported
    );

    // OD-139 RC cases: p50 = 631 ppm, p95 = 3145 ppm -> MainXtalDivided -> DisconnectAfterIdle.
    for ppm in [631u16, 3_145] {
        let p = plan_sleep_clocks(
            BoardClocks {
                lfclk: LowFreqClockDiscovery::InternalRcOnly { accuracy_ppm: ppm },
                hf_xtal_ble_lp_fallback: false,
            },
            XtalProbeOutcome::Skipped,
        );
        assert_eq!(p.accuracy_ppm, ppm);
        assert_eq!(p.ble_sleep_clock, BleSleepClockChoice::MainXtalDivided);
        assert_eq!(p.ble_sca_ppm, 500);
        let policy = BleIdlePolicy::for_ble_clock(p.ble_sleep_clock, 30_000);
        assert_eq!(
            policy,
            BleIdlePolicy::DisconnectAfterIdle {
                idle_timeout_ms: 30_000
            }
        );
        let mut ctrl = BleCompanionController::new(policy);
        ctrl.on_connect(1_000);
        assert_eq!(ctrl.evaluate(30_999), BleIdleAction::None);
        assert_eq!(ctrl.evaluate(31_000), BleIdleAction::Disconnect);
        ctrl.on_activity(30_500);
        assert_eq!(ctrl.evaluate(31_000), BleIdleAction::None);
        assert_eq!(ctrl.evaluate(60_500), BleIdleAction::Disconnect);
    }
}

#[test]
fn domain_newtypes_are_zero_cost_and_validate_boundaries() {
    use crate::pins::{PinNumber, PinReservationSet, PIN_UNUSED};
    use crate::storage::{SectorIdx, SlotGeneration};

    assert_eq!(core::mem::size_of::<PinNumber>(), 1);
    assert_eq!(core::mem::size_of::<SectorIdx>(), 1);
    assert_eq!(core::mem::size_of::<SlotGeneration>(), 4);

    assert_eq!(PinNumber::new(PIN_UNUSED), None);
    let p7 = PinNumber::new(7).expect("pin 7 valid");
    assert_eq!(p7.raw(), 7);

    let mut pins = PinReservationSet::<4>::new();
    assert!(pins.reserve_pin(None).is_ok());
    assert!(pins.reserve_pin(Some(p7)).is_ok());
    assert!(pins.contains_pin(p7));
    assert!(pins.reserve_pin(Some(p7)).is_err());

    assert_eq!(SectorIdx::new(0), Some(SectorIdx::SECTOR_A));
    assert_eq!(SectorIdx::new(1), Some(SectorIdx::SECTOR_B));
    assert_eq!(SectorIdx::new(2), Some(SectorIdx::SECTOR_BOOT_LOG));
    assert_eq!(SectorIdx::new(3), None);

    assert_eq!(SlotGeneration::new(0), None);
    let g1 = SlotGeneration::new(1).expect("gen 1 valid");
    assert_eq!(g1.checked_next(), SlotGeneration::new(2));
    assert_eq!(
        SlotGeneration::new(u32::MAX)
            .expect("max valid")
            .checked_next(),
        None
    );
}

#[test]
fn linear_obligations_clean_surrender_and_abort_paths() {
    use crate::battery::BatteryChemistry;
    use crate::dormant::RailPowerGate;
    use crate::retention::{RetentionError, RtcAllocator, RtcBlockTag, RtcSlotHandle, RtcStorable};
    use crate::sleep_lock::{SleepLevel, SleepLock};
    use crate::storage::{InMemoryNorFlash, PersistentConfigStore, SectorIdx, SlotGeneration};

    // 1. FlashWriteTx clean commit and explicit abort_and_quarantine
    let mut flash = InMemoryNorFlash::<3>::new();
    let mut store = PersistentConfigStore::open(&mut flash).expect("open");
    store.record_boot_start(&mut flash).expect("boot start");
    store.mark_boot_healthy(&mut flash).expect("boot healthy");

    let tx_abort = store
        .begin_commit(&mut flash, BatteryChemistry::LiIon, 3_900, b"abort-me")
        .expect("begin abort");
    assert_eq!(tx_abort.target_sector(), SectorIdx::SECTOR_A);
    assert_eq!(
        tx_abort.next_generation(),
        SlotGeneration::new(1).expect("g1")
    );
    tx_abort.abort_and_quarantine().expect("abort");
    assert!(!store.committed_this_boot());

    let mut verify = [0u8; 16];
    let mut tx_ok = store
        .begin_commit(&mut flash, BatteryChemistry::LiIon, 3_900, b"commit-ok")
        .expect("begin commit");
    tx_ok.write_payload(b"commit-ok").expect("write");
    let (sec, gen) = tx_ok
        .commit_after_payload(b"commit-ok", &mut verify)
        .expect("commit");
    assert_eq!(sec, SectorIdx::SECTOR_A);
    assert_eq!(gen, SlotGeneration::new(1).expect("g1"));
    assert!(store.committed_this_boot());

    // 2. RailPowerGuard explicit park
    let mut rail = RailPowerGate::new(true);
    let (guard, level) = rail.acquire_guard().expect("acquire");
    assert!(level);
    let parked_level = guard.park().expect("park");
    assert!(!parked_level);
    assert!(!rail.is_energized());

    // 3. SleepLockToken explicit release
    let lock = SleepLock::new();
    let tok = lock.acquire_linear_no_light_sleep().expect("acquire light");
    assert_eq!(tok.level(), SleepLevel::Light);
    assert!(!lock.can_light_sleep());
    tok.release();
    assert!(lock.can_deep_sleep());

    // 4. RtcStagingTx clean commit and explicit abort
    #[derive(Debug, PartialEq, Eq)]
    struct WordVal(u32);
    impl RtcStorable for WordVal {
        const TAG: RtcBlockTag = RtcBlockTag(0x21);
        const VERSION: u8 = 1;
        const PAYLOAD_WORDS: usize = 1;
        fn payload_word(&self, _idx: usize) -> u32 {
            self.0
        }
        fn decode_from_words(read_word: impl Fn(usize) -> u32) -> Result<Self, RetentionError> {
            Ok(Self(read_word(0)))
        }
    }
    let mut bank = [0u32; 8];
    let mut alloc = RtcAllocator::for_bank(&bank);
    let handle: RtcSlotHandle<WordVal> = alloc.carve().expect("carve");
    let mut rtc_tx = handle.begin_stash(&mut bank).expect("begin_stash");
    rtc_tx.write_payload(&WordVal(0xCAFE_BABE));
    rtc_tx.commit().expect("commit");
    assert_eq!(handle.restore(&bank), Ok(WordVal(0xCAFE_BABE)));

    let rtc_abort = handle.begin_stash(&mut bank).expect("begin_stash abort");
    rtc_abort.abort();
    assert_eq!(handle.restore(&bank), Err(RetentionError::EmptyOrTorn));
}

#[test]
#[should_panic(
    expected = "FlashWriteTx dropped without explicit commit_after_payload() or abort_and_quarantine()!"
)]
fn flash_write_tx_silent_drop_trips_drop_bomb() {
    use crate::battery::BatteryChemistry;
    use crate::storage::{InMemoryNorFlash, PersistentConfigStore};

    let mut flash = InMemoryNorFlash::<3>::new();
    let mut store = PersistentConfigStore::open(&mut flash).expect("open");
    store.record_boot_start(&mut flash).expect("boot start");
    store.mark_boot_healthy(&mut flash).expect("boot healthy");
    let _tx = store
        .begin_commit(&mut flash, BatteryChemistry::LiIon, 3_900, b"leaked")
        .expect("begin");
}

#[test]
#[should_panic(expected = "RailPowerGuard dropped without explicit park()!")]
fn rail_power_guard_silent_drop_trips_drop_bomb() {
    use crate::dormant::RailPowerGate;
    let mut rail = RailPowerGate::new(true);
    let (_guard, _) = rail.acquire_guard().expect("acquire");
}

#[test]
#[should_panic(expected = "SleepLockToken dropped without explicit release()!")]
fn sleep_lock_token_silent_drop_trips_drop_bomb() {
    use crate::sleep_lock::SleepLock;
    let lock = SleepLock::new();
    let _tok = lock.acquire_linear_no_deep_sleep().expect("acquire deep");
}

#[test]
fn sleep_lock_checked_u16_max_fails_closed_without_undercount() {
    use crate::sleep_lock::{SleepLock, SleepLockCapacityError};

    let lock = SleepLock::new();
    lock.seed_counts_for_test(u16::MAX, u16::MAX);
    assert!(!lock.can_light_sleep());
    assert!(!lock.can_deep_sleep());

    assert_eq!(
        lock.acquire_no_light_sleep().unwrap_err(),
        SleepLockCapacityError::LightCounterFull
    );
    assert_eq!(
        lock.acquire_linear_no_light_sleep().unwrap_err(),
        SleepLockCapacityError::LightCounterFull
    );
    assert_eq!(
        lock.acquire_no_deep_sleep().unwrap_err(),
        SleepLockCapacityError::DeepCounterFull
    );
    assert_eq!(
        lock.acquire_linear_no_deep_sleep().unwrap_err(),
        SleepLockCapacityError::DeepCounterFull
    );
    assert_eq!(lock.active_light_guards(), u16::MAX);
    assert_eq!(lock.active_deep_guards(), u16::MAX);
    assert!(!lock.can_light_sleep());
    assert!(!lock.can_deep_sleep());

    // At u16::MAX - 1, exactly one more acquisition succeeds; the next fails closed,
    // and releasing the acquired token restores u16::MAX - 1 (never 0).
    lock.seed_counts_for_test(u16::MAX - 1, u16::MAX - 1);
    let tok_l = lock.acquire_linear_no_light_sleep().expect("fits at MAX-1");
    let tok_d = lock.acquire_linear_no_deep_sleep().expect("fits at MAX-1");
    assert_eq!(lock.active_light_guards(), u16::MAX);
    assert_eq!(lock.active_deep_guards(), u16::MAX);
    assert_eq!(
        lock.acquire_no_light_sleep().unwrap_err(),
        SleepLockCapacityError::LightCounterFull
    );
    assert_eq!(
        lock.acquire_no_deep_sleep().unwrap_err(),
        SleepLockCapacityError::DeepCounterFull
    );
    tok_l.release();
    tok_d.release();
    assert_eq!(lock.active_light_guards(), u16::MAX - 1);
    assert_eq!(lock.active_deep_guards(), u16::MAX - 1);
    assert!(!lock.can_light_sleep());
    assert!(!lock.can_deep_sleep());
}

#[test]
#[should_panic(expected = "RtcStagingTx dropped without explicit commit() or abort()!")]
fn rtc_staging_tx_silent_drop_trips_drop_bomb() {
    use crate::retention::{RetentionError, RtcAllocator, RtcBlockTag, RtcSlotHandle, RtcStorable};
    struct WordVal(u32);
    impl RtcStorable for WordVal {
        const TAG: RtcBlockTag = RtcBlockTag(0x22);
        const VERSION: u8 = 1;
        const PAYLOAD_WORDS: usize = 1;
        fn payload_word(&self, _idx: usize) -> u32 {
            self.0
        }
        fn decode_from_words(read_word: impl Fn(usize) -> u32) -> Result<Self, RetentionError> {
            Ok(Self(read_word(0)))
        }
    }
    let mut bank = [0u32; 8];
    let mut alloc = RtcAllocator::for_bank(&bank);
    let handle: RtcSlotHandle<WordVal> = alloc.carve().expect("carve");
    let _tx = handle.begin_stash(&mut bank).expect("begin_stash");
}

#[test]
fn scavenge_session_composes_real_sleep_lock_scheduler_battery_and_idle_tracker() {
    use crate::scavenge::{
        BatterySkipReason, PowerState, ScavengeConfig, ScavengeSession, WakeSource,
    };
    use crate::sleep_lock::SleepLock;
    use crate::wake_hooks::MAX_AGED_PRIORITY;

    let lock = SleepLock::new();
    let cfg = ScavengeConfig {
        tick_ms: 1_000,
        post_load_holdoff_ticks: 1,
        base_batt_prio: 253,
        req_ble_headroom_us: 2_000,
        idle_deep_sleep_ticks: 2,
        batt_ema_shift: 2,
    };
    let mut s = ScavengeSession::new(&lock, cfg);
    assert_eq!(s.power(), PowerState::LightSleep);

    // 1. Panel-start heavy load: ladder ADC runs without RC cal, decoupled switched-divider ADC
    //    succeeds under NoLightSleep even during heavy load, while OCV battery sampling holds off!
    assert!(s.begin_panel_start(3_000).unwrap());
    assert_eq!(s.wake_source(), WakeSource::PanelStart);
    assert_eq!(lock.active_light_guards(), 1);
    assert_eq!(lock.active_deep_guards(), 1);

    let ladder = s.begin_ladder_adc().unwrap().unwrap();
    assert!(!ladder.overlap_rc_cal());
    assert_eq!(lock.active_light_guards(), 2);
    s.finish_ladder_adc(ladder, 3_000).unwrap();

    let sw_div = s.begin_switched_adc().unwrap().unwrap();
    assert!(s.divider_enabled() && s.heavy_load_active() && lock.active_light_guards() == 2);
    s.finish_switched_adc(sw_div).unwrap();
    assert!(!s.divider_enabled() && lock.active_light_guards() == 1);

    assert_eq!(
        s.try_begin_battery_ocv().unwrap_err(),
        BatterySkipReason::LoadDroopHoldoff
    );
    assert!(s.end_panel_load());
    assert_eq!(s.droop_holdoff_ticks(), 1);
    assert!(s.return_to_light_sleep());

    // 2. BLE connect + disconnect wake slot: ladder ADC overlaps RC_CAL, shrunk BLE headroom
    //    runs exempt WDT and ages HOOK_BATTERY up to MAX_AGED_PRIORITY = 254 clamp!
    assert!(s.on_ble_connect().unwrap());
    assert_eq!(lock.active_deep_guards(), 1);
    assert!(s.on_ble_disconnect_opportunity(3_000).unwrap());
    assert_eq!(lock.active_deep_guards(), 0);
    let ladder2 = s.begin_ladder_adc().unwrap().unwrap();
    assert!(ladder2.overlap_rc_cal());
    s.finish_ladder_adc(ladder2, 1_000).unwrap();
    assert!(s.run_exempt_wdt());
    assert!(s.return_to_light_sleep());

    assert!(s.tick_settled(3_000));
    assert_eq!(s.droop_holdoff_ticks(), 0);
    assert!(s.enter_ble_slot(1_000).unwrap());
    assert_eq!(
        s.try_begin_battery_ocv().unwrap_err(),
        BatterySkipReason::TightBleHeadroom
    );
    assert_eq!(s.batt_prio(), MAX_AGED_PRIORITY);
    assert!(s.return_to_light_sleep());

    assert!(s.tick_settled(3_000));
    assert!(s.enter_ble_slot(1_000).unwrap());
    assert_eq!(
        s.try_begin_battery_ocv().unwrap_err(),
        BatterySkipReason::TightBleHeadroom
    );
    assert_eq!(s.batt_prio(), MAX_AGED_PRIORITY);
    assert!(s.return_to_light_sleep());

    // 3. Quiet idle-timer wake after holdoff settled: abort cleans up divider, then OCV succeeds -> DeepSleep!
    assert!(s.tick_settled(3_000));
    assert!(s.enter_idle_timer(3_000).unwrap());
    let ocv_abort = s.try_begin_battery_ocv().unwrap();
    assert!(s.divider_enabled() && lock.active_light_guards() == 2);
    s.abort_battery_ocv(ocv_abort).unwrap();
    assert!(!s.divider_enabled() && s.batt_due());

    let ocv_ok = s.try_begin_battery_ocv().unwrap();
    assert_eq!(s.finish_battery_ocv(ocv_ok, 3_980).unwrap(), Some(3_980));
    assert_eq!(s.batt_prio(), 253);
    assert!(s.return_to_light_sleep());
    assert!(s.try_enter_deep_sleep());
    assert_eq!(s.power(), PowerState::DeepSleep);
    assert!(s.teardown());
}

#[test]
fn deadline_slot_singleton_and_bounded_table_retain_semantics() {
    use crate::handoff::SleepHold;
    use crate::table::{BoundedTable, TableEntry, UpsertOutcome};
    use crate::timer::DeadlineSlot;

    let mut hold = DeadlineSlot::new();
    assert!(!hold.arm_hold_at(100, 250, |_| false));
    assert_eq!(hold.sleep_hold(), SleepHold::HoldWarmSram);
    assert_eq!(
        hold.poll_retry_at(300, |at| at == 300),
        SleepHold::HoldWarmSram
    );
    assert!(hold.take_due_at(300));
    assert_eq!(hold.sleep_hold(), SleepHold::Idle);

    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    struct Item(u8, u8);
    impl TableEntry for Item {
        type Key = u8;
        type Tier = u8;
        fn key(&self) -> u8 {
            self.0
        }
        fn tier(&self) -> u8 {
            self.1
        }
        fn eviction_rank(&self) -> u32 {
            u32::from(self.0)
        }
        fn is_high_tier(&self) -> bool {
            self.1 >= 2
        }
        fn refresh_from(&mut self, inc: Self) {
            if inc.1 > self.1 {
                self.1 = inc.1;
            }
        }
    }
    let mut tbl: BoundedTable<Item, 3, 1> = BoundedTable::new();
    assert!(matches!(
        tbl.upsert(Item(1, 1)),
        Ok(UpsertOutcome::Inserted { .. })
    ));
    assert!(matches!(
        tbl.upsert(Item(2, 1)),
        Ok(UpsertOutcome::Inserted { .. })
    ));
    assert!(tbl.upsert(Item(3, 1)).is_err());
    tbl.retain(|it| it.0 != 1);
    assert_eq!(tbl.len(), 1);
    assert!(matches!(
        tbl.upsert(Item(3, 1)),
        Ok(UpsertOutcome::Inserted { .. })
    ));
}

#[test]
#[should_panic(expected = "ArmedTimerGuard dropped without consume() or disarm_on_rollback()")]
fn armed_timer_guard_silent_drop_trips_drop_bomb() {
    use crate::timer::ArmedTimerGuard;
    let _g = ArmedTimerGuard::arm_timer(500, 1u8, |_, _| true).unwrap();
}

#[test]
#[should_panic(expected = "LeaseSlot dropped while occupied")]
fn lease_slot_occupied_drop_trips_drop_bomb() {
    use crate::lease::LeaseSlot;
    let _slot = LeaseSlot::occupied(99u16);
}

#[test]
#[should_panic(expected = "LeaseSlot dropped while occupied")]
fn window_lease_open_drop_trips_drop_bomb() {
    use crate::lease::WindowLease;
    let mut win: WindowLease<u8, u16> = WindowLease::idle();
    win.open_until(
        500,
        1,
        |_, _| true,
        |g| {
            let _ = g.consume();
            Ok::<_, (_, ())>(77u16)
        },
    )
    .unwrap();
}

#[test]
#[should_panic(expected = "LeaseSlot dropped while occupied")]
fn window_lease_pending_reap_drop_trips_drop_bomb() {
    use crate::lease::WindowLease;
    let mut win: WindowLease<u8, u16> = WindowLease::idle();
    win.open_until(
        500,
        1,
        |_, _| true,
        |g| {
            let _ = g.consume();
            Ok::<_, (_, ())>(88u16)
        },
    )
    .unwrap();
    assert!(!win.close_if_due(500, 1, Err));
    assert!(win.is_pending_reap());
}

#[test]
#[should_panic(expected = "SleepLockToken dropped without explicit release()!")]
fn adc_guard_silent_drop_trips_drop_bomb() {
    use crate::scavenge::{ScavengeConfig, ScavengeSession};
    use crate::sleep_lock::SleepLock;
    let lock = SleepLock::new();
    let mut s = ScavengeSession::new(&lock, ScavengeConfig::DEFAULT);
    s.enter_ble_slot(3_000).unwrap();
    let g = s.begin_ladder_adc().unwrap().unwrap();
    assert!(!s.teardown(), "teardown must refuse while AdcGuard is live");
    core::mem::forget(s);
    drop(g);
}

#[test]
#[should_panic(expected = "SleepLockToken dropped without explicit release()!")]
fn divider_guard_silent_drop_trips_drop_bomb() {
    use crate::scavenge::{ScavengeConfig, ScavengeSession};
    use crate::sleep_lock::SleepLock;
    let lock = SleepLock::new();
    let mut s = ScavengeSession::new(&lock, ScavengeConfig::DEFAULT);
    s.enter_ble_slot(3_000).unwrap();
    let g = s.begin_switched_adc().unwrap().unwrap();
    assert!(
        !s.teardown(),
        "teardown must refuse while DividerGuard is live"
    );
    core::mem::forget(s);
    drop(g);
}

#[test]
fn cooperative_sibling_sleep_guard_and_external_load_interleave_cleanly() {
    use crate::scavenge::{BatterySkipReason, ScavengeConfig, ScavengeSession};
    use crate::sleep_lock::SleepLock;

    let lock = SleepLock::new();
    let cfg = ScavengeConfig {
        idle_deep_sleep_ticks: 1,
        ..ScavengeConfig::DEFAULT
    };
    let mut s = ScavengeSession::new(&lock, cfg);

    // Sibling cooperative task (e.g. BLE / SPI task) acquires a concurrent `SleepGuard` on `&lock`
    // while `ScavengeSession` enters a wake cycle:
    let sibling_guard = lock.acquire_no_light_sleep().unwrap();
    assert!(s.enter_ble_slot(3_000).unwrap());
    assert_eq!(lock.active_light_guards(), 2);

    // `ScavengeSession` releases its own wake_lock cleanly even while sibling is still active,
    // while `lock` continues blocking light/deep sleep until sibling drops!
    assert!(s.return_to_light_sleep());
    assert_eq!(lock.active_light_guards(), 1);
    assert!(!lock.can_light_sleep());
    assert!(s.tick_settled(3_000));
    assert!(!s.try_enter_deep_sleep());

    // Sibling finishes -> light/deep sleep unblocked; atomic `sync_external_load` arms OCV holdoff:
    drop(sibling_guard);
    assert!(lock.can_deep_sleep());
    s.sync_external_load(false, 1);
    assert!(s.enter_idle_timer(3_000).unwrap());
    assert_eq!(
        s.try_begin_battery_ocv().unwrap_err(),
        BatterySkipReason::LoadDroopHoldoff
    );
    assert!(s.return_to_light_sleep());
    assert!(s.tick_settled(3_000));
    assert!(s.try_enter_deep_sleep());
    assert!(s.teardown());
}

#[test]
fn scavenge_overlapping_loads_and_cross_session_guard_fencing() {
    use crate::scavenge::{AdcTask, BatterySkipReason, ScavengeConfig, ScavengeSession};
    use crate::sleep_lock::SleepLock;

    let lock = SleepLock::new();
    let mut s1 = ScavengeSession::new(&lock, ScavengeConfig::DEFAULT);
    let mut s2 = ScavengeSession::new(&lock, ScavengeConfig::DEFAULT);

    // Overlapping panel + external load: neither can clear the other prematurely.
    s1.sync_external_load(true, 1);
    assert!(s1.external_load_active() && s1.heavy_load_active() && !s1.can_sample_ocv());
    assert!(s1.begin_panel_start(3_000).unwrap());
    assert!(s1.panel_load_active() && s1.external_load_active() && s1.heavy_load_active());

    // External load ending while panel is still active must keep heavy_load_active & droop on!
    s1.sync_external_load(false, 2);
    assert!(s1.panel_load_active() && !s1.external_load_active() && s1.heavy_load_active());
    assert_eq!(
        s1.try_begin_battery_ocv().unwrap_err(),
        BatterySkipReason::LoadDroopHoldoff
    );

    // Cross-session guard rejection with BOTH sessions simultaneously active in the SAME
    // ADC task & generation — first on a SHARED `SleepLock`, then on DISTINCT `SleepLock`s!
    assert!(s2.enter_ble_slot(3_000).unwrap());
    let g1 = s1.begin_ladder_adc().unwrap().unwrap();
    let g2 = s2.begin_ladder_adc().unwrap().unwrap();
    assert!(!g1.overlap_rc_cal());
    assert!(!s1.teardown() && !s2.teardown());
    let g1 = s2.finish_ladder_adc(g1, 3_000).unwrap_err();
    let g2 = s1.finish_ladder_adc(g2, 3_000).unwrap_err();
    assert_eq!(s1.adc_task(), AdcTask::Ladder);
    assert_eq!(s2.adc_task(), AdcTask::Ladder);
    assert_eq!(lock.active_light_guards(), 4);
    s1.finish_ladder_adc(g1, 3_000).unwrap();
    s2.finish_ladder_adc(g2, 3_000).unwrap();

    // Distinct `SleepLock`s (both allocate session_id == 1 and generation == 1!):
    let lock_a = SleepLock::new();
    let lock_b = SleepLock::new();
    let mut sa = ScavengeSession::new(&lock_a, ScavengeConfig::DEFAULT);
    let mut sb = ScavengeSession::new(&lock_b, ScavengeConfig::DEFAULT);
    assert!(sa.enter_ble_slot(3_000).unwrap());
    assert!(sb.enter_ble_slot(3_000).unwrap());
    let da = sa.begin_switched_adc().unwrap().unwrap();
    let db = sb.begin_switched_adc().unwrap().unwrap();
    let da = sb.finish_switched_adc(da).unwrap_err();
    let db = sa.finish_switched_adc(db).unwrap_err();
    assert!(sa.divider_enabled() && sb.divider_enabled());
    assert!(!sa.teardown() && !sb.teardown());
    assert_eq!(lock_a.active_light_guards(), 2);
    assert_eq!(lock_b.active_light_guards(), 2);
    sa.finish_switched_adc(da).unwrap();
    sb.finish_switched_adc(db).unwrap();
    assert!(sa.teardown() && sb.teardown());

    let d1 = s1.begin_switched_adc().unwrap().unwrap();
    let d2 = s2.begin_switched_adc().unwrap().unwrap();
    let d1 = s2.finish_switched_adc(d1).unwrap_err();
    let d2 = s1.finish_switched_adc(d2).unwrap_err();
    assert!(s1.divider_enabled() && s2.divider_enabled());
    s1.finish_switched_adc(d1).unwrap();
    s2.finish_switched_adc(d2).unwrap();

    // Reverse overlap: external load starts before panel ends; panel ending keeps heavy load on!
    s1.sync_external_load(true, 3);
    assert!(s1.end_panel_load());
    assert!(!s1.panel_load_active() && s1.external_load_active() && s1.heavy_load_active());
    assert!(s1.return_to_light_sleep());
    // External load alone blocks idle accumulation and deep sleep!
    assert!(s1.tick_settled(3_000));
    assert_eq!(s1.idle_ticks(), 0);
    assert!(!s1.try_enter_deep_sleep());
    s1.sync_external_load(false, 4);
    assert!(!s1.heavy_load_active());
    assert_eq!(s1.droop_holdoff_ticks(), 1);
    assert!(s1.teardown() && s2.teardown());
}

#[test]
fn packed_struct_size_budgets() {
    use crate::battery::BatterySamplerPolicy;
    use crate::cadence::RadioCadence;
    use crate::clocks::BleCompanionController;
    use crate::pins::PinReservationSet;
    use crate::scavenge::ScavengeSession;
    use crate::sleep_lock::ActiveWindowTracker;
    use crate::sleep_plan::SleepPinPlan;
    use crate::storage::{BootLog, PersistentConfigStore};
    use crate::table::BoundedSet;
    use crate::wake_hooks::{HookList, WakePlan, WakeScheduler};
    use core::mem::size_of;

    assert_eq!(size_of::<ActiveWindowTracker>(), 32);
    assert_eq!(size_of::<BatterySamplerPolicy>(), 48);
    assert_eq!(size_of::<RadioCadence>(), 24);
    assert_eq!(size_of::<BleCompanionController>(), 16);
    assert_eq!(size_of::<PinReservationSet<16>>(), 36);
    assert_eq!(size_of::<SleepPinPlan>(), 72);
    assert_eq!(size_of::<HookList<3>>(), 6);
    assert_eq!(size_of::<WakePlan<3>>(), 20);
    assert_eq!(size_of::<WakeScheduler<3>>(), 160);
    assert_eq!(size_of::<BoundedSet<u16, 4>>(), 18);
    assert!(size_of::<BootLog>() <= 16);
    assert!(size_of::<PersistentConfigStore>() <= 24);
    assert!(size_of::<ScavengeSession<'_>>() <= 320);
}

#[test]
#[should_panic(expected = "LeaseSlot dropped while occupied")]
fn lease_slot_occupied_inner_drop_bomb_unwinds_without_double_panic() {
    use crate::lease::LeaseSlot;

    struct InnerDropBomb;
    impl Drop for InnerDropBomb {
        fn drop(&mut self) {
            panic!("inner drop-bomb must not double-panic during LeaseSlot unwind");
        }
    }

    let mut slot = LeaseSlot::empty();
    assert!(slot.is_empty());
    assert!(slot.install_empty(InnerDropBomb).is_ok());
    assert!(!slot.is_empty() && slot.is_occupied());
    drop(slot);
}

#[test]
fn deadline_slot_handoff_returns_to_idle_and_coalesces_earliest_retry() {
    use crate::handoff::SleepHold;
    use crate::timer::DeadlineSlot;

    let mut slot: DeadlineSlot<u8> = DeadlineSlot::new();
    let mut emitted = [None; 4];
    let mut emit_idx = 0usize;

    // 1. Accepted handoff returns to Idle immediately (never leaves stale Armed behind).
    assert!(slot.arm_handoff(100, 200, 1, |at, k| {
        emitted[emit_idx] = Some((at, k));
        emit_idx += 1;
        true
    }));
    assert!(slot.is_idle());
    assert_eq!(slot.sleep_hold(), SleepHold::Idle);

    // 2. Subsequent handoff at a later or equal deadline is NOT suppressed by stale Armed!
    assert!(slot.arm_earlier_handoff(110, 250, 2, |at, k| {
        emitted[emit_idx] = Some((at, k));
        emit_idx += 1;
        true
    }));
    assert!(slot.is_idle());
    assert_eq!(emitted[0], Some((200, 1)));
    assert_eq!(emitted[1], Some((250, 2)));

    // 3. Backpressure rejection retains Retry (HoldWarmSram) and coalesces earliest deadline.
    assert!(!slot.arm_handoff(120, 400, 3, |_, _| false));
    assert!(slot.is_retry_pending());
    assert_eq!(slot.sleep_hold(), SleepHold::HoldWarmSram);
    assert!(!slot.arm_earlier_handoff(125, 300, 4, |_, _| false));
    assert_eq!(slot.retry_at_ms(), Some(300));
    assert_eq!(slot.key(), Some(4));

    // 4. poll_handoff delivers the earliest coalesced deadline and returns to Idle.
    let hold = slot.poll_handoff(130, |at, k| {
        emitted[emit_idx] = Some((at, k));
        emit_idx += 1;
        true
    });
    assert_eq!(hold, SleepHold::Idle);
    assert!(slot.is_idle());
    assert_eq!(emitted[2], Some((300, 4)));
}

#[test]
fn volatile_state_unsized_sink_reaping_stale_no_evict_and_window_renew() {
    use crate::handoff::{SleepHold, VolatileState};
    use crate::lease::WindowLease;
    use crate::table::BoundedSet;
    use crate::timer::DeadlineSlot;

    // 1. VolatileState<dyn Sink> works with ?Sized trait object sinks.
    trait DynTimerSink {
        fn push(&mut self, at_ms: u64) -> bool;
    }
    struct VecSink {
        accept: bool,
        last: Option<u64>,
    }
    impl DynTimerSink for VecSink {
        fn push(&mut self, at_ms: u64) -> bool {
            if self.accept {
                self.last = Some(at_ms);
                true
            } else {
                false
            }
        }
    }
    struct Owner {
        slot: DeadlineSlot,
    }
    impl<S: DynTimerSink + ?Sized> VolatileState<S> for Owner {
        fn poll_volatile(&mut self, now_ms: u64, sink: &mut S) -> SleepHold {
            self.slot.poll_retry(now_ms, |at, ()| sink.push(at))
        }
    }
    let mut owner = Owner {
        slot: DeadlineSlot::new(),
    };
    let mut sink = VecSink {
        accept: false,
        last: None,
    };
    assert!(!owner.slot.arm_hold(10, 50, (), |at, ()| sink.push(at)));
    sink.accept = true;
    let dyn_sink: &mut dyn DynTimerSink = &mut sink;
    assert_eq!(owner.poll_volatile(20, dyn_sink), SleepHold::HoldWarmSram);
    assert_eq!(sink.last, Some(50));

    // 2. arm_earlier_hold_reaping_stale replaces overdue Armed(cur_at <= now_ms).
    let mut wake: DeadlineSlot<u8> = DeadlineSlot::new();
    let mut sent = None;
    assert!(wake.arm_hold(10, 100, 1, |at, k| {
        sent = Some((at, k));
        true
    }));
    sent = None;
    // At now_ms = 100 (>= cur_at 100), overdue Armed is reaped and replaced by 200.
    assert!(wake.arm_earlier_hold_reaping_stale(100, 200, 2, |at, k| {
        sent = Some((at, k));
        true
    }));
    assert_eq!(sent, Some((200, 2)));
    assert_eq!(wake.armed_at_ms(), Some(200));

    // 3. BoundedSet::try_insert_no_evict never evicts when full.
    let mut set: BoundedSet<u16, 2> = BoundedSet::new();
    assert_eq!(set.try_insert_no_evict(10), Ok(true));
    assert_eq!(set.try_insert_no_evict(10), Ok(false));
    assert_eq!(set.try_insert_no_evict(20), Ok(true));
    assert_eq!(set.try_insert_no_evict(30), Err(30));
    assert!(set.contains(&10) && set.contains(&20) && !set.contains(&30));

    // 4. WindowLease::renew_until clamps to hard_ceiling_ms and preserves window on reject.
    let mut win: WindowLease<u8, u16> = WindowLease::idle();
    win.open_until(
        100,
        1,
        |_, _| true,
        |g| {
            let _ = g.consume();
            Ok::<u16, (crate::timer::ArmedTimerGuard<u8>, ())>(7)
        },
    )
    .unwrap();
    // Rejected renew leaves original (100, key 1) intact.
    assert!(!win.renew_until(50, 250, 200, 2, |_, _| false));
    assert_eq!(win.until_ms(), Some(100));
    // Accepted renew clamps 250 -> hard_ceiling 200.
    let mut renewed = None;
    assert!(win.renew_until(50, 250, 200, 2, |at, k| {
        renewed = Some((at, k));
        true
    }));
    assert_eq!(renewed, Some((200, 2)));
    assert_eq!(win.until_ms(), Some(200));
    // Old key 1 is fenced; new key 2 at 200 closes cleanly.
    assert!(!win.close_if_due(200, 1, |_| Ok(())));
    assert!(win.close_if_due(200, 2, |_| Ok(())));
    assert!(win.is_idle());

    // 5. Astra counterexample #1: overdue window (now_ms >= cur_until) & expired ceiling MUST NOT renew.
    let mut win2: WindowLease<u8, u16> = WindowLease::idle();
    win2.open_until(
        100,
        1,
        |_, _| true,
        |g| {
            let _ = g.consume();
            Ok::<u16, (crate::timer::ArmedTimerGuard<u8>, ())>(9)
        },
    )
    .unwrap();
    // Exact expiry (now_ms == 100) and overdue (now_ms == 201 > hard_ceiling 200) rejected without touching send!
    assert!(!win2.renew_until(100, 250, 200, 2, |_, _| panic!("must not emit")));
    assert!(!win2.renew_until(201, 250, 200, 2, |_, _| panic!("must not emit")));
    assert!(!win2.renew_until(50, 250, 100, 2, |_, _| panic!("must not emit")));
    assert!(
        !win2.renew_until(u64::MAX, u64::MAX, u64::MAX, 2, |_, _| panic!(
            "must not emit"
        ))
    );
    assert_eq!(win2.until_ms(), Some(100));
    assert!(win2.close_if_due(201, 1, |_| Ok(())));
    assert!(win2.is_idle());

    // 6. Astra counterexample #2: mixed poll_handoff/poll_retry preserves original obligation provenance!
    let mut hold_slot: DeadlineSlot<u8> = DeadlineSlot::new();
    assert!(!hold_slot.arm_hold(10, 100, 1, |_, _| false));
    assert_eq!(
        hold_slot.poll_handoff(20, |_, _| true),
        SleepHold::HoldWarmSram
    );
    assert!(hold_slot.is_armed());
    assert!(hold_slot.take_due(100, 1));

    let mut handoff_slot: DeadlineSlot<u8> = DeadlineSlot::new();
    assert!(!handoff_slot.arm_handoff(10, 100, 2, |_, _| false));
    assert_eq!(handoff_slot.poll_retry(20, |_, _| true), SleepHold::Idle);
    assert!(handoff_slot.is_idle());
}

#[test]
fn hyp11_math_clock_tier_multi_miss_advance_and_ergonomics_hoists() {
    use crate::clocks::{
        plan_sleep_clocks, BoardClocks, ClockQualityTier, SleepClockState, XtalProbeOutcome,
    };
    use crate::lease::{WindowLease, WindowOpenError};
    use crate::math::{
        div_ceil_bounded_u16, div_ceil_bounded_u16_by_u32, div_ceil_u64, div_floor_u64,
        div_rem_u64, div_rem_u64_restoring, mul_div_ceil_u64_by_u32, mul_div_floor_u64_by_u32,
        mul_ppm_ceil_u64,
    };
    use crate::retention::RtcAllocator;
    use crate::rtc_margin::{
        max_coasting_horizon_ms, pairwise_guard_ms, PhasePullOutcome, PhaseSource,
        RetainedSlotSchedule, ScheduleExpired, RTC_SLOT_SCHEDULE_RETENTION_WORDS,
    };
    use crate::table::{BoundedTable, TableEntry};
    use crate::wake_hooks::{HookSpec, WakePhase, WakeScheduler};

    // 1. miser::math full 64-bit restoring division & ppm scaling boundaries
    assert_eq!(div_rem_u64(0, 0), None);
    assert_eq!(div_rem_u64_restoring(0, 0), None);
    assert_eq!(div_floor_u64(10, 0), None);
    assert_eq!(div_ceil_u64(10, 0), None);
    assert_eq!(div_rem_u64(u64::MAX, 1), Some((u64::MAX, 0)));
    assert_eq!(div_rem_u64(u64::MAX, 2), Some((u64::MAX / 2, 1)));
    assert_eq!(div_ceil_u64(u64::MAX, 2), Some(1u64 << 63));
    assert_eq!(
        div_rem_u64_restoring(10_000_000_007, 1_000_000),
        Some((10_000, 7))
    );
    assert_eq!(div_ceil_bounded_u16(u64::MAX, 1u64 << 50, 10), None);
    assert_eq!(div_ceil_bounded_u16(u64::MAX, 1u64 << 62, 4), Some(4));
    assert_eq!(
        div_ceil_bounded_u16_by_u32(60_000_000, 1_000, 60_000),
        Some(60_000)
    );
    assert_eq!(div_ceil_bounded_u16_by_u32(60_000_001, 1_000, 60_000), None);
    assert_eq!(mul_div_floor_u64_by_u32(u64::MAX, 2, 1), Some(u64::MAX));
    assert_eq!(mul_div_ceil_u64_by_u32(u64::MAX, 2, 1), Some(u64::MAX));
    assert_eq!(mul_ppm_ceil_u64(1_000_001, 5_000), 5_001);

    // 2. ClockQualityTier integration with SleepClockPlan & SleepClockState
    let xtal_plan = plan_sleep_clocks(
        BoardClocks::from_has_ext_xtal32k(true, 20),
        XtalProbeOutcome::Oscillating,
    );
    assert_eq!(
        xtal_plan.clock_quality_tier(false),
        ClockQualityTier::Xtal32k
    );
    let rc_plan = plan_sleep_clocks(
        BoardClocks::from_has_ext_xtal32k(false, 20),
        XtalProbeOutcome::Skipped,
    );
    assert_eq!(
        rc_plan.clock_quality_tier(false),
        ClockQualityTier::UncalibratedRc
    );
    assert_eq!(
        rc_plan.clock_quality_tier(true),
        ClockQualityTier::CalibratedRc
    );
    let mut clk_state = SleepClockState::from_plan(rc_plan);
    assert_eq!(
        clk_state.clock_quality_tier(),
        ClockQualityTier::UncalibratedRc
    );
    assert!(clk_state.record_rc_cal(1 << 19));
    assert_eq!(
        clk_state.clock_quality_tier(),
        ClockQualityTier::CalibratedRc
    );

    // 3. RetainedSlotSchedule multi-miss advance, RtcStorable roundtrip & peer phase pull
    let p1000 = core::num::NonZeroU32::new(1_000).unwrap();
    let peer_a = core::num::NonZeroU32::new(1).unwrap();
    let peer_b = core::num::NonZeroU32::new(2).unwrap();
    let mut sched = RetainedSlotSchedule::new(
        2,
        1_000,
        p1000,
        1_000,
        5_000,
        5_000,
        5,
        ClockQualityTier::CalibratedRc,
        PhaseSource::AuthoritativeAnchor,
    );
    let h = sched.max_coasting_horizon_ms(50);
    assert_eq!(h, max_coasting_horizon_ms(5_000, 5_000, 5, 50));
    assert_eq!(h, 4_500);
    assert!(pairwise_guard_ms(h, 5_000, 5_000, 5) <= 50);
    assert!(pairwise_guard_ms(h + 1, 5_000, 5_000, 5) > 50);

    let win = sched.advance_missed_slots(4_000, 50).unwrap();
    assert_eq!(win.slots_advanced, 4);
    assert_eq!(win.expected_center_ms, 5_000);
    assert_eq!(
        sched.next_slot_ms(win.slots_advanced),
        Some(win.expected_center_ms)
    );
    assert_eq!(win.guard_ms, 45);
    assert_eq!(win.open_rx_at_ms, 4_955);
    assert_eq!(win.close_rx_at_ms, 5_045);

    assert_eq!(
        sched.advance_missed_slots(6_000, 50),
        Err(ScheduleExpired::GuardBudgetExceeded)
    );

    let mut bank = [0u32; RTC_SLOT_SCHEDULE_RETENTION_WORDS];
    let mut alloc = RtcAllocator::for_bank(&bank);
    let slot = alloc.carve::<RetainedSlotSchedule>().unwrap();
    slot.stash(&mut bank, &sched).unwrap();
    assert_eq!(slot.restore(&bank).unwrap(), sched);

    assert_eq!(
        sched.resync_from_peer_sample(peer_a, 4_000, 0, 0, ClockQualityTier::UncalibratedRc, 15),
        PhasePullOutcome::IgnoredLowerTier
    );
    assert_eq!(
        sched.resync_from_peer_sample(peer_a, 4_024, 0, 0, ClockQualityTier::CalibratedRc, 15),
        PhasePullOutcome::Applied {
            applied_step_ms: 12,
            residual_error_ms: 0,
            source: PhaseSource::PeerCoasting,
        }
    );
    assert_eq!(sched.phase_ms(), 1_012);
    assert_eq!(sched.last_sync_ms(), 1_000); // peer trim never resets coasting horizon
    assert_eq!(sched.phase_source(), PhaseSource::PeerCoasting);
    assert_eq!(sched.residual_phase_err_ms(), 0);

    // Clamped peer pull retains uncompensated residual_error_ms in guard computation and RTC retention.
    let mut clamped = sched;
    assert_eq!(
        clamped.resync_from_peer_sample(peer_a, 4_062, 0, 0, ClockQualityTier::Xtal32k, 15),
        PhasePullOutcome::Applied {
            applied_step_ms: 15,
            residual_error_ms: 35,
            source: PhaseSource::PeerCoasting,
        }
    );
    assert_eq!(clamped.phase_ms(), 1_027);
    assert_eq!(clamped.residual_phase_err_ms(), 35);
    // Guard at elapsed=0 is jitter_floor (5) + residual (35) = 40; max coasting horizon shrinks accordingly.
    assert_eq!(clamped.guard_ms_at(0), 40);
    assert_eq!(clamped.max_coasting_horizon_ms(50), 1_000);
    // Advancing to now=1_500 -> center=2_027, elapsed=1_027, drift=ceil(1_027 * 10_000 / 1e6)=11 -> guard=51 > 50 -> fail closed!
    assert_eq!(
        clamped.advance_missed_slots(1_500, 50),
        Err(ScheduleExpired::GuardBudgetExceeded)
    );
    // With max_guard_ms=60, advance succeeds and retains the full residual in guard_ms.
    let clamped_win = clamped.advance_missed_slots(1_500, 60).unwrap();
    assert_eq!(clamped_win.guard_ms, 51);
    assert_eq!(
        clamped.next_slot_ms(clamped_win.slots_advanced),
        Some(clamped_win.expected_center_ms)
    );
    assert!(clamped_win.guard_ms >= u64::from(clamped.jitter_floor_ms()) + 35);
    // RtcStorable roundtrip preserves residual_phase_err_ms across deep sleep.
    slot.stash(&mut bank, &clamped).unwrap();
    assert_eq!(slot.restore(&bank).unwrap(), clamped);

    // Frequency-trim learning from authenticated anchor syncs on a +5,000 ppm XTAL-less CalibratedRc board:
    // true time advances 100_000 ms, local clock advances 100_500 ms -> learns +5_000 ppm and coasts at 0 ppm (< 200 ppm).
    let mut anchor_trim = RetainedSlotSchedule::new(
        2,
        10_000,
        p1000,
        10_000,
        5_000,
        50,
        5,
        ClockQualityTier::CalibratedRc,
        PhaseSource::AuthoritativeAnchor,
    );
    assert_eq!(
        anchor_trim.observe_anchor_sync(10_000, 10_000, 10_000),
        Ok(0)
    );
    assert_eq!(
        anchor_trim.observe_anchor_sync(110_500, 110_000, 110_500),
        Ok(5_000)
    );
    assert_eq!(anchor_trim.ppm_trim(), 5_000);
    assert_eq!(anchor_trim.residual_phase_err_ms(), 0);
    // Predict 100 slots (100_000 ms true time) -> 110_500 + 100_500 = 211_000 ms.
    assert_eq!(anchor_trim.next_slot_ms(100), Some(211_000));
    // Verify advance_missed_slots uses the trimmed slot center when coasting.
    let coast_win = anchor_trim.advance_missed_slots(120_000, 100).unwrap();
    // 10 true slots (10_000 ms) -> local center = 110_500 + 10_050 = 120_550 ms.
    assert_eq!(coast_win.slots_advanced, 10);
    assert_eq!(coast_win.expected_center_ms, 120_550);
    assert_eq!(
        anchor_trim.next_slot_ms(coast_win.slots_advanced),
        Some(coast_win.expected_center_ms)
    );
    // Stale/duplicate anchor sync rejected without mutating state.
    let before_stale_anchor = anchor_trim;
    assert_eq!(
        anchor_trim.observe_anchor_sync(110_500, 110_000, 110_500),
        Err(ScheduleExpired::ClockContinuityLost)
    );
    assert_eq!(anchor_trim, before_stale_anchor);

    // Spoofed/noisy anchor jump clamps strictly to ±clock_tier.max_ppm() (±5_000 ppm).
    let mut spoof_anchor = RetainedSlotSchedule::new(
        2,
        10_000,
        p1000,
        10_000,
        5_000,
        50,
        5,
        ClockQualityTier::CalibratedRc,
        PhaseSource::AuthoritativeAnchor,
    );
    assert_eq!(
        spoof_anchor.observe_anchor_sync(10_000, 10_000, 10_000),
        Ok(0)
    );
    assert_eq!(
        spoof_anchor.observe_anchor_sync(50_000, 20_000, 50_000),
        Ok(5_000)
    );
    assert_eq!(spoof_anchor.ppm_trim(), 5_000);
    // RtcStorable roundtrip preserves learned ppm_trim and frequency reference across deep sleep.
    slot.stash(&mut bank, &anchor_trim).unwrap();
    assert_eq!(slot.restore(&bank).unwrap(), anchor_trim);
    // Reconfiguration (`set_clock_tier`, `reconfigure_period`, `set_epoch_id`) always preserves RtcStorable roundtrip.
    {
        let mut reconf = anchor_trim;
        reconf.set_clock_tier(ClockQualityTier::Xtal32k, 50);
        assert_eq!(reconf.ppm_trim(), 50); // clamped from 5_000 to Xtal32k::max_ppm()
        slot.stash(&mut bank, &reconf).unwrap();
        assert_eq!(slot.restore(&bank).unwrap(), reconf);

        reconf.set_clock_tier(ClockQualityTier::Unknown, 70_000);
        assert_eq!(reconf.ppm_trim(), 0);
        slot.stash(&mut bank, &reconf).unwrap();
        assert_eq!(slot.restore(&bank).unwrap(), reconf);
    }
    // Canonical RtcStorable v3 decode rejects non-zero unused words, out-of-range ppm_trim, and v2 headers.
    {
        use crate::retention::{RetentionError, RtcStorable};
        use crate::rtc_margin::RTC_SLOT_SCHEDULE_PAYLOAD_WORDS;
        assert_eq!(RetainedSlotSchedule::VERSION, 3);
        assert_eq!(RTC_SLOT_SCHEDULE_PAYLOAD_WORDS, 18);
        let mut words = [0u32; RTC_SLOT_SCHEDULE_PAYLOAD_WORDS];
        for (i, w) in words.iter_mut().enumerate() {
            *w = sched.payload_word(i);
        }
        // 1. ppm_trim_present == 0 but ppm_trim word != 0 -> InvalidPayload.
        let mut bad_trim = words;
        bad_trim[11] = 10;
        assert_eq!(
            RetainedSlotSchedule::decode_from_words(|i| bad_trim[i]),
            Err(RetentionError::InvalidPayload)
        );
        // 2. FreqRefState::None (tag 0) with non-zero ref_local_ms -> InvalidPayload.
        let mut bad_ref = words;
        bad_ref[12] = 42;
        assert_eq!(
            RetainedSlotSchedule::decode_from_words(|i| bad_ref[i]),
            Err(RetentionError::InvalidPayload)
        );
        // 3. Out-of-range ppm_trim (> CalibratedRc::max_ppm() = 5_000) -> InvalidPayload.
        let mut bad_range = words;
        bad_range[9] |= 1 << 18;
        bad_range[11] = 5_001;
        assert_eq!(
            RetainedSlotSchedule::decode_from_words(|i| bad_range[i]),
            Err(RetentionError::InvalidPayload)
        );
        // 4. HigherPeer (tag 2) with peer_id == 0 -> InvalidPayload.
        let mut bad_peer_id = words;
        bad_peer_id[9] = (bad_peer_id[9] & !(0x03 << 16)) | (2 << 16);
        bad_peer_id[14] = 0;
        assert_eq!(
            RetainedSlotSchedule::decode_from_words(|i| bad_peer_id[i]),
            Err(RetentionError::InvalidPayload)
        );
        // 5. last_obs_present == 0 with non-zero last_obs word 16 -> InvalidPayload.
        let mut bad_obs = words;
        bad_obs[9] &= !(1 << 19);
        bad_obs[16] = 123;
        assert_eq!(
            RetainedSlotSchedule::decode_from_words(|i| bad_obs[i]),
            Err(RetentionError::InvalidPayload)
        );
        // 6. Legacy v2 slot header rejected with TagOrVersionMismatch (header word 0 bits 8..16 = version).
        slot.stash(&mut bank, &anchor_trim).unwrap();
        let mut v2_bank = bank;
        v2_bank[0] = (v2_bank[0] & !(0xFF << 8)) | (2u32 << 8);
        assert_eq!(
            slot.restore(&v2_bank),
            Err(RetentionError::TagOrVersionMismatch)
        );
    }

    // Finding 1 regression: NO double-counting of learned frequency skew.
    // (phase=10_000, period=1_000, chirps at 10_000 & 11_005) MUST predict 12_010 (not 12_015).
    {
        let mut no_double = RetainedSlotSchedule::new(
            2,
            10_000,
            p1000,
            10_000,
            5_000,
            50,
            5,
            ClockQualityTier::CalibratedRc,
            PhaseSource::AuthoritativeAnchor,
        );
        assert_eq!(
            no_double.resync_from_peer_sample(peer_a, 10_000, 0, 0, ClockQualityTier::Xtal32k, 15),
            PhasePullOutcome::Applied {
                applied_step_ms: 0,
                residual_error_ms: 0,
                source: PhaseSource::PeerCoasting,
            }
        );
        assert_eq!(
            no_double.resync_from_peer_sample(peer_a, 11_005, 0, 0, ClockQualityTier::Xtal32k, 15),
            PhasePullOutcome::Applied {
                applied_step_ms: 5,
                residual_error_ms: 0,
                source: PhaseSource::PeerCoasting,
            }
        );
        assert_eq!(no_double.ppm_trim(), 5_000);
        assert_eq!(no_double.phase_ms(), 11_005);
        assert_eq!(no_double.next_slot_ms(1), Some(12_010));
        let next_win = no_double.advance_missed_slots(11_100, 100).unwrap();
        assert_eq!(next_win.expected_center_ms, 12_010);
        assert_eq!(
            no_double.next_slot_ms(next_win.slots_advanced),
            Some(next_win.expected_center_ms)
        );
        // 3rd chirp arriving on the trimmed lattice at 12_010 has 0 innovation error.
        assert_eq!(
            no_double.resync_from_peer_sample(peer_a, 12_010, 0, 0, ClockQualityTier::Xtal32k, 15),
            PhasePullOutcome::Applied {
                applied_step_ms: 0,
                residual_error_ms: 0,
                source: PhaseSource::PeerCoasting,
            }
        );
    }

    // Finding 2 regression: Missed-period aliasing rejection (101 periods at +5_000 ppm) & peer_id isolation.
    {
        let mut alias_guard = RetainedSlotSchedule::new(
            2,
            10_000,
            p1000,
            10_000,
            5_000,
            50,
            5,
            ClockQualityTier::CalibratedRc,
            PhaseSource::AuthoritativeAnchor,
        );
        let _ = alias_guard.resync_from_peer_sample(
            peer_a,
            10_000,
            0,
            0,
            ClockQualityTier::Xtal32k,
            15,
        );
        // 101 periods at +5_000 ppm -> dt_local = 101_505 ms; worst-case drift > period / 4 -> MUST NOT alias to -4_852 ppm!
        let _ = alias_guard.resync_from_peer_sample(
            peer_a,
            111_505,
            0,
            0,
            ClockQualityTier::Xtal32k,
            15,
        );
        assert_eq!(alias_guard.ppm_trim(), 0);

        // Unrelated peer_b must NOT differentiate against peer_a's frequency reference.
        let mut peer_iso = RetainedSlotSchedule::new(
            2,
            10_000,
            p1000,
            10_000,
            5_000,
            50,
            5,
            ClockQualityTier::CalibratedRc,
            PhaseSource::AuthoritativeAnchor,
        );
        let _ =
            peer_iso.resync_from_peer_sample(peer_a, 10_000, 0, 0, ClockQualityTier::Xtal32k, 15);
        let _ =
            peer_iso.resync_from_peer_sample(peer_b, 11_005, 0, 0, ClockQualityTier::Xtal32k, 15);
        assert_eq!(peer_iso.ppm_trim(), 0);
    }

    // Finding 3 & 6 regressions: invalid/stale peer timestamps & positive phase overflow do not mutate state.
    {
        let mut guard = RetainedSlotSchedule::new(
            2,
            10_000,
            p1000,
            10_000,
            5_000,
            50,
            5,
            ClockQualityTier::CalibratedRc,
            PhaseSource::AuthoritativeAnchor,
        );
        let before = guard;
        assert_eq!(
            guard.resync_from_peer_sample(peer_a, 50, 100, 0, ClockQualityTier::Xtal32k, 15),
            PhasePullOutcome::InvalidTimestamp
        );
        assert_eq!(guard, before);
        assert_eq!(
            guard.resync_from_peer_sample(peer_a, 9_999, 0, 0, ClockQualityTier::Xtal32k, 15),
            PhasePullOutcome::StaleTimestamp
        );
        assert_eq!(guard, before);

        // Duplicate timestamp against populated HigherPeer ref rejected without mutating state.
        let _ = guard.resync_from_peer_sample(peer_a, 10_000, 0, 0, ClockQualityTier::Xtal32k, 15);
        let after_first = guard;
        assert_eq!(
            guard.resync_from_peer_sample(peer_a, 10_000, 0, 0, ClockQualityTier::Xtal32k, 15),
            PhasePullOutcome::StaleTimestamp
        );
        assert_eq!(guard, after_first);

        // Stale anchor sync older than active HigherPeer ref rejected without mutating state.
        assert_eq!(
            guard.observe_anchor_sync(10_000, 10_000, 10_000),
            Err(ScheduleExpired::ClockContinuityLost)
        );
        assert_eq!(guard, after_first);

        // Duplicate/out-of-order equal-tier peer observation rejected via last_obs_local_ms watermark.
        let mut eq_guard = RetainedSlotSchedule::new(
            2,
            10_000,
            p1000,
            10_000,
            5_000,
            5_000,
            5,
            ClockQualityTier::CalibratedRc,
            PhaseSource::AuthoritativeAnchor,
        );
        assert!(matches!(
            eq_guard.resync_from_peer_sample(
                peer_a,
                12_020,
                0,
                0,
                ClockQualityTier::CalibratedRc,
                15,
            ),
            PhasePullOutcome::Applied { .. }
        ));
        let after_eq = eq_guard;
        assert_eq!(
            eq_guard.resync_from_peer_sample(
                peer_a,
                12_020,
                0,
                0,
                ClockQualityTier::CalibratedRc,
                15,
            ),
            PhasePullOutcome::StaleTimestamp
        );
        assert_eq!(
            eq_guard.resync_from_peer_sample(
                peer_b,
                11_020,
                0,
                0,
                ClockQualityTier::CalibratedRc,
                15,
            ),
            PhasePullOutcome::StaleTimestamp
        );
        assert_eq!(eq_guard, after_eq);

        // Negative phase underflow with active +5_000 ppm trim lifts by effective trimmed period (1005 ms),
        // yielding centers 1004, 2009 (not nominal 999, 2004).
        let mut underflow_trim = RetainedSlotSchedule::new(
            2,
            0,
            p1000,
            0,
            5_000,
            50,
            5,
            ClockQualityTier::CalibratedRc,
            PhaseSource::AuthoritativeAnchor,
        );
        assert_eq!(underflow_trim.observe_anchor_sync(0, 0, 0), Ok(0));
        assert_eq!(
            underflow_trim.observe_anchor_sync(1_005, 1_000, 0),
            Ok(5_000)
        );
        assert_eq!(underflow_trim.phase_ms(), 0);
        assert_eq!(underflow_trim.ppm_trim(), 5_000);
        // Peer chirp at 2_009 is -1 ms from trimmed slot 2 (2 * 1005 = 2010).
        // Underflow on phase_ms=0 with -1 ms step lifts by effective trimmed period 1005 -> 1004, next 2009!
        assert_eq!(
            underflow_trim.resync_from_peer_sample(
                peer_a,
                2_009,
                0,
                0,
                ClockQualityTier::Xtal32k,
                15,
            ),
            PhasePullOutcome::Applied {
                applied_step_ms: -1,
                residual_error_ms: 0,
                source: PhaseSource::PeerCoasting,
            }
        );
        assert_eq!(underflow_trim.phase_ms(), 1_004);
        assert_eq!(underflow_trim.next_slot_ms(1), Some(2_009));

        // Fractional trim underflow (`phase=0, period=1000, trim=+2500 ppm, step=-1 ms`) has
        // non-zero sub-millisecond remainder (`1000 * 2500 % 1_000_000 == 500_000 != 0`) and
        // MUST fail closed with TimestampOverflow leaving schedule state unchanged.
        let mut frac_underflow = RetainedSlotSchedule::new(
            2,
            0,
            p1000,
            0,
            5_000,
            50,
            5,
            ClockQualityTier::CalibratedRc,
            PhaseSource::AuthoritativeAnchor,
        );
        assert_eq!(frac_underflow.observe_anchor_sync(0, 0, 0), Ok(0));
        assert_eq!(
            frac_underflow.observe_anchor_sync(2_005, 2_000, 0),
            Ok(2_500)
        );
        assert_eq!(frac_underflow.phase_ms(), 0);
        assert_eq!(frac_underflow.ppm_trim(), 2_500);
        let frac_before = frac_underflow;
        // Slot 4 is `apply_ppm_trim_ms(4000, 2500) = 4010`; chirp at 4009 gives step = -1 ms.
        assert_eq!(
            frac_underflow.resync_from_peer_sample(
                peer_a,
                4_009,
                0,
                0,
                ClockQualityTier::Xtal32k,
                15,
            ),
            PhasePullOutcome::TimestampOverflow
        );
        assert_eq!(frac_underflow, frac_before);

        // Positive phase saturation near u64::MAX fails closed with TimestampOverflow without mutation.
        let mut near_max = RetainedSlotSchedule::new(
            2,
            u64::MAX - 2,
            p1000,
            u64::MAX - 1_000,
            5_000,
            50,
            5,
            ClockQualityTier::CalibratedRc,
            PhaseSource::AuthoritativeAnchor,
        );
        let near_max_before = near_max;
        assert_eq!(
            near_max.resync_from_peer_sample(
                peer_a,
                u64::MAX - 1_000 + 3,
                0,
                0,
                ClockQualityTier::Xtal32k,
                15,
            ),
            PhasePullOutcome::TimestampOverflow
        );
        assert_eq!(near_max, near_max_before);
    }

    // Finding 5 regression: high-ppm (sum_ppm >= PPM_SCALE) respects active ppm_trim.
    {
        let mut high_ppm_trim = RetainedSlotSchedule::new(
            2,
            10_000,
            p1000,
            10_000,
            500_000,
            500_000,
            0,
            ClockQualityTier::CalibratedRc,
            PhaseSource::AuthoritativeAnchor,
        );
        assert_eq!(
            high_ppm_trim.observe_anchor_sync(10_000, 10_000, 10_000),
            Ok(0)
        );
        assert_eq!(
            high_ppm_trim.observe_anchor_sync(11_005, 11_000, 10_000),
            Ok(5_000)
        );
        // At now == last_sync_ms == 11_005, phase_ms == 10_000, trim == +5_000 ppm:
        // slot 1 is at 10_000 + 1_005 = 11_005 == last_sync_ms!
        let w = high_ppm_trim.advance_missed_slots(11_005, 10).unwrap();
        assert_eq!(w.slots_advanced, 1);
        assert_eq!(w.expected_center_ms, 11_005);
        assert_eq!(w.guard_ms, 0);
        assert_eq!(
            high_ppm_trim.next_slot_ms(w.slots_advanced),
            Some(w.expected_center_ms)
        );
        // Also with sum_ppm > PPM_SCALE: exact hit on trimmed slot 1 succeeds!
        high_ppm_trim.set_drift_bounds(600_000, 600_000, 0);
        let w_gt = high_ppm_trim.advance_missed_slots(11_005, 0).unwrap();
        assert_eq!(w_gt.slots_advanced, 1);
        assert_eq!(w_gt.expected_center_ms, 11_005);
        assert_eq!(
            high_ppm_trim.next_slot_ms(w_gt.slots_advanced),
            Some(w_gt.expected_center_ms)
        );
    }

    // Finding 7 regression: exact long-baseline signed_ppm_clamped above u32::MAX (positive & negative symmetry).
    {
        use crate::rtc_margin::signed_ppm_clamped;
        assert_eq!(signed_ppm_clamped(4_295, true, 4_295_000_000, 5_000), 1);
        assert_eq!(signed_ppm_clamped(4_295, false, 4_295_000_000, 5_000), -1);
        assert_eq!(signed_ppm_clamped(4_294, true, 4_295_000_000, 5_000), 0);
        assert_eq!(signed_ppm_clamped(4_294, false, 4_295_000_000, 5_000), 0);
        assert_eq!(
            signed_ppm_clamped(1_000_000_000, true, 1_000_000_000_000, 5_000),
            1_000
        );
        assert_eq!(
            signed_ppm_clamped(1_000_000_000, false, 1_000_000_000_000, 5_000),
            -1_000
        );
        assert_eq!(
            signed_ppm_clamped(u64::MAX - 1, true, u64::MAX, 5_000),
            5_000
        );
        assert_eq!(
            signed_ppm_clamped(u64::MAX - 1, false, u64::MAX, 5_000),
            -5_000
        );
    }

    // Frequency-trim learning from consecutive higher-tier peer chirps (Xtal32k -> CalibratedRc):
    // local clock runs -4_800 ppm slow: 20 true slots (20_000 ms) read as 19_904 ms locally (-96 ms).
    // Even with max_step_ms = 15 clamping the phase step, consecutive higher-tier chirps learn -4_800 ppm!
    let mut peer_trim = RetainedSlotSchedule::new(
        2,
        10_000,
        p1000,
        10_000,
        5_000,
        50,
        5,
        ClockQualityTier::CalibratedRc,
        PhaseSource::AuthoritativeAnchor,
    );
    let _ = peer_trim.resync_from_peer_sample(peer_a, 10_000, 0, 0, ClockQualityTier::Xtal32k, 15);
    assert_eq!(peer_trim.ppm_trim(), 0);
    let _ = peer_trim.resync_from_peer_sample(peer_a, 29_904, 0, 0, ClockQualityTier::Xtal32k, 15);
    assert_eq!(peer_trim.ppm_trim(), -4_800);
    assert_eq!(
        peer_trim.next_slot_ms(20),
        Some(peer_trim.phase_ms() + 19_904)
    );

    // Carbon review #1: exact O(1) multi-miss advance on 140_000 ppm UncalibratedRc schedule
    let uncal = RetainedSlotSchedule::new(
        1,
        0,
        core::num::NonZeroU32::new(1).unwrap(),
        0,
        70_000,
        70_000,
        10_000,
        ClockQualityTier::UncalibratedRc,
        PhaseSource::AuthoritativeAnchor,
    );
    let uncal_win = uncal.advance_missed_slots(0, 20_000).unwrap();
    assert_eq!(uncal_win.slots_advanced, 11_628);
    assert_eq!(uncal_win.expected_center_ms, 11_628);
    assert_eq!(
        uncal.next_slot_ms(uncal_win.slots_advanced),
        Some(uncal_win.expected_center_ms)
    );
    assert_eq!(uncal_win.guard_ms, 11_628);
    assert_eq!(uncal_win.open_rx_at_ms, 0);

    // Carbon review #2b & #2c: local Unknown tier ignored; negative step near phase_ms == 0 preserves lattice mod period
    let mut unknown_sched = sched;
    unknown_sched.set_clock_tier(ClockQualityTier::Unknown, 70_000);
    let unknown_before = unknown_sched;
    assert_eq!(
        unknown_sched.resync_from_peer_sample(peer_a, 4_024, 0, 0, ClockQualityTier::Xtal32k, 15),
        PhasePullOutcome::IgnoredLowerTier
    );
    assert_eq!(unknown_sched, unknown_before);

    let mut near_zero = RetainedSlotSchedule::new(
        2,
        5,
        p1000,
        0,
        5_000,
        5_000,
        5,
        ClockQualityTier::CalibratedRc,
        PhaseSource::AuthoritativeAnchor,
    );
    assert_eq!(
        near_zero.resync_from_peer_sample(peer_a, 993, 0, 0, ClockQualityTier::Xtal32k, 15),
        PhasePullOutcome::Applied {
            applied_step_ms: -12,
            residual_error_ms: 0,
            source: PhaseSource::PeerCoasting,
        }
    );
    assert_eq!(near_zero.phase_ms(), 993);
    assert_eq!(near_zero.last_sync_ms(), 0);

    // 4. WakeScheduler::cancel clears only the target hook's queued state
    let mut ws = WakeScheduler::<2>::new(5_000, 100);
    assert!(ws.register(HookSpec {
        id: 1,
        priority: 100,
        phase: WakePhase::PostWake,
        interval_ms: 0,
        budget_us: 500,
        min_radio_headroom_us: 0,
        max_overruns: 0,
    }));
    assert!(ws.register(HookSpec {
        id: 2,
        priority: 90,
        phase: WakePhase::PostWake,
        interval_ms: 0,
        budget_us: 500,
        min_radio_headroom_us: 0,
        max_overruns: 0,
    }));
    assert!(ws.enqueue(1) && ws.enqueue(2));
    assert!(ws.cancel(1));
    assert!(!ws.cancel(1));
    assert!(!ws.cancel(99));
    assert!(!ws.is_due(1, 100));
    assert!(ws.is_due(2, 100));

    // 5. BoundedTable::can_admit preflight matches upsert
    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    struct Item {
        k: u8,
        t: u8,
    }
    impl TableEntry for Item {
        type Key = u8;
        type Tier = u8;
        fn key(&self) -> u8 {
            self.k
        }
        fn tier(&self) -> u8 {
            self.t
        }
        fn eviction_rank(&self) -> u32 {
            0
        }
        fn is_high_tier(&self) -> bool {
            self.t >= 2
        }
        fn refresh_from(&mut self, inc: Self) {
            self.t = self.t.max(inc.t);
        }
    }
    let mut tbl: BoundedTable<Item, 2, 1> = BoundedTable::new();
    assert!(tbl.can_admit(&1, 0, false));
    tbl.upsert(Item { k: 1, t: 0 }).unwrap();
    assert!(tbl.can_admit(&1, 0, false)); // refresh
    assert!(!tbl.can_admit(&2, 0, false)); // non-high quota full, cannot evict equal tier
    assert!(tbl.can_admit(&2, 1, false)); // higher tier can evict k=1
    assert!(tbl.can_admit(&2, 2, true)); // high tier claims reserved slot

    // 6. WindowLease::open_until_with preserves payload on rejection
    let mut w: WindowLease<u8, u16> = WindowLease::idle();
    assert_eq!(
        w.open_until_with(100, 1, 77, |_, _| false),
        Err((WindowOpenError::CloseTimerRejected, 77))
    );
    w.open_until_with(100, 1, 77, |_, _| true).unwrap();
    assert_eq!(
        w.open_until_with(200, 2, 88, |_, _| true),
        Err((WindowOpenError::Busy, 88))
    );
    assert!(w.close_if_due(100, 1, |l| {
        assert_eq!(l, 77);
        Ok(())
    }));
}

#[test]
fn nist_health_monitor_rct_apt_and_verified_crypto_typestate() {
    use crate::crypto::{
        CryptoSelfTest, EntropyError, EntropyHealthError, EntropySource, HealthCheckedEntropy,
        HealthTestConfig, HealthTestConfigError, NistHealthMonitor, RawEntropySource,
        UnverifiedCrypto,
    };

    assert_eq!(
        HealthTestConfig::new(1, 512, 325),
        Err(HealthTestConfigError::InvalidRctCutoff)
    );
    assert_eq!(
        HealthTestConfig::new(21, 1, 1),
        Err(HealthTestConfigError::InvalidAptWindow)
    );
    assert_eq!(
        HealthTestConfig::new(21, 16, 17),
        Err(HealthTestConfigError::InvalidAptCutoff)
    );

    let cfg = HealthTestConfig::new(3, 5, 3).unwrap();

    // 1. RCT catches 3 identical consecutive samples and latches fail-closed.
    let mut mon = NistHealthMonitor::new(cfg);
    assert_eq!(mon.feed_slice(&[1, 2, 2]), Ok(()));
    assert_eq!(
        mon.feed_sample(2),
        Err(EntropyHealthError::RepetitionCountExceeded)
    );
    assert_eq!(
        mon.feed_sample(9),
        Err(EntropyHealthError::RepetitionCountExceeded)
    );
    mon.reset();
    assert!(mon.is_healthy());

    // 2. APT catches 3 non-consecutive matches of the window reference within W=5.
    assert_eq!(mon.feed_slice(&[7, 1, 7, 2]), Ok(()));
    assert_eq!(
        mon.feed_sample(7),
        Err(EntropyHealthError::AdaptiveProportionExceeded)
    );
    assert!(!mon.is_healthy());

    // 3. HealthCheckedEntropy scrubs destination on fault & source error, and supports startup test.
    struct SeqTrng {
        seq: &'static [u8],
        idx: usize,
        fail: bool,
    }
    impl RawEntropySource for SeqTrng {
        type Error = &'static str;
        fn fill_raw_bytes(&mut self, dest: &mut [u8]) -> Result<(), Self::Error> {
            if self.fail {
                dest.fill(0xDE);
                return Err("trng-bus-err");
            }
            for b in dest.iter_mut() {
                *b = self.seq[self.idx % self.seq.len()];
                self.idx += 1;
            }
            Ok(())
        }
    }

    let mut healthy_rng = HealthCheckedEntropy::new(
        SeqTrng {
            seq: &[1, 2, 3, 4, 5, 6, 7, 8],
            idx: 0,
            fail: false,
        },
        HealthTestConfig::NIST_NON_BINARY_DEFAULT,
    );
    // fill_bytes() MUST fail closed and scrub dest before startup test passes.
    let mut pre_buf = [0xAAu8; 4];
    assert_eq!(
        healthy_rng.fill_bytes(&mut pre_buf),
        Err(EntropyError::HealthFault(
            EntropyHealthError::StartupTestNotRun
        ))
    );
    assert_eq!(pre_buf, [0, 0, 0, 0]);
    assert!(!healthy_rng.is_startup_passed());

    assert_eq!(
        healthy_rng.run_startup_test_samples(0),
        Err(EntropyError::HealthFault(
            EntropyHealthError::InsufficientStartupSamples
        ))
    );
    assert_eq!(
        healthy_rng.run_startup_test_samples(511),
        Err(EntropyError::HealthFault(
            EntropyHealthError::InsufficientStartupSamples
        ))
    );
    assert_eq!(
        healthy_rng.run_startup_test_samples(1023),
        Err(EntropyError::HealthFault(
            EntropyHealthError::InsufficientStartupSamples
        ))
    );
    assert!(!healthy_rng.is_startup_passed());
    healthy_rng.run_startup_test().unwrap();
    assert!(healthy_rng.is_startup_passed());
    let mut buf = [0u8; 4];
    healthy_rng.fill_bytes(&mut buf).unwrap();
    assert_eq!(buf, [1, 2, 3, 4]);

    // A failed startup re-run (InsufficientStartupSamples) MUST revoke startup_passed.
    assert_eq!(
        healthy_rng.run_startup_test_samples(1023),
        Err(EntropyError::HealthFault(
            EntropyHealthError::InsufficientStartupSamples
        ))
    );
    assert!(!healthy_rng.is_startup_passed());
    let mut post_short_rerun = [0xCCu8; 4];
    assert_eq!(
        healthy_rng.fill_bytes(&mut post_short_rerun),
        Err(EntropyError::HealthFault(
            EntropyHealthError::StartupTestNotRun
        ))
    );
    assert_eq!(post_short_rerun, [0, 0, 0, 0]);

    // A mid-run hardware Source error during startup re-run MUST also revoke startup_passed.
    struct FailOnSecondStartup {
        draws: usize,
        fail_after: usize,
    }
    impl RawEntropySource for FailOnSecondStartup {
        type Error = &'static str;
        fn fill_raw_bytes(&mut self, dest: &mut [u8]) -> Result<(), Self::Error> {
            self.draws += 1;
            if self.draws > self.fail_after {
                dest.fill(0xFE);
                return Err("trng-rerun-err");
            }
            for (i, b) in dest.iter_mut().enumerate() {
                *b = ((self.draws + i) & 0xFF) as u8;
            }
            Ok(())
        }
    }
    let mut rerun_err_rng = HealthCheckedEntropy::new(
        FailOnSecondStartup {
            draws: 0,
            fail_after: 32, // 32 * 32B = 1024B passes first startup, fails on re-run
        },
        HealthTestConfig::NIST_NON_BINARY_DEFAULT,
    );
    rerun_err_rng.run_startup_test().unwrap();
    assert!(rerun_err_rng.is_startup_passed());
    assert_eq!(
        rerun_err_rng.run_startup_test(),
        Err(EntropyError::Source("trng-rerun-err"))
    );
    assert!(!rerun_err_rng.is_startup_passed());
    let mut post_err_rerun = [0xDDu8; 4];
    assert_eq!(
        rerun_err_rng.fill_bytes(&mut post_err_rerun),
        Err(EntropyError::HealthFault(
            EntropyHealthError::StartupTestNotRun
        ))
    );
    assert_eq!(post_err_rerun, [0, 0, 0, 0]);

    // reset_health() must require a fresh startup test before fill_bytes() succeeds again.
    healthy_rng.run_startup_test().unwrap();
    assert!(healthy_rng.is_startup_passed());
    healthy_rng.reset_health();
    assert!(!healthy_rng.is_startup_passed());
    let mut post_reset = [0xBBu8; 4];
    assert_eq!(
        healthy_rng.fill_bytes(&mut post_reset),
        Err(EntropyError::HealthFault(
            EntropyHealthError::StartupTestNotRun
        ))
    );
    assert_eq!(post_reset, [0, 0, 0, 0]);

    let mut stuck_rng = HealthCheckedEntropy::new(
        SeqTrng {
            seq: &[0xAA],
            idx: 0,
            fail: false,
        },
        cfg,
    );
    assert_eq!(
        stuck_rng.run_startup_test(),
        Err(EntropyError::HealthFault(
            EntropyHealthError::RepetitionCountExceeded
        ))
    );
    assert!(!stuck_rng.is_startup_passed());
    let mut out = [0xFFu8; 4];
    assert_eq!(
        stuck_rng.fill_bytes(&mut out),
        Err(EntropyError::HealthFault(
            EntropyHealthError::StartupTestNotRun
        ))
    );
    assert_eq!(out, [0, 0, 0, 0]);

    let mut err_rng = HealthCheckedEntropy::new(
        SeqTrng {
            seq: &[1, 2],
            idx: 0,
            fail: true,
        },
        cfg,
    );
    assert_eq!(
        err_rng.run_startup_test(),
        Err(EntropyError::Source("trng-bus-err"))
    );
    let mut out2 = [0xFFu8; 4];
    assert_eq!(
        err_rng.fill_bytes(&mut out2),
        Err(EntropyError::HealthFault(
            EntropyHealthError::StartupTestNotRun
        ))
    );
    assert_eq!(out2, [0, 0, 0, 0]);

    // 4. Consuming UnverifiedCrypto -> VerifiedCrypto typestate.
    struct MockCrypto {
        pass: bool,
        trng: HealthCheckedEntropy<SeqTrng>,
    }
    impl CryptoSelfTest for MockCrypto {
        type Error = u8;
        fn run_boot_kats(&mut self) -> Result<(), u8> {
            if self.pass {
                self.trng.run_startup_test().map_err(|_| 2)?;
                Ok(())
            } else {
                Err(1)
            }
        }
    }
    impl EntropySource for MockCrypto {
        type Error = EntropyError<&'static str>;
        fn fill_bytes(&mut self, dest: &mut [u8]) -> Result<(), Self::Error> {
            self.trng.fill_bytes(dest)
        }
    }

    let fail_crypto = UnverifiedCrypto::new(MockCrypto {
        pass: false,
        trng: HealthCheckedEntropy::new(
            SeqTrng {
                seq: &[1, 2, 3, 4],
                idx: 0,
                fail: false,
            },
            cfg,
        ),
    });
    assert_eq!(fail_crypto.verify_kats().err().unwrap().into_inner(), 1);

    let mut ok_crypto = UnverifiedCrypto::new(MockCrypto {
        pass: true,
        trng: HealthCheckedEntropy::new(
            SeqTrng {
                seq: &[10, 20, 30, 40],
                idx: 0,
                fail: false,
            },
            HealthTestConfig::NIST_NON_BINARY_DEFAULT,
        ),
    })
    .verify_kats()
    .unwrap();
    let mut kbuf = [0u8; 4];
    ok_crypto.fill_bytes(&mut kbuf).unwrap();
    assert_eq!(kbuf, [10, 20, 30, 40]);
}

#[test]
fn window_span_fits_until_and_lease_fits_span() {
    use crate::lease::{WindowLease, WindowSpan};

    // 1. Exact boundary and +1 overflow past until_ms
    let exact = WindowSpan {
        start_ms: 100,
        duration_ms: 50,
        guard_ms: 10,
    };
    assert!(exact.fits_until(160));
    assert!(!exact.fits_until(159));

    let over_by_one = WindowSpan {
        start_ms: 100,
        duration_ms: 50,
        guard_ms: 11,
    };
    assert!(!over_by_one.fits_until(160));

    // Zero-length span starting at or after until_ms is already due/closed -> false
    assert!(!WindowSpan {
        start_ms: 1_000,
        duration_ms: 0,
        guard_ms: 0,
    }
    .fits_until(1_000));
    assert!(!WindowSpan {
        start_ms: 1_001,
        duration_ms: 0,
        guard_ms: 0,
    }
    .fits_until(1_000));

    // 2. u64::MAX overflow in either addition fails closed
    assert!(!WindowSpan {
        start_ms: u64::MAX,
        duration_ms: 1,
        guard_ms: 0,
    }
    .fits_until(u64::MAX));
    assert!(!WindowSpan {
        start_ms: u64::MAX - 5,
        duration_ms: 5,
        guard_ms: 1,
    }
    .fits_until(u64::MAX));
    assert!(WindowSpan {
        start_ms: u64::MAX - 5,
        duration_ms: 3,
        guard_ms: 2,
    }
    .fits_until(u64::MAX));

    // 3. WindowLease::fits_span rejects Idle and PendingReap, accepts only Open
    let mut win: WindowLease<u8, u16> = WindowLease::idle();
    assert!(!win.fits_span(exact));

    win.open_until_with(160, 1, 42, |_, _| true).unwrap();
    assert!(win.fits_span(exact));
    assert!(!win.fits_span(over_by_one));

    // Transition to PendingReap (reap fails) -> fits_span must return false
    assert!(!win.close_if_due(160, 1, Err));
    assert!(win.is_pending_reap());
    assert!(!win.fits_span(exact));

    assert_eq!(win.poll_reap(|_| Ok(())), crate::handoff::SleepHold::Idle);
    assert!(win.is_idle());
}
