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
    plan.sleep_hold_count = usize::MAX;
    plan.wake_inputs[0] = Some(ResolvedDigitalInput::unconditional(
        0,
        4,
        InputPull::Up,
        true,
        true,
    ));
    plan.wake_input_count = MAX_DIGITAL_INPUTS + 5;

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
