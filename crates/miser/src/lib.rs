#![no_std]
#![forbid(unsafe_code)]

//! **`miser`** — Zero-dependency `#![no_std]`, zero-heap, `#![forbid(unsafe_code)]` embedded
//! power-hygiene primitives shared across Rodie (`od-device`) and Meshanthrope (`meshanthrope-core`
//! / `meshanthrope-device` / `mesh-sim`).
//!
//! Hoards every microamp via compile-time RAII guards and single-owner state machines:
//! - [`cadence`] — `RadioCadence` (`Idle`/`Active`/`Grace`) & `RadioEnergyController`
//! - [`dormant`] — `DormantPeripheral`, move-only `ActivePeripheral`, `RailPowerGate`, `IdleLeakFlags`
//! - [`sleep_lock`] — two-level cooperative `SleepLock` / `SleepGuard` (`Light` vs. `Deep`) & `ActiveWindowTracker`
//! - [`sleep_plan`] — hardware-agnostic `SleepPinPlan`, `IdleSleepTracker`, `AdaptivePollCadence`, `AnalogWakeTrigger`, and power/latch/charger config types
//! - [`wake_hooks`] — forced-awake `WakeScheduler` (`Overlap` + `PostWake`, aging `< 255`, headroom margin)
//! - [`retention`] — fence-separated torn-write-safe `RtcRetentionSlot` & `RtcMarginRetention`
//! - [`rtc_margin`] — 2-bit packed `RtcMarginEstimator` & `CalibratedGuardState`
//! - [`clocks`] — `BoardClocks`, `plan_sleep_clocks`, `SleepClockState` (`Xtal32k` vs. `InternalRc`)
//! - [`battery`] — `BatterySamplerPolicy` (active-load + post-TX holdoff, rotating median-of-3, rounded EMA)
//! - [`pins`] — O(1) `PinReservationSet` (`PIN_UNUSED = 0xFF`)
//! - [`lease`] — zero-`unsafe` `ExclusiveOwner`, `LocalExclusiveOwner`, `PortableExclusiveOwner`
//! - [`claim_window`] — move-only `NonZeroU32` `ClaimToken` & `ClaimWindow`
//! - [`storage`] — streaming CRC-16/CCITT-FALSE, checked TLV cursors, 3-sector NOR A/B store & `BootLog`

pub mod battery;
pub mod cadence;
pub mod claim_window;
pub mod clocks;
pub mod dormant;
pub mod lease;
pub mod pins;
pub mod retention;
pub mod rtc_margin;
pub mod sleep_lock;
pub mod sleep_plan;
pub mod storage;
pub mod tlv;
pub mod wake_hooks;

#[cfg(kani)]
mod kani_proofs;

#[cfg(all(test, loom))]
extern crate std;

#[cfg(all(test, not(loom)))]
mod tests {
    use crate::battery::{BatteryChemistry, BatterySamplerPolicy};
    use crate::clocks::{
        plan_sleep_clocks, BoardClocks, SleepClockState, XtalProbeOutcome,
        RTC_CLOCK_RETENTION_WORDS,
    };
    use crate::retention::{
        RetentionError, RtcBlockTag, RtcMarginRetention, RtcRetentionSlot,
        RTC_MARGIN_RETENTION_WORDS,
    };
    use crate::rtc_margin::{Confidence, Coverage, RtcMarginEstimator, RtcPolicy};
    use crate::sleep_lock::SleepLock;
    use crate::storage::{
        ConfigLoadChoice, InMemoryNorFlash, PersistentConfigStore, SLOT_HEADER_LEN,
    };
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
            RtcBlockTag::ClockPlan,
            1,
            &[11, 22],
            &mut ram,
        ));
        for cut in 1..=4 {
            let mut candidate = ram;
            let mut step = 0usize;
            RtcRetentionSlot::<2>::write_committed(
                RtcBlockTag::ClockPlan,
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
                RtcRetentionSlot::<2>::validate(&candidate, RtcBlockTag::ClockPlan, 1),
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
        let g = lock.acquire_no_deep_sleep();
        assert!(lock.can_light_sleep() && !lock.can_deep_sleep());
        drop(g);
        assert!(lock.can_deep_sleep());
    }

    #[test]
    fn sleep_pin_plan_clamps_counts_and_idle_audit_preserves_raw_detail() {
        use crate::dormant::{IdleAuditReport, IdleLeakFlags};
        use crate::sleep_plan::{
            AdaptivePollCadence, IdleSleepTracker, InputPull, PowerLatchMode, PowerRailConfig,
            ResolvedDigitalInput, SleepHoldPin, SleepPinPlan, MAX_DIGITAL_INPUTS,
            MAX_SLEEP_HOLD_PINS,
        };

        let mut plan = SleepPinPlan::empty();
        assert!(!plan.can_enter_deep_sleep());
        // Non-zero wake_input_count with empty/disabled slots or out-of-range MCU pin MUST NOT allow deep sleep.
        plan.wake_input_count = 2;
        assert!(!plan.can_enter_deep_sleep());
        plan.wake_inputs[0] = Some(ResolvedDigitalInput {
            id: 0,
            pin: 50,
            pull: InputPull::Up,
            inverted: true,
            wake_enabled: false,
        });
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
        plan.wake_inputs[0] = Some(ResolvedDigitalInput {
            id: 0,
            pin: 4,
            pull: InputPull::Up,
            inverted: true,
            wake_enabled: true,
        });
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
}

#[cfg(all(test, loom, target_has_atomic = "32"))]
mod loom_tests {
    use crate::lease::AtomicSlotGuard;
    use crate::wake_hooks::{AtomicWakeQueue, HookSpec, WakePhase, WakeScheduler};
    use loom::sync::atomic::{AtomicU32, AtomicUsize, Ordering};
    use loom::sync::Arc;
    use loom::thread;

    #[test]
    fn loom_atomic_slot_guard_concurrent_try_acquire_mutual_exclusion() {
        loom::model(|| {
            let guard = Arc::new(AtomicSlotGuard::new());
            let active_holders = Arc::new(AtomicUsize::new(0));
            let total_acquired = Arc::new(AtomicUsize::new(0));
            let last_gen = Arc::new(AtomicU32::new(0));

            let g1 = Arc::clone(&guard);
            let a1 = Arc::clone(&active_holders);
            let t1 = Arc::clone(&total_acquired);
            let lg1 = Arc::clone(&last_gen);
            let th1 = thread::spawn(move || {
                if let Some(lease) = g1.try_acquire() {
                    let prev = a1.fetch_add(1, Ordering::SeqCst);
                    assert_eq!(prev, 0, "two threads held AtomicSlotLease simultaneously");
                    assert!(g1.is_generation_active(lease.generation()));
                    lg1.store(lease.generation().get(), Ordering::SeqCst);
                    t1.fetch_add(1, Ordering::SeqCst);
                    a1.fetch_sub(1, Ordering::SeqCst);
                    drop(lease);
                }
            });

            if let Some(lease) = guard.try_acquire() {
                let prev = active_holders.fetch_add(1, Ordering::SeqCst);
                assert_eq!(prev, 0, "two threads held AtomicSlotLease simultaneously");
                assert!(guard.is_generation_active(lease.generation()));
                last_gen.store(lease.generation().get(), Ordering::SeqCst);
                total_acquired.fetch_add(1, Ordering::SeqCst);
                active_holders.fetch_sub(1, Ordering::SeqCst);
                drop(lease);
            }

            th1.join().unwrap();
            let count = total_acquired.load(Ordering::SeqCst);
            assert!((1..=2).contains(&count));
            assert!(!guard.is_leased());
            // Subsequent acquire after all drops must succeed with monotonic generation.
            let final_lease = guard.try_acquire().expect("released guard must re-acquire");
            assert_eq!(final_lease.generation().get(), (count as u32) + 1);
        });
    }

    #[test]
    fn loom_atomic_slot_guard_cancellation_drop_fences_stale_generation() {
        loom::model(|| {
            let guard = Arc::new(AtomicSlotGuard::new());
            let first_lease = guard.try_acquire().expect("initial acquire");
            let stale_gen = first_lease.generation();

            let g2 = Arc::clone(&guard);
            let rival = thread::spawn(move || {
                if let Some(lease2) = g2.try_acquire() {
                    assert_ne!(lease2.generation(), stale_gen);
                    assert!(!g2.is_generation_active(stale_gen));
                    assert!(g2.is_generation_active(lease2.generation()));
                    Some(lease2.generation())
                } else {
                    None
                }
            });

            // Cancel / drop first lease concurrently with rival acquire attempt.
            drop(first_lease);
            let rival_gen = rival.join().unwrap();
            assert!(!guard.is_generation_active(stale_gen));
            if let Some(rg) = rival_gen {
                assert!(!guard.is_generation_active(rg));
            }
            assert!(!guard.is_leased());
        });
    }

    #[test]
    fn loom_atomic_wake_queue_concurrent_enqueue_and_drain_loses_zero_bits() {
        loom::model(|| {
            let queue = Arc::new(AtomicWakeQueue::new());
            let q1 = Arc::clone(&queue);
            let q2 = Arc::clone(&queue);

            let isr_a = thread::spawn(move || {
                assert!(q1.enqueue(3));
            });
            let isr_b = thread::spawn(move || {
                assert!(q2.enqueue(19));
            });

            // Runner drains mid-flight AND drains once more after threads settle:
            // union of drained masks MUST equal exact enqueued bits with zero lost or duplicated bits.
            let m1 = queue.take_mask();
            isr_a.join().unwrap();
            isr_b.join().unwrap();
            let m2 = queue.take_mask();

            assert_eq!(m1 & m2, 0, "swap(0) must never yield the same bit twice");
            assert_eq!(m1 | m2, (1u32 << 3) | (1u32 << 19));
            assert!(queue.is_empty());

            let mut sched = WakeScheduler::<2>::new(1_000, 0);
            assert!(sched.register(HookSpec {
                id: 3,
                priority: 100,
                phase: WakePhase::PostWake,
                interval_ms: 0,
                budget_us: 100,
                min_radio_headroom_us: 0,
                max_overruns: 2,
            }));
            assert!(sched.register(HookSpec {
                id: 19,
                priority: 90,
                phase: WakePhase::PostWake,
                interval_ms: 0,
                budget_us: 100,
                min_radio_headroom_us: 0,
                max_overruns: 2,
            }));
            sched.drain_mask(m1 | m2);
            let plan = sched.plan_wake(100, 0, None);
            assert_eq!(plan.post_wake.as_slice(), &[3, 19]);
        });
    }
}
