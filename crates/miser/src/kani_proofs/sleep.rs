use crate::dormant::{DormantPeripheral, PeripheralDormancy, RailGateError, RailPowerGate};
use crate::pins::{PinError, PinReservationSet, PIN_UNUSED};
use crate::sleep_lock::SleepLock;
use crate::sleep_plan::{
    AdaptivePollCadence, IdleSleepTracker, InputPull, PowerLatchMode, PowerRailConfig,
    ResolvedDigitalInput, SleepHoldPin, SleepPinPlan, MAX_DIGITAL_INPUTS, MAX_SLEEP_HOLD_PINS,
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
            match lock.acquire_no_deep_sleep() {
                Ok(g) => Some(g),
                Err(_) => panic!("acquire_no_deep_sleep must succeed"),
            }
        } else {
            None
        };
        let gd2 = if hd2 {
            match lock.acquire_no_deep_sleep() {
                Ok(g) => Some(g),
                Err(_) => panic!("acquire_no_deep_sleep must succeed"),
            }
        } else {
            None
        };
        let gl1 = if hl1 {
            match lock.acquire_no_light_sleep() {
                Ok(g) => Some(g),
                Err(_) => panic!("acquire_no_light_sleep must succeed"),
            }
        } else {
            None
        };
        let gl2 = if hl2 {
            match lock.acquire_no_light_sleep() {
                Ok(g) => Some(g),
                Err(_) => panic!("acquire_no_light_sleep must succeed"),
            }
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

/// Proof #19: Checked `SleepLock` `u16::MAX` acquisition fails closed and never undercounts.
#[kani::proof]
fn proof_sleep_lock_checked_u16_max_no_overflow_or_undercount() {
    use crate::sleep_lock::SleepLockCapacityError;

    let lock = SleepLock::new();
    let at_max: bool = kani::any();
    let use_linear: bool = kani::any();
    let is_light: bool = kani::any();

    let seed = if at_max { u16::MAX } else { u16::MAX - 1 };
    if is_light {
        lock.seed_counts_for_test(seed, 0);
    } else {
        lock.seed_counts_for_test(0, seed);
    }

    match (at_max, is_light, use_linear) {
        (true, true, true) => {
            assert!(matches!(
                lock.acquire_linear_no_light_sleep(),
                Err(SleepLockCapacityError::LightCounterFull)
            ));
            assert!(lock.active_light_guards() == u16::MAX && !lock.can_light_sleep());
        }
        (true, true, false) => {
            assert!(matches!(
                lock.acquire_no_light_sleep(),
                Err(SleepLockCapacityError::LightCounterFull)
            ));
            assert!(lock.active_light_guards() == u16::MAX && !lock.can_light_sleep());
        }
        (true, false, true) => {
            assert!(matches!(
                lock.acquire_linear_no_deep_sleep(),
                Err(SleepLockCapacityError::DeepCounterFull)
            ));
            assert!(lock.active_deep_guards() == u16::MAX && !lock.can_deep_sleep());
        }
        (true, false, false) => {
            assert!(matches!(
                lock.acquire_no_deep_sleep(),
                Err(SleepLockCapacityError::DeepCounterFull)
            ));
            assert!(lock.active_deep_guards() == u16::MAX && !lock.can_deep_sleep());
        }
        (false, true, true) => {
            let Ok(tok) = lock.acquire_linear_no_light_sleep() else {
                panic!("u16::MAX - 1 must accept one more light token");
            };
            assert!(matches!(
                lock.acquire_linear_no_light_sleep(),
                Err(SleepLockCapacityError::LightCounterFull)
            ));
            tok.release();
            assert!(lock.active_light_guards() == u16::MAX - 1 && !lock.can_light_sleep());
        }
        (false, true, false) => {
            let Ok(g) = lock.acquire_no_light_sleep() else {
                panic!("u16::MAX - 1 must accept one more light guard");
            };
            assert!(matches!(
                lock.acquire_no_light_sleep(),
                Err(SleepLockCapacityError::LightCounterFull)
            ));
            g.release();
            assert!(lock.active_light_guards() == u16::MAX - 1 && !lock.can_light_sleep());
        }
        (false, false, true) => {
            let Ok(tok) = lock.acquire_linear_no_deep_sleep() else {
                panic!("u16::MAX - 1 must accept one more deep token");
            };
            assert!(matches!(
                lock.acquire_linear_no_deep_sleep(),
                Err(SleepLockCapacityError::DeepCounterFull)
            ));
            tok.release();
            assert!(lock.active_deep_guards() == u16::MAX - 1 && !lock.can_deep_sleep());
        }
        (false, false, false) => {
            let Ok(g) = lock.acquire_no_deep_sleep() else {
                panic!("u16::MAX - 1 must accept one more deep guard");
            };
            assert!(matches!(
                lock.acquire_no_deep_sleep(),
                Err(SleepLockCapacityError::DeepCounterFull)
            ));
            g.release();
            assert!(lock.active_deep_guards() == u16::MAX - 1 && !lock.can_deep_sleep());
        }
    }

    kani::cover!(at_max && is_light, "light counter full fails closed");
    kani::cover!(at_max && !is_light, "deep counter full fails closed");
    kani::cover!(!at_max && use_linear, "u16::MAX - 1 linear acquire+release");
    kani::cover!(!at_max && !use_linear, "u16::MAX - 1 RAII acquire+release");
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
    let hold_count: u8 = kani::any();
    let wake_count: u8 = kani::any();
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

    kani::cover!(
        usize::from(hold_count) > MAX_SLEEP_HOLD_PINS,
        "hold_count clamped"
    );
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
        match lock.acquire_no_light_sleep() {
            Ok(g) => Some(g),
            Err(_) => panic!("acquire_no_light_sleep must succeed"),
        }
    } else {
        None
    };
    let _gd = if hold_deep {
        match lock.acquire_no_deep_sleep() {
            Ok(g) => Some(g),
            Err(_) => panic!("acquire_no_deep_sleep must succeed"),
        }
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
