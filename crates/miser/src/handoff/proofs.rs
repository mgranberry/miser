use super::fixture::*;
use super::*;

#[kani::proof]
fn proof_handoff_clock_continuity() {
    let (start, end, a, b): (u64, u64, u32, u32) = kani::any();
    let saved = Clock::Sample {
        epoch: a,
        ms: start,
    };
    let wake = Clock::Sample { epoch: b, ms: end };
    let elapsed = Elapsed::between(saved, wake);
    if let Some(value) = elapsed {
        assert!(a == b);
        assert!(u128::from(value.millis()) + u128::from(start) == u128::from(end));
        kani::cover!(start == end);
        kani::cover!(value.millis() == u64::MAX);
    } else {
        assert!(a != b || end < start);
        kani::cover!(a == b && end < start);
        kani::cover!(a != b && end > start);
    }
    assert!(Elapsed::between(saved, Clock::Unknown).is_none());
    assert!(Elapsed::between(Clock::Unknown, wake).is_none());
}

#[kani::proof]
#[kani::unwind(3)]
fn proof_handoff_generation() {
    let expected: u32 = kani::any();
    let actual: u32 = kani::any();
    let mut bank = [0u32; 12];
    bank[8] = actual;
    bank[9] = 0x4d521001;
    bank[10] = 23;
    bank[11] = (0xa55a3c96_u32 ^ 0x4d521001).rotate_left(5) ^ 23;
    let Ok(mut cursor) = records::Cursor::new(12, expected) else {
        panic!()
    };
    match <(Owner<16>,) as records::Visit>::validate(&mut cursor, &bank) {
        Ok(()) => {
            assert!(actual == expected);
            kani::cover!(actual == 0);
        }
        Err(e) => {
            assert!(e == Error::Storage(RetentionError::EmptyOrTorn));
            assert!(actual != expected);
            kani::cover!(actual == u32::MAX && expected == 0);
        }
    }
}

#[kani::proof]
#[kani::unwind(3)]
fn proof_handoff_capacity() {
    let count: u8 = kani::any();
    let result = records::Cursor::new(usize::from(count), 0).and_then(|mut c| {
        <Pair as records::Visit>::layout(&mut c)?;
        Ok(c.words())
    });
    if count < 16 {
        assert!(result == Err(Error::Storage(RetentionError::BankTooSmall)));
        kani::cover!(count == 15);
    } else {
        assert!(result == Ok(16));
        kani::cover!(count == 16);
    }
}

#[kani::proof]
fn proof_handoff_shutdown_default_denied() {
    let mut set = Pair::default();
    let mut bank = [];
    let mut lock = SleepLock::new();
    let Ok(mut ready) = Ready::boot(&mut lock, &mut set, &mut bank, Boot::Reset) else {
        panic!()
    };
    let mut plan = SleepPinPlan::empty();
    plan.power_latch = crate::sleep_plan::PowerLatchMode::HoldPin {
        enable_pin: 3,
        button_pin: None,
    };
    let mut ctx = DeepSleepWakeContext::wakeable(5, true, kani::any(), false);
    ctx.allow_power_latch_shutdown = true;
    let error = ready
        .prepare_shutdown(&plan, ctx, IdleAuditReport::default())
        .err();
    if ctx.timer_armed {
        assert!(error == Some(Error::InvalidPlan));
        kani::cover!(error == Some(Error::InvalidPlan));
    } else {
        assert!(error == Some(Error::LossForbidden));
        kani::cover!(error == Some(Error::LossForbidden));
    }
}

#[kani::proof]
#[kani::unwind(18)]
fn proof_handoff_one_shot_recovery() {
    let mut owners = Pair::default();
    let mut bank = [0u32; 16];
    owners.0.value.0 = 73;
    owners.1.value.0 = 101;
    assert!(bank::stage(&owners, &mut bank, START).is_ok());
    assert!(bank[0] == 0);
    let published: bool = kani::any();
    if published {
        assert!(bank::publish(&mut bank).is_ok());
    }
    let deep: bool = kani::any();
    let cause = if deep {
        Boot::DeepSleep(Clock::Sample { epoch: 7, ms: 204 })
    } else {
        Boot::Reset
    };
    let mut lock = SleepLock::new();
    let Ok(mut ready) = Ready::boot(&mut lock, &mut owners, &mut bank, cause) else {
        panic!()
    };
    let pair = ready.owners();
    if published && deep {
        assert!(pair.0.value.0 == 73 && pair.1.value.0 == 101);
        assert!(pair.0.elapsed == Some(103) && pair.1.elapsed == Some(103));
        kani::cover!(pair.0.elapsed == Some(103));
    } else {
        assert!(pair.0.value.0 == u32::MAX && pair.1.value.0 == u32::MAX);
        assert!(pair.0.elapsed.is_none() && pair.1.elapsed.is_none());
        kani::cover!(published && !deep);
        kani::cover!(!published && deep);
    }
    assert!(bank[0] == 0);
    let mut lock = SleepLock::new();
    let Ok(mut retry) = Ready::boot(&mut lock, &mut owners, &mut bank, Boot::DeepSleep(START))
    else {
        panic!()
    };
    assert!(retry.owners().0.value.0 == u32::MAX && retry.owners().1.elapsed.is_none());
}

#[kani::proof]
fn proof_handoff_idle_audit() {
    let lock = SleepLock::new();
    let plan = SleepPinPlan::empty();
    let ctx = DeepSleepWakeContext::wakeable(5, true, true, false);
    let flags: u16 = kani::any();
    let audit = IdleAuditReport::with_raw_detail(crate::dormant::IdleLeakFlags(flags), kani::any());
    let result = admit(&lock, &plan, ctx, audit);
    if flags == 0 {
        assert!(result.is_ok());
        kani::cover!(result.is_ok());
    } else {
        assert!(result.err() == Some(Error::IdleLeak(audit)));
        kani::cover!(flags == 0x8000);
    }
}

#[kani::proof]
fn proof_handoff_runner_lock_blocks_both_exits() {
    let mut set = Pair::default();
    let mut bank = [];
    let mut lock = SleepLock::new();
    let Ok(mut ready) = Ready::boot(&mut lock, &mut set, &mut bank, Boot::Reset) else {
        panic!()
    };
    let light: bool = kani::any();
    {
        let awake = ready.awake();
        let lock = awake.access.lock();
        let guard = if light {
            lock.acquire_no_light_sleep()
        } else {
            lock.acquire_no_deep_sleep()
        };
        let Ok(guard) = guard else { panic!() };
        // Affine escape ends the borrow but leaves the count live.
        core::mem::forget(guard);
    }
    let mut plan = SleepPinPlan::empty();
    let mut ctx = DeepSleepWakeContext::wakeable(5, true, true, false);
    let audit = IdleAuditReport::default();
    let denied = Error::Denied(DeepSleepDenyReason::SleepLocked);
    assert!(
        ready
            .prepare(&plan, ctx, audit, NonZeroU64::new(1), Clock::Unknown)
            .err()
            == Some(denied)
    );
    plan.power_latch = crate::sleep_plan::PowerLatchMode::HoldPin {
        enable_pin: 3,
        button_pin: None,
    };
    ctx.timer_armed = false;
    ctx.allow_power_latch_shutdown = true;
    assert!(
        ready.prepare_shutdown(&plan, ctx, audit).err()
            == Some(Error::Denied(DeepSleepDenyReason::SleepLocked))
    );
    kani::cover!(light);
    kani::cover!(!light);
}
