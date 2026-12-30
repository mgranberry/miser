//! Zero-wildcard Quint ITF conformance replay for `formal/quint/window_lease.qnt`
//! driving production `miser::lease::WindowLease<u8, u32>` + `ArmedTimerGuard<u8>`.

#![forbid(unsafe_code)]

mod common;

use common::itf::{assert_all_actions_covered, ExpectStep, ItfTrace};
use miser::handoff::SleepHold;
use miser::lease::{LeaseSlot, WindowLease, WindowOpenError};
use std::collections::BTreeSet;

const EXPECTED_VARS: &[&str] = &[
    "now",
    "phase",
    "activeKey",
    "untilMs",
    "leaseId",
    "mintedGuards",
    "consumedGuards",
    "disarmedGuards",
    "mintedLeases",
    "reapedLeases",
    "lastAction",
];

const EXPECTED_ACTIONS: &[&str] = &[
    "ActInit",
    "ActTick",
    "ActOpenTimerRejected",
    "ActOpenCallbackRejected",
    "ActOpenSuccess",
    "ActOpenWhileBusy",
    "ActCloseEarly",
    "ActCloseStaleKey",
    "ActCloseDuplicate",
    "ActCloseReapBlocked",
    "ActCloseSuccess",
    "ActPollReapBlocked",
    "ActPollReapSuccess",
    "ActForceCloseBlocked",
    "ActForceCloseSuccess",
];

#[test]
fn window_lease_itf_conformance_replay() {
    let trace = ItfTrace::load_checked_in("window_lease.itf.json");
    trace.assert_vars(EXPECTED_VARS);

    let mut win: WindowLease<u8, u32> = WindowLease::idle();
    let mut minted_guards: u32 = 0;
    let mut consumed_guards: u32 = 0;
    let mut disarmed_guards: u32 = 0;
    let mut minted_leases: u32 = 0;
    let mut reaped_leases: u32 = 0;
    let mut visited = BTreeSet::new();

    for (step, st) in trace.states.iter().enumerate() {
        let action = st.field("lastAction").as_tag();
        visited.insert(action.to_string());
        let expect = ExpectStep::new(&trace.name, step, action);

        let now = st.field("now").as_u64();
        let want_phase = st.field("phase").as_tag();
        let want_key = st.field("activeKey").as_u8();
        let want_until = st.field("untilMs").as_u64();
        let want_lease_id = st.field("leaseId").as_u32();

        match action {
            "ActInit" => assert_eq!(step, 0),
            "ActTick" => {}
            "ActOpenTimerRejected" => {
                let res = win.open_until::<()>(
                    now + 1,
                    1,
                    |_, _| false,
                    |_| {
                        panic!("open callback must not run when timer is rejected");
                    },
                );
                assert_eq!(res, Err(WindowOpenError::CloseTimerRejected));
            }
            "ActOpenCallbackRejected" => {
                let res = win.open_until(
                    now + 1,
                    1,
                    |_, _| {
                        minted_guards += 1;
                        true
                    },
                    |guard| {
                        // Returning Err((guard, err)) disarms `guard` inside `WindowLease::open_until`.
                        disarmed_guards += 1;
                        Err((guard, 99u8))
                    },
                );
                assert_eq!(res, Err(WindowOpenError::OpenFailed(99u8)));
            }
            "ActOpenSuccess" => {
                let res = win.open_until::<()>(
                    want_until,
                    want_key,
                    |at, id| {
                        assert_eq!(at, want_until);
                        assert_eq!(id, want_key);
                        minted_guards += 1;
                        true
                    },
                    |guard| {
                        let (at, id) = guard.consume();
                        assert_eq!((at, id), (want_until, want_key));
                        consumed_guards += 1;
                        minted_leases += 1;
                        Ok(minted_leases)
                    },
                );
                assert_eq!(res, Ok(()));
            }
            "ActOpenWhileBusy" => {
                let res = win.open_until::<()>(
                    now + 1,
                    1,
                    |_, _| panic!("push_timer must not run while busy"),
                    |_| panic!("open must not run while busy"),
                );
                assert_eq!(res, Err(WindowOpenError::Busy));
            }
            "ActCloseEarly" => {
                let k = win.active_key().expect("expected open window");
                let closed = win.close_if_due(now, k, |_| {
                    panic!("early close must not invoke reap");
                });
                assert!(!closed);
            }
            "ActCloseStaleKey" => {
                let k = win.active_key().expect("expected open window");
                let stale = if k == 1 { 2 } else { 1 };
                let closed = win.close_if_due(now, stale, |_| {
                    panic!("stale-key close must not invoke reap");
                });
                assert!(!closed);
            }
            "ActCloseDuplicate" => {
                let closed = win.close_if_due(now, 1, |_| {
                    panic!("duplicate close must not invoke reap");
                });
                assert!(!closed);
            }
            "ActCloseReapBlocked" => {
                let k = win.active_key().expect("expected open window");
                let closed = win.close_if_due(now, k, Err);
                assert!(!closed);
            }
            "ActCloseSuccess" => {
                let k = win.active_key().expect("expected open window");
                let closed = win.close_if_due(now, k, |_lease| {
                    reaped_leases += 1;
                    Ok(())
                });
                assert!(closed);
            }
            "ActPollReapBlocked" => {
                let sh = win.poll_reap(Err);
                assert_eq!(sh, SleepHold::HoldWarmSram);
            }
            "ActPollReapSuccess" => {
                let sh = win.poll_reap(|_lease| {
                    reaped_leases += 1;
                    Ok(())
                });
                assert_eq!(sh, SleepHold::Idle);
            }
            "ActForceCloseBlocked" => {
                let closed = win.force_close(Err);
                assert!(!closed);
            }
            "ActForceCloseSuccess" => {
                let closed = win.force_close(|_lease| {
                    reaped_leases += 1;
                    Ok(())
                });
                assert!(closed);
            }
            other => panic!("unhandled Quint action in window_lease: `{other}`"),
        }

        // Verify all state variables + SleepHold on every step.
        match want_phase {
            "WinIdle" => {
                assert!(win.is_idle(), "step {step} ({action}): expected Idle");
                assert!(!win.is_open());
                assert!(!win.is_pending_reap());
                assert_eq!(win.active_key(), None);
                assert_eq!(win.until_ms(), None);
                assert_eq!(win.lease(), None);
                assert_eq!(win.sleep_hold(), SleepHold::Idle);
            }
            "WinOpen" => {
                assert!(win.is_open(), "step {step} ({action}): expected Open");
                assert!(!win.is_idle());
                assert!(!win.is_pending_reap());
                assert_eq!(win.active_key(), Some(want_key));
                assert_eq!(win.until_ms(), Some(want_until));
                assert_eq!(win.lease().copied(), Some(want_lease_id));
                assert_eq!(win.sleep_hold(), SleepHold::HoldWarmSram);
            }
            "WinPendingReap" => {
                assert!(
                    win.is_pending_reap(),
                    "step {step} ({action}): expected PendingReap"
                );
                assert!(!win.is_idle());
                assert!(!win.is_open());
                assert_eq!(win.active_key(), None);
                assert_eq!(win.until_ms(), None);
                assert_eq!(win.lease().copied(), Some(want_lease_id));
                assert_eq!(win.sleep_hold(), SleepHold::HoldWarmSram);
            }
            other => panic!("step {step} ({action}): unknown WinPhase `{other}`"),
        }

        assert_eq!(
            minted_guards,
            st.field("mintedGuards").as_u32(),
            "step {step}"
        );
        assert_eq!(
            consumed_guards,
            st.field("consumedGuards").as_u32(),
            "step {step}"
        );
        assert_eq!(
            disarmed_guards,
            st.field("disarmedGuards").as_u32(),
            "step {step}"
        );
        assert_eq!(
            minted_leases,
            st.field("mintedLeases").as_u32(),
            "step {step}"
        );
        assert_eq!(
            reaped_leases,
            st.field("reapedLeases").as_u32(),
            "step {step}"
        );

        expect.verified();
    }

    assert_all_actions_covered(&trace.name, &visited, EXPECTED_ACTIONS);
}

/// Supplemental deterministic coverage for `LeaseSlot`, `WindowLease::force_close_infallible`,
/// and exclusive owner helpers in `lease.rs`.
#[test]
fn window_lease_itf_lease_slot_and_owner_helpers() {
    use miser::lease::{
        AtomicSlotGuard, ExclusiveOwner, LocalExclusiveOwner, PortableExclusiveOwner,
    };

    let mut slot: LeaseSlot<u32> = LeaseSlot::default();
    assert!(!slot.is_occupied());
    assert!(slot.as_ref().is_none());
    assert!(slot.as_mut().is_none());
    assert_eq!(slot.install_empty(10), Ok(()));
    assert_eq!(slot.install_empty(20), Err(20));
    *slot.as_mut().unwrap() = 11;
    assert_eq!(slot.as_ref(), Some(&11));
    assert_eq!(slot.replace_after_reap(22), Some(11));
    assert_eq!(slot.take_for_reap(), Some(22));
    assert!(!slot.is_occupied());

    let mut win: WindowLease<u8, u32> = WindowLease::default();
    assert_eq!(win.lease_mut(), None);
    assert_eq!(win.poll_reap(|_| Ok(())), SleepHold::Idle);
    assert!(win.force_close(|_| Ok(())));
    win.force_close_infallible(|_| panic!("idle force_close_infallible must be no-op"));
    win.open_until::<()>(
        50,
        1,
        |_, _| true,
        |g| {
            let _ = g.consume();
            Ok(77)
        },
    )
    .unwrap();
    assert_eq!(
        win.poll_reap(|_| panic!("poll_reap on Open must not reap")),
        SleepHold::HoldWarmSram
    );
    *win.lease_mut().unwrap() = 88;
    let mut reaped = None;
    win.force_close_infallible(|l| reaped = Some(l));
    assert_eq!(reaped, Some(88));
    assert!(win.is_idle());

    // open_until_with ergonomic payload+deadline helper (reject, open, busy, close)
    assert_eq!(
        win.open_until_with(55, 3, 123, |_, _| false),
        Err((WindowOpenError::CloseTimerRejected, 123))
    );
    assert!(win.is_idle());
    win.open_until_with(55, 3, 123, |at, k| at == 55 && k == 3)
        .unwrap();
    assert_eq!(win.lease(), Some(&123));
    assert_eq!(
        win.open_until_with(60, 4, 456, |_, _| true),
        Err((WindowOpenError::Busy, 456))
    );
    assert!(win.close_if_due(55, 3, |l| {
        assert_eq!(l, 123);
        Ok(())
    }));
    assert!(win.is_idle());

    // PendingReap -> lease_mut() & force_close_infallible() & fits_span()
    use miser::lease::WindowSpan;
    let fit_span = WindowSpan {
        start_ms: 40,
        duration_ms: 15,
        guard_ms: 5,
    };
    let over_span = WindowSpan {
        start_ms: 40,
        duration_ms: 15,
        guard_ms: 6,
    };
    let at_deadline = WindowSpan {
        start_ms: 60,
        duration_ms: 0,
        guard_ms: 0,
    };
    let dur_overflow = WindowSpan {
        start_ms: u64::MAX - 1,
        duration_ms: 2,
        guard_ms: 0,
    };
    let guard_overflow = WindowSpan {
        start_ms: u64::MAX - 2,
        duration_ms: 1,
        guard_ms: 2,
    };
    assert!(!win.fits_span(fit_span));
    assert!(!at_deadline.fits_until(60));
    assert!(!dur_overflow.fits_until(u64::MAX));
    assert!(!guard_overflow.fits_until(u64::MAX));

    win.open_until::<()>(
        60,
        2,
        |_, _| true,
        |g| {
            let _ = g.consume();
            Ok(91)
        },
    )
    .unwrap();
    assert!(win.fits_span(fit_span));
    assert!(!win.fits_span(over_span));
    assert!(!win.fits_span(at_deadline));
    assert!(!win.force_close(Err));
    assert!(!win.fits_span(fit_span));
    *win.lease_mut().unwrap() = 92;
    let mut reaped2 = None;
    win.force_close_infallible(|l| reaped2 = Some(l));
    assert_eq!(reaped2, Some(92));
    assert!(win.is_idle());

    let owner = ExclusiveOwner::new(1u32);
    assert!(!owner.is_leased());
    {
        let mut l = owner.try_lease().unwrap();
        assert_eq!(*l, 1);
        assert!(owner.is_leased());
        assert!(owner.try_lease().is_none());
        *l = 2;
        assert_eq!(*l, 2);
    }
    assert!(!owner.is_leased());

    let local = LocalExclusiveOwner::new(3u32);
    assert!(!local.is_leased());
    {
        let mut l = local.try_lease().unwrap();
        assert_eq!(*l, 3);
        assert!(local.is_leased());
        assert!(local.try_lease().is_none());
        *l = 4;
    }
    assert!(!local.is_leased());

    let mut portable = PortableExclusiveOwner::new(5u32);
    assert!(!portable.is_leased());
    {
        let mut l = portable.try_lease().unwrap();
        assert_eq!(*l, 5);
        *l = 6;
    }
    assert_eq!(*portable.try_lease().unwrap(), 6);

    let guard = AtomicSlotGuard::default();
    assert!(!guard.is_leased());
    let l = guard.try_acquire().unwrap();
    let gen = l.generation();
    assert!(guard.is_leased());
    assert!(guard.is_generation_active(gen));
    assert!(guard.try_acquire().is_none());
    drop(l);
    assert!(!guard.is_leased());
    assert!(!guard.is_generation_active(gen));
}
