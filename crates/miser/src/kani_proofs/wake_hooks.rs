use crate::claim_window::ClaimWindow;
use crate::lease::{
    AtomicSlotGuard, ExclusiveOwner, PortableExclusiveOwner, MAX_ATOMIC_SLOT_GENERATION,
};
use crate::wake_hooks::{
    HookOutcome, HookSpec, WakePhase, WakeQueue, WakeScheduler, MAX_AGED_PRIORITY,
};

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

    // WakeScheduler::cancel clears only the target hook's queued flag without disturbing others.
    assert!(age_sched.enqueue(1));
    assert!(age_sched.enqueue(2));
    assert!(age_sched.cancel(1));
    assert!(!age_sched.cancel(1));
    assert!(!age_sched.cancel(99));
    assert!(age_sched.is_due(2, 300));
    assert!(age_sched.cancel(2));

    kani::cover!(
        !is_overlap && min_headroom == 0 && !b_ok,
        "exempt hook bounded by wake_budget"
    );
    kani::cover!(is_overlap && !hr_ok, "overlap bounded by safety margin");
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
