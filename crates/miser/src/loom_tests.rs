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
