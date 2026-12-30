//! Fast (`< 3 s`), non-vacuous CBMC (`cargo kani`) proofs for `HYP-10` primitives:
//! - `ArmedTimerGuard<Id>` & `DeadlineSlot<K>` (`Hold` vs. `Opportunity` + `SleepHold`)
//! - `LeaseSlot<L>` & `WindowLease<K, L>` (atomic pre-arm rollback & `PendingReap`)
//! - `BoundedTable<T, N, RESERVED_HIGH>` (reserved quota, protected immunity, victim optimality, `TableFull` non-mutation)
//! - `BoundedSet<Id, N>` (FIFO duplicate-free ring)
//! - `ScavengeSession` (ESP32-C3 `NoLightSleep` SAR ADC, decoupled `DividerGuard`, BLE headroom aging `<= 254`, OCV droop holdoff)

use crate::handoff::SleepHold;
use crate::lease::{LeaseSlot, WindowLease, WindowOpenError, WindowSpan};
use crate::scavenge::{
    AdcTask, BatterySkipReason, PowerState, ScavengeConfig, ScavengeSession, WakeSource,
};
use crate::sleep_lock::SleepLock;
use crate::table::{BoundedSet, BoundedTable, TableEntry, TableFull, UpsertOutcome};
use crate::timer::{ArmedTimerGuard, DeadlineMode, DeadlineSlot};
use crate::wake_hooks::MAX_AGED_PRIORITY;

/// Proof #1: `ArmedTimerGuard` linear lifecycle and `DeadlineSlot` `Hold` vs. `Opportunity`
/// coalescing, equal-deadline key supersession, quiet opportunity expiry, and callback fencing.
#[kani::proof]
fn proof_armed_timer_guard_and_deadline_slot_hold_vs_opportunity() {
    let g_at: u64 = kani::any();
    let g_id: u8 = kani::any();
    let g_accept: bool = kani::any();
    match ArmedTimerGuard::arm_timer(g_at, g_id, |at, id| {
        assert!(at == g_at && id == g_id);
        g_accept
    }) {
        Some(g) => {
            assert!(g_accept && g.at_ms() == g_at && g.timer_id() == g_id);
            if kani::any() {
                let (c_at, c_id) = g.consume();
                assert!(c_at == g_at && c_id == g_id);
            } else {
                g.disarm_on_rollback();
            }
        }
        None => assert!(!g_accept),
    }

    // 1. `Hold` mode: coalesces earliest deadline, clamps late retry to `poll_now`,
    //    holds `HoldWarmSram` across Retry & Armed, and fences early/stale/duplicate fires.
    let now: u64 = kani::any();
    let t1: u64 = kani::any();
    let t2: u64 = kani::any();
    let poll_now: u64 = kani::any();
    kani::assume(now <= 50_000 && t1 <= 100_000 && t2 <= 100_000);
    kani::assume(poll_now >= now && poll_now <= 120_000);

    let mut hold: DeadlineSlot<u8> = DeadlineSlot::new();
    assert!(hold.sleep_hold() == SleepHold::Idle);
    assert!(!hold.arm_earlier_hold(now, t1, 1, |_, _| false));
    assert!(
        hold.sleep_hold() == SleepHold::HoldWarmSram && hold.mode() == Some(DeadlineMode::Hold)
    );
    assert!(!hold.arm_earlier_hold(now, t2, 2, |_, _| false));

    let c1 = if t1 >= now { t1 } else { now };
    let c2 = if t2 >= now { t2 } else { now };
    let (expected_at, expected_key) = if c1 <= c2 { (c1, 1u8) } else { (c2, 2u8) };
    assert!(hold.retry_at_ms() == Some(expected_at) && hold.key() == Some(expected_key));
    assert!(!hold.take_due(u64::MAX, expected_key));

    let mut emitted_hold: Option<(u64, u8)> = None;
    let sh = hold.poll_retry(poll_now, |at, k| {
        emitted_hold = Some((at, k));
        true
    });
    let clamped_at = if expected_at >= poll_now {
        expected_at
    } else {
        poll_now
    };
    assert!(sh == SleepHold::HoldWarmSram);
    assert!(emitted_hold == Some((clamped_at, expected_key)));
    assert!(hold.armed_at_ms() == Some(clamped_at));
    if clamped_at > 0 {
        assert!(!hold.take_due(clamped_at - 1, expected_key));
    }
    assert!(!hold.take_due(clamped_at, expected_key ^ 0xFF));
    assert!(hold.take_due(clamped_at, expected_key));
    assert!(hold.is_idle() && hold.sleep_hold() == SleepHold::Idle);
    assert!(!hold.take_due(clamped_at, expected_key));

    // 2. `Opportunity` mode: equal-deadline key supersession fences old Armed key on queue
    //    rejection, reports `Discardable` when Armed, and expires quietly when `opp_poll > opp_at`.
    let opp_at: u64 = kani::any();
    let opp_poll: u64 = kani::any();
    let opp_accept: bool = kani::any();
    kani::assume(opp_at >= 10 && opp_at <= 50_000 && opp_poll <= 60_000);

    let mut opp: DeadlineSlot<u8> = DeadlineSlot::new();
    assert!(opp.arm_opportunity(10, opp_at, 10, |_, _| true));
    assert!(opp.sleep_hold() == SleepHold::Discardable);
    assert!(!opp.arm_opportunity(10, opp_at, 20, |_, _| false));
    assert!(opp.is_retry_pending() && opp.sleep_hold() == SleepHold::HoldWarmSram);
    // Old armed key 10 MUST be fenced immediately upon supersession!
    assert!(!opp.take_due(opp_at, 10) && !opp.take_due(opp_at, 20));

    let mut emitted_opp: Option<(u64, u8)> = None;
    let opp_sh = opp.poll_retry(opp_poll, |at, k| {
        emitted_opp = Some((at, k));
        opp_accept
    });
    if opp_poll > opp_at {
        assert!(opp.is_idle() && opp_sh == SleepHold::Idle && emitted_opp.is_none());
    } else if opp_accept {
        assert!(opp.is_armed() && opp_sh == SleepHold::Discardable);
        assert!(emitted_opp == Some((opp_at, 20)));
        assert!(!opp.take_due(opp_at, 10));
        assert!(opp.take_due(opp_at, 20) && opp.is_idle());
    } else {
        assert!(opp.is_retry_pending() && opp_sh == SleepHold::HoldWarmSram);
    }

    kani::cover!(c2 < c1 && poll_now > c2, "earlier_hold_clamped_to_poll_now");
    kani::cover!(opp_poll > opp_at, "opportunity_quiet_expiry");
    kani::cover!(
        opp_poll == opp_at && opp_accept,
        "opportunity_exact_deadline_fire"
    );
    kani::cover!(
        opp_poll < opp_at && !opp_accept,
        "opportunity_retry_retained"
    );
}

/// Proof #2: `LeaseSlot` & `WindowLease` pre-arm close timer ordering, auto-disarm rollback
/// on `open` failure, early/stale callback fencing, and `PendingReap` backpressure retention.
#[kani::proof]
fn proof_window_lease_atomic_open_rollback_and_pending_reap() {
    let until_ms: u64 = kani::any();
    let key: u8 = kani::any();
    let bad_key: u8 = kani::any();
    let lease_token: u16 = kani::any();
    let timer_ok: bool = kani::any();
    let open_ok: bool = kani::any();
    let first_reap_ok: bool = kani::any();
    kani::assume(until_ms >= 1 && until_ms <= 100_000 && key != bad_key);

    let mut slot: LeaseSlot<u16> = LeaseSlot::empty();
    assert!(slot.install_empty(lease_token) == Ok(()));
    assert!(slot.install_empty(99) == Err(99));
    assert!(slot.take_for_reap() == Some(lease_token));

    // Exercise ergonomic `WindowLease::open_until_with` (rejection preserves payload, busy check, clean close).
    let mut win_with: WindowLease<u8, u16> = WindowLease::idle();
    let res_with = win_with.open_until_with(until_ms, key, lease_token, |at, k| {
        assert!(at == until_ms && k == key);
        timer_ok
    });
    if !timer_ok {
        assert!(res_with == Err((WindowOpenError::CloseTimerRejected, lease_token)));
        assert!(win_with.is_idle());
    } else {
        assert!(res_with == Ok(()) && win_with.is_open() && win_with.lease() == Some(&lease_token));
        assert!(
            win_with.open_until_with(until_ms, bad_key, 99, |_, _| true)
                == Err((WindowOpenError::Busy, 99))
        );
        assert!(win_with.close_if_due(until_ms, key, |l| {
            assert!(l == lease_token);
            Ok(())
        }));
        assert!(win_with.is_idle());
    }

    let mut win: WindowLease<u8, u16> = WindowLease::idle();
    let mut open_called = false;
    let res = win.open_until(
        until_ms,
        key,
        |at, k| {
            assert!(at == until_ms && k == key);
            timer_ok
        },
        |guard| {
            open_called = true;
            assert!(guard.at_ms() == until_ms && guard.timer_id() == key);
            if open_ok {
                let _ = guard.consume();
                Ok(lease_token)
            } else {
                Err((guard, 7u8))
            }
        },
    );

    if !timer_ok {
        assert!(res == Err(WindowOpenError::CloseTimerRejected) && !open_called && win.is_idle());
    } else if !open_ok {
        // `guard` MUST be auto-disarmed via `disarm_on_rollback()` without panicking!
        assert!(res == Err(WindowOpenError::OpenFailed(7)) && open_called && win.is_idle());
    } else {
        assert!(res == Ok(()) && win.is_open() && win.sleep_hold() == SleepHold::HoldWarmSram);
        assert!(win.lease() == Some(&lease_token));
        assert!(
            win.open_until(
                until_ms,
                key,
                |_, _| true,
                |g| {
                    let _ = g.consume();
                    Ok::<_, (_, u8)>(1u16)
                }
            ) == Err(WindowOpenError::Busy)
        );

        // Early and wrong-key close callbacks MUST be fenced without invoking `reap`.
        assert!(!win.close_if_due(until_ms - 1, key, |_| panic!("early close must not reap")));
        assert!(!win.close_if_due(until_ms, bad_key, |_| panic!("wrong key must not reap")));

        let mut reaped_id: Option<u16> = None;
        let closed = win.close_if_due(until_ms, key, |l| {
            if first_reap_ok {
                reaped_id = Some(l);
                Ok(())
            } else {
                Err(l)
            }
        });

        if first_reap_ok {
            assert!(closed && win.is_idle() && win.sleep_hold() == SleepHold::Idle);
            assert!(reaped_id == Some(lease_token));
        } else {
            assert!(
                !closed && win.is_pending_reap() && win.sleep_hold() == SleepHold::HoldWarmSram
            );
            assert!(win.lease() == Some(&lease_token));
            // Busy while `PendingReap`:
            assert!(
                win.open_until(
                    until_ms,
                    key,
                    |_, _| true,
                    |g| {
                        let _ = g.consume();
                        Ok::<_, (_, u8)>(1u16)
                    }
                ) == Err(WindowOpenError::Busy)
            );
            let sh = win.poll_reap(|l| {
                reaped_id = Some(l);
                Ok(())
            });
            assert!(sh == SleepHold::Idle && win.is_idle() && reaped_id == Some(lease_token));
        }
    }

    kani::cover!(!timer_ok, "close_timer_rejected");
    kani::cover!(timer_ok && !open_ok, "open_failed_guard_disarmed");
    kani::cover!(
        timer_ok && open_ok && !first_reap_ok,
        "pending_reap_retried"
    );
    kani::cover!(timer_ok && open_ok && first_reap_ok, "clean_due_close");
}

#[kani::proof]
fn proof_window_span_fits_until_and_lease_fits_span() {
    let until_ms: u64 = kani::any();
    let span = WindowSpan {
        start_ms: kani::any(),
        duration_ms: kani::any(),
        guard_ms: kani::any(),
    };

    let sum_u128 =
        u128::from(span.start_ms) + u128::from(span.duration_ms) + u128::from(span.guard_ms);
    let expected_fits = span.start_ms < until_ms && sum_u128 <= u128::from(until_ms);

    assert!(span.fits_until(until_ms) == expected_fits);

    let mut win: WindowLease<u8, u8> = WindowLease::idle();
    // Idle always rejects
    assert!(!win.fits_span(span));

    // Open delegates to fits_until(until_ms)
    let _ = win.open_until_with(until_ms, 1, 7, |_, _| true);
    assert!(win.fits_span(span) == expected_fits);

    // PendingReap always rejects
    assert!(!win.force_close(Err));
    assert!(win.is_pending_reap());
    assert!(!win.fits_span(span));

    assert!(win.force_close(|_| Ok(())));

    kani::cover!(expected_fits, "span_fits_open_window");
    kani::cover!(
        !expected_fits && sum_u128 > u128::from(u64::MAX),
        "span_u64_overflow_rejected"
    );
    kani::cover!(
        !expected_fits && span.start_ms < until_ms && sum_u128 <= u128::from(u64::MAX),
        "span_exceeds_until_ms_rejected"
    );
    kani::cover!(
        !expected_fits && span.start_ms == until_ms && span.duration_ms == 0 && span.guard_ms == 0,
        "span_start_at_until_ms_rejected"
    );
    kani::cover!(
        expected_fits && sum_u128 == u128::from(until_ms),
        "span_exact_boundary_fits"
    );
}

#[kani::proof]
fn proof_window_lease_renew_ceiling_and_deadline_handoff_provenance() {
    // 1. WindowLease::renew_until NEVER exceeds hard_ceiling_ms, NEVER resurrects overdue windows,
    //    and preserves original (until_ms, key) on any rejection.
    let cur_until: u64 = kani::any();
    let now_ms: u64 = kani::any();
    let new_until: u64 = kani::any();
    let ceiling: u64 = kani::any();
    let send_ok: bool = kani::any();

    let mut win: WindowLease<u8, u8> = WindowLease::idle();
    let _ = win.open_until(
        cur_until,
        1,
        |_, _| true,
        |g| {
            let _ = g.consume();
            Ok::<u8, (ArmedTimerGuard<u8>, ())>(7)
        },
    );
    let mut emitted_at: Option<u64> = None;
    let renewed = win.renew_until(now_ms, new_until, ceiling, 2, |at, key| {
        assert!(key == 2);
        emitted_at = Some(at);
        send_ok
    });

    if now_ms >= cur_until || new_until.min(ceiling) <= cur_until {
        assert!(!renewed && emitted_at.is_none() && win.until_ms() == Some(cur_until));
    } else if !send_ok {
        assert!(!renewed && emitted_at == Some(new_until.min(ceiling)));
        assert!(win.until_ms() == Some(cur_until));
    } else {
        assert!(renewed && emitted_at == Some(new_until.min(ceiling)));
        assert!(win.until_ms().unwrap() <= ceiling);
        assert!(win.until_ms().unwrap() > cur_until);
    }
    assert!(win.active_key() == Some(if renewed { 2 } else { 1 }));
    if renewed {
        assert!(win.until_ms() == emitted_at);
    }
    assert!(win.force_close(|_| Ok(())));

    // 2. DeadlineSlot preserves Hold vs Handoff provenance regardless of poll_retry/poll_handoff.
    let is_handoff: bool = kani::any();
    let use_poll_handoff: bool = kani::any();
    let mut slot: DeadlineSlot<u8> = DeadlineSlot::new();
    if is_handoff {
        assert!(!slot.arm_handoff(10, 100, 1, |_, _| false));
    } else {
        assert!(!slot.arm_hold(10, 100, 1, |_, _| false));
    }
    let sh = if use_poll_handoff {
        slot.poll_handoff(20, |_, _| true)
    } else {
        slot.poll_retry(20, |_, _| true)
    };
    if is_handoff {
        assert!(sh == SleepHold::Idle && slot.is_idle());
    } else {
        assert!(sh == SleepHold::HoldWarmSram && slot.is_armed());
        assert!(slot.take_due(100, 1));
    }

    kani::cover!(now_ms >= cur_until, "overdue_window_rejected");
    kani::cover!(
        now_ms < cur_until && new_until.min(ceiling) > cur_until && send_ok,
        "ceiling_bounded_renew_accepted"
    );
    kani::cover!(!is_handoff && use_poll_handoff, "hold_polled_via_handoff");
    kani::cover!(is_handoff && !use_poll_handoff, "handoff_polled_via_retry");
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct ProofEntry {
    key: u8,
    tier: u8,
    rank: u32,
    protected: bool,
    allow_same_tier: bool,
}

impl TableEntry for ProofEntry {
    type Key = u8;
    type Tier = u8;

    fn key(&self) -> u8 {
        self.key
    }

    fn tier(&self) -> u8 {
        self.tier
    }

    fn eviction_rank(&self) -> u32 {
        self.rank
    }

    fn is_protected(&self) -> bool {
        self.protected
    }

    fn is_high_tier(&self) -> bool {
        self.tier >= 3
    }

    fn evictable_by(&self, incoming_tier: u8) -> bool {
        !self.protected
            && if self.allow_same_tier {
                incoming_tier >= self.tier
            } else {
                incoming_tier > self.tier
            }
    }

    fn refresh_from(&mut self, incoming: Self) {
        if incoming.tier > self.tier {
            self.tier = incoming.tier;
        }
        self.rank = incoming.rank;
        self.protected = incoming.protected;
        self.allow_same_tier = incoming.allow_same_tier;
    }
}

fn arbitrary_entry(key: u8) -> ProofEntry {
    let tier: u8 = kani::any();
    let rank: u32 = kani::any();
    kani::assume(key >= 1 && key <= 4 && tier >= 1 && tier <= 3);
    ProofEntry {
        key,
        tier,
        rank,
        protected: kani::any(),
        allow_same_tier: kani::any(),
    }
}

/// Proof #3: `BoundedTable<T, 3, 1>` reserved high-tier quota (`non_high_count <= 2`),
/// protected active-peer immunity, monotonic refresh tier, optimal lowest-`(tier, rank)`
/// victim selection, and universal-witness `Err(TableFull)` non-mutation.
#[kani::proof]
#[kani::unwind(5)]
fn proof_bounded_table_reserved_high_protection_and_non_mutating_full() {
    let mut tbl: BoundedTable<ProofEntry, 3, 1> = BoundedTable::new();
    let e0 = arbitrary_entry(1);
    let e1 = arbitrary_entry(2);
    let _ = tbl.upsert(e0);
    let _ = tbl.upsert(e1);
    if kani::any() {
        let e2 = arbitrary_entry(3);
        let _ = tbl.upsert(e2);
    }

    let before = *tbl.as_slots();
    let before_non_high = tbl.non_high_count();
    assert!(before_non_high <= 2);

    let in_key: u8 = kani::any();
    kani::assume(in_key >= 1 && in_key <= 4);
    let inc = arbitrary_entry(in_key);
    let w: usize = kani::any();
    kani::assume(w < 3);

    // Independent admission-existence oracle BEFORE calling `tbl.upsert(inc)`.
    let mut has_existing = false;
    let mut has_free = false;
    let mut has_legal_victim = false;
    let mut i = 0;
    while i < 3 {
        match before[i] {
            None => has_free = true,
            Some(c) => {
                if c.key == inc.key {
                    has_existing = true;
                }
                let quota_ok = inc.is_high_tier() || !c.is_high_tier();
                if quota_ok && c.evictable_by(inc.tier) {
                    has_legal_victim = true;
                }
            }
        }
        i += 1;
    }
    let can_claim_free = has_free && (inc.is_high_tier() || before_non_high < 2);
    let legal_admission_exists = has_existing || can_claim_free || has_legal_victim;

    // Preflight `can_admit` MUST match exact admission existence without mutating `tbl`.
    assert!(tbl.can_admit(&inc.key, inc.tier, inc.is_high_tier()) == legal_admission_exists);
    assert!(*tbl.as_slots() == before);

    let out = tbl.upsert(inc);
    assert!(tbl.non_high_count() <= 2);
    // Complete iff check: `Err(TableFull)` occurs IF AND ONLY IF no legal admission exists.
    assert!(matches!(out, Err(TableFull(_))) == !legal_admission_exists);

    // Protected entry at arbitrary witness slot `w` MUST still be present with `tier >= old.tier`!
    if let Some(old_w) = before[w] {
        if old_w.protected {
            let Some(cur) = tbl.get(&old_w.key) else {
                panic!("protected entry evicted");
            };
            assert!(cur.tier >= old_w.tier);
        }
    }

    match out {
        Ok(UpsertOutcome::Inserted { idx }) => {
            assert!(before[idx].is_none());
            assert!(tbl.slot(idx) == Some(&inc));
            if w != idx {
                assert!(tbl.as_slots()[w] == before[w]);
            }
        }
        Ok(UpsertOutcome::Refreshed { idx }) => {
            let Some(old) = before[idx] else {
                panic!("refreshed empty slot");
            };
            let Some(cur) = tbl.slot(idx) else {
                panic!("refreshed slot missing");
            };
            let exp_tier = if old.tier >= inc.tier {
                old.tier
            } else {
                inc.tier
            };
            assert!(old.key == inc.key && cur.tier == exp_tier);
            if w != idx {
                assert!(tbl.as_slots()[w] == before[w]);
            }
        }
        Ok(UpsertOutcome::Evicted { idx, victim }) => {
            assert!(before[idx] == Some(victim));
            assert!(tbl.slot(idx) == Some(&inc));
            assert!(!victim.protected && victim.evictable_by(inc.tier));
            if w != idx {
                assert!(tbl.as_slots()[w] == before[w]);
            }
            // Independent optimality check against arbitrary witness slot `w`:
            if let Some(cand) = before[w] {
                let quota_ok = inc.is_high_tier() || !cand.is_high_tier();
                if quota_ok && cand.evictable_by(inc.tier) {
                    let cand_strictly_better = cand.tier < victim.tier
                        || (cand.tier == victim.tier && cand.rank < victim.rank);
                    assert!(!cand_strictly_better);
                }
            }
        }
        Err(TableFull(rejected)) => {
            assert!(rejected == inc);
            assert!(tbl.as_slots()[w] == before[w]);
        }
    }

    kani::cover!(
        matches!(out, Ok(UpsertOutcome::Inserted { .. })),
        "table_inserted"
    );
    kani::cover!(
        matches!(out, Ok(UpsertOutcome::Refreshed { .. })),
        "table_refreshed"
    );
    kani::cover!(
        matches!(out, Ok(UpsertOutcome::Evicted { .. })),
        "table_evicted"
    );
    kani::cover!(matches!(out, Err(TableFull(_))), "table_full_unchanged");
}

/// Proof #4: `BoundedSet<u8, 3>` duplicate-free compact invariant, FIFO oldest-eviction,
/// and order-preserving `remove`.
#[kani::proof]
#[kani::unwind(5)]
fn proof_bounded_set_fifo_dedup_no_duplicates() {
    let a: u8 = kani::any();
    let b: u8 = kani::any();
    let c: u8 = kani::any();
    let d: u8 = kani::any();
    kani::assume(a != b && a != c && b != c);

    let mut set: BoundedSet<u8, 3> = BoundedSet::new();
    assert!(set.insert(a) && set.insert(b) && !set.insert(a));
    assert!(set.len() == 2 && set.slot(0) == Some(a) && set.slot(1) == Some(b));

    assert!(set.insert(c));
    assert!(set.len() == 3 && set.contains(&a) && set.contains(&b) && set.contains(&c));

    let added_d = set.insert(d);
    if d == a || d == b || d == c {
        assert!(!added_d && set.slot(0) == Some(a) && set.slot(2) == Some(c));
    } else {
        assert!(added_d && set.len() == 3);
        assert!(
            !set.contains(&a)
                && set.slot(0) == Some(b)
                && set.slot(1) == Some(c)
                && set.slot(2) == Some(d)
        );
    }

    // No two distinct indices ever hold equal values.
    let i: usize = kani::any();
    let j: usize = kani::any();
    kani::assume(i < set.len() && j < set.len() && i != j);
    assert!(set.slot(i) != set.slot(j));

    assert!(set.remove(&c) && !set.contains(&c) && set.len() == 2);
    kani::cover!(added_d, "fifo_wrap_evicted_oldest");
    kani::cover!(!added_d, "duplicate_rejected_at_capacity");
}

/// Proof #5a: `ScavengeSession` ESP32-C3 `NoLightSleep` SAR ADC guard, decoupled under-load
/// `DividerGuard`, overlapping panel + external loads, live BLE headroom `254` aging clamp,
/// and post-load OCV droop immunity / abort cleanup.
#[kani::proof]
#[kani::unwind(4)]
#[kani::solver(kissat)]
fn proof_ble_adc_scavenge_light_sleep_lock_headroom_and_ocv_droop_gate() {
    let headroom: u32 = kani::any();
    let panel_load: bool = kani::any();
    let ext_load: bool = kani::any();
    let abort_ocv: bool = kani::any();
    let raw_mv: u16 = kani::any();
    kani::assume(headroom <= 5_000 && raw_mv >= 3_000 && raw_mv <= 4_300);

    let lock = SleepLock::new();
    let cfg = ScavengeConfig {
        tick_ms: 1_000,
        post_load_holdoff_ticks: 1,
        base_batt_prio: 253,
        req_ble_headroom_us: 2_000,
        idle_deep_sleep_ticks: 1,
        batt_ema_shift: 2,
    };
    let mut s = ScavengeSession::new(&lock, cfg);

    if ext_load {
        s.sync_external_load(true, 1);
    }

    if panel_load {
        let Ok(true) = s.begin_panel_start(headroom) else {
            panic!("panel start must succeed");
        };
        assert!(s.wake_source() == WakeSource::PanelStart && lock.active_deep_guards() == 1);
    } else {
        let Ok(true) = s.enter_ble_slot(headroom) else {
            panic!("ble slot must succeed");
        };
        assert!(s.wake_source() == WakeSource::BleSlot && lock.active_deep_guards() == 0);
    }
    let any_load = panel_load || ext_load;
    assert!(s.heavy_load_active() == any_load);
    assert!(s.power() == PowerState::CpuAwake && lock.active_light_guards() == 1);

    // 1. Ladder ADC ALWAYS holds `active_light_guards() == 2`, blocks sleep & teardown,
    //    and inhibits `overlap_rc_cal` under EITHER load!
    let Ok(Some(adc_g)) = s.begin_ladder_adc() else {
        panic!("ladder adc must start");
    };
    assert!(s.adc_task() == AdcTask::Ladder && lock.active_light_guards() == 2);
    assert!(adc_g.overlap_rc_cal() == (!any_load && headroom >= 2_000));
    assert!(!s.return_to_light_sleep() && !s.try_enter_deep_sleep() && !s.teardown());
    assert!(s.finish_ladder_adc(adc_g, headroom).is_ok());
    assert!(s.adc_task() == AdcTask::None && lock.active_light_guards() == 1);

    // 2. Decoupled `DividerGuard` (`begin_switched_adc`) works even under `any_load`,
    //    holding `NoLightSleep` and blocking sleep & teardown without touching EMA!
    let Ok(Some(sw_g)) = s.begin_switched_adc() else {
        panic!("switched adc must start");
    };
    assert!(
        s.divider_enabled()
            && s.adc_task() == AdcTask::SwitchedPin
            && lock.active_light_guards() == 2
            && !s.teardown()
            && !s.return_to_light_sleep()
    );
    assert!(s.finish_switched_adc(sw_g).is_ok());
    assert!(!s.divider_enabled() && s.battery().ema_mv().is_none());

    // 3. Exempt WDT runs regardless of BLE headroom; OCV enforces headroom + EITHER load!
    assert!(s.run_exempt_wdt() && s.wdt_fed());
    match s.try_begin_battery_ocv() {
        Err(BatterySkipReason::TightBleHeadroom) => {
            assert!(headroom < 2_000 && !s.divider_enabled());
            assert!(s.batt_prio() == MAX_AGED_PRIORITY);
        }
        Err(BatterySkipReason::LoadDroopHoldoff) => {
            assert!(headroom >= 2_000 && any_load && !s.divider_enabled());
        }
        Ok(ocv_g) => {
            assert!(headroom >= 2_000 && !any_load);
            assert!(s.divider_enabled() && lock.active_light_guards() == 2 && !s.teardown());
            if abort_ocv {
                assert!(s.abort_battery_ocv(ocv_g).is_ok());
                assert!(!s.divider_enabled() && s.batt_due() && s.battery().ema_mv().is_none());
            } else {
                let Ok(ema) = s.finish_battery_ocv(ocv_g, raw_mv) else {
                    panic!("originating finish_battery_ocv must succeed");
                };
                assert!(!s.divider_enabled() && ema == Some(raw_mv));
            }
        }
        Err(_) => panic!("unexpected skip reason"),
    }

    // 4. Overlapping load clearance: ending one source must NEVER clear the other!
    if panel_load && ext_load {
        s.sync_external_load(false, 2);
        assert!(s.heavy_load_active() && s.panel_load_active() && !s.can_sample_ocv());
    }
    if panel_load {
        assert!(s.end_panel_load());
    }
    if ext_load && !panel_load {
        s.sync_external_load(false, 2);
    }
    assert!(s.return_to_light_sleep() && lock.active_light_guards() == 0 && !s.divider_enabled());
    assert!(s.teardown());

    kani::cover!(
        panel_load && ext_load,
        "overlapping_panel_and_external_load_preserved"
    );
    kani::cover!(
        !panel_load && ext_load && headroom >= 2_000,
        "external_load_alone_blocks_rc_cal_and_ocv"
    );
    kani::cover!(headroom < 2_000, "tight_ble_headroom_aged_to_254");
    kani::cover!(
        !any_load && headroom >= 2_000 && abort_ocv,
        "ocv_mid_settle_abort_cleanup"
    );
    kani::cover!(
        !any_load && headroom >= 2_000 && !abort_ocv,
        "ocv_settled_sample_recorded"
    );
}

/// Proof #5b: Two simultaneously active `ScavengeSession`s with matching ADC tasks and
/// generations on BOTH a shared `SleepLock` AND distinct `SleepLock`s reject foreign guards
/// with `Err(guard)` across all 4 completion/abort paths while preserving states, lock counts,
/// and `teardown()` refusal.
#[kani::proof]
#[kani::unwind(4)]
fn proof_scavenge_cross_session_and_distinct_lock_guard_fencing() {
    let same_lock: bool = kani::any();
    let task_kind: u8 = kani::any();
    kani::assume(task_kind <= 2);

    let lock_a = SleepLock::new();
    let lock_b = SleepLock::new();
    let peer_lock = if same_lock { &lock_a } else { &lock_b };

    let cfg = ScavengeConfig::DEFAULT;
    let mut a = ScavengeSession::new(&lock_a, cfg);
    let mut b = ScavengeSession::new(peer_lock, cfg);

    assert!(a.enter_ble_slot(3_000) == Ok(true));
    assert!(b.enter_ble_slot(3_000) == Ok(true));

    let expected_a_lights: u16 = if same_lock { 4 } else { 2 };
    let expected_b_lights: u16 = if same_lock { 0 } else { 2 };

    match task_kind {
        0 => {
            let Ok(Some(ga)) = a.begin_ladder_adc() else {
                panic!("a ladder adc must start");
            };
            let Ok(Some(gb)) = b.begin_ladder_adc() else {
                panic!("b ladder adc must start");
            };
            let Err(ga) = b.finish_ladder_adc(ga, 3_000) else {
                panic!("b must reject foreign ladder guard");
            };
            assert!(
                a.adc_task() == AdcTask::Ladder
                    && b.adc_task() == AdcTask::Ladder
                    && lock_a.active_light_guards() == expected_a_lights
                    && lock_b.active_light_guards() == expected_b_lights
                    && !a.teardown()
                    && !b.teardown()
            );
            assert!(a.finish_ladder_adc(ga, 3_000).is_ok());
            assert!(b.finish_ladder_adc(gb, 3_000).is_ok());
        }
        1 => {
            let Ok(Some(ga)) = a.begin_switched_adc() else {
                panic!("a switched adc must start");
            };
            let Ok(Some(gb)) = b.begin_switched_adc() else {
                panic!("b switched adc must start");
            };
            let Err(ga) = b.finish_switched_adc(ga) else {
                panic!("b must reject foreign switched guard");
            };
            assert!(
                a.adc_task() == AdcTask::SwitchedPin
                    && b.adc_task() == AdcTask::SwitchedPin
                    && a.divider_enabled()
                    && b.divider_enabled()
                    && lock_a.active_light_guards() == expected_a_lights
                    && lock_b.active_light_guards() == expected_b_lights
                    && !a.teardown()
                    && !b.teardown()
            );
            assert!(a.finish_switched_adc(ga).is_ok());
            assert!(b.finish_switched_adc(gb).is_ok());
            assert!(!a.divider_enabled() && !b.divider_enabled());
        }
        _ => {
            let Ok(ga) = a.try_begin_battery_ocv() else {
                panic!("a ocv must start");
            };
            let Ok(gb) = b.try_begin_battery_ocv() else {
                panic!("b ocv must start");
            };
            let Err(ga) = b.finish_battery_ocv(ga, 3_950) else {
                panic!("b must reject foreign ocv finish");
            };
            let Err(ga) = b.abort_battery_ocv(ga) else {
                panic!("b must reject foreign ocv abort");
            };
            assert!(
                a.adc_task() == AdcTask::BatteryOcv
                    && b.adc_task() == AdcTask::BatteryOcv
                    && a.divider_enabled()
                    && b.divider_enabled()
                    && a.battery().ema_mv().is_none()
                    && b.battery().ema_mv().is_none()
                    && lock_a.active_light_guards() == expected_a_lights
                    && lock_b.active_light_guards() == expected_b_lights
                    && !a.teardown()
                    && !b.teardown()
            );
            let Ok(ema) = a.finish_battery_ocv(ga, 3_950) else {
                panic!("a ocv finish must succeed");
            };
            assert!(ema == Some(3_950));
            assert!(b.abort_battery_ocv(gb).is_ok());
            assert!(
                !a.divider_enabled()
                    && !b.divider_enabled()
                    && b.battery().ema_mv().is_none()
                    && b.batt_due()
            );
        }
    }

    assert!(a.teardown() && b.teardown());
    assert!(lock_a.can_deep_sleep() && lock_b.can_deep_sleep());

    kani::cover!(same_lock && task_kind == 0, "shared_lock_ladder_fenced");
    kani::cover!(!same_lock && task_kind == 0, "distinct_lock_ladder_fenced");
    kani::cover!(same_lock && task_kind == 1, "shared_lock_switched_fenced");
    kani::cover!(
        !same_lock && task_kind == 1,
        "distinct_lock_switched_fenced"
    );
    kani::cover!(same_lock && task_kind == 2, "shared_lock_ocv_fenced");
    kani::cover!(!same_lock && task_kind == 2, "distinct_lock_ocv_fenced");
}
