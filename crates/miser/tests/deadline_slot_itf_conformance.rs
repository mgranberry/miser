//! Zero-wildcard Quint ITF conformance replay for `formal/quint/deadline_slot.qnt`
//! driving production `miser::timer::DeadlineSlot<u8>` + `SleepHold`.

#![forbid(unsafe_code)]

mod common;

use common::itf::{assert_all_actions_covered, ExpectStep, ItfTrace, JsonValue};
use miser::handoff::SleepHold;
use miser::timer::DeadlineSlot;
use std::collections::BTreeSet;

const EXPECTED_VARS: &[&str] = &[
    "now",
    "hold",
    "opp",
    "reqAt",
    "reqKey",
    "reqAccept",
    "attemptedSlot",
    "attemptedAt",
    "attemptedKey",
    "emittedSlot",
    "emittedAt",
    "emittedKey",
    "firedSlot",
    "firedKey",
    "lastAction",
];

const EXPECTED_ACTIONS: &[&str] = &[
    "ActInit",
    "ActTick",
    "ActArmHoldAccept",
    "ActArmHoldReject",
    "ActArmEarlierHoldAccept",
    "ActArmEarlierHoldReject",
    "ActArmEarlierHoldKeep",
    "ActPollHoldAccept",
    "ActPollHoldReject",
    "ActFireHold",
    "ActArmOppAccept",
    "ActArmOppReject",
    "ActSupersedeOppReject",
    "ActPollOppAccept",
    "ActPollOppReject",
    "ActExpireOpp",
    "ActFireOpp",
    "ActEarlyFire",
    "ActStaleKeyFire",
    "ActDuplicateFire",
    "ActCancelHold",
    "ActCancelOpp",
    "ActReset",
];

fn assert_slot_matches(
    step: usize,
    action: &str,
    label: &str,
    slot: &DeadlineSlot<u8>,
    expected: &JsonValue,
    is_hold: bool,
) {
    let phase = expected.field("phase").as_tag();
    let at = expected.field("at").as_u64();
    let key = expected.field("key").as_u8();
    match phase {
        "Idle" => {
            assert!(
                slot.is_idle(),
                "step {step} ({action}) {label}: expected Idle"
            );
            assert!(
                !slot.is_armed(),
                "step {step} ({action}) {label}: unexpected Armed"
            );
            assert!(
                !slot.is_retry_pending(),
                "step {step} ({action}) {label}: unexpected Retry"
            );
            assert_eq!(slot.pending_at_ms(), None);
            assert_eq!(slot.key(), None);
            assert_eq!(slot.sleep_hold(), SleepHold::Idle);
        }
        "Retry" => {
            assert!(
                slot.is_retry_pending(),
                "step {step} ({action}) {label}: expected Retry"
            );
            assert!(
                !slot.is_armed(),
                "step {step} ({action}) {label}: unexpected Armed"
            );
            assert_eq!(slot.retry_at_ms(), Some(at));
            assert_eq!(slot.pending_at_ms(), Some(at));
            assert_eq!(slot.key(), Some(key));
            assert_eq!(slot.sleep_hold(), SleepHold::HoldWarmSram);
        }
        "Armed" => {
            assert!(
                slot.is_armed(),
                "step {step} ({action}) {label}: expected Armed"
            );
            assert!(
                !slot.is_retry_pending(),
                "step {step} ({action}) {label}: unexpected Retry"
            );
            assert_eq!(slot.armed_at_ms(), Some(at));
            assert_eq!(slot.pending_at_ms(), Some(at));
            assert_eq!(slot.key(), Some(key));
            let want_hold = if is_hold {
                SleepHold::HoldWarmSram
            } else {
                SleepHold::Discardable
            };
            assert_eq!(slot.sleep_hold(), want_hold);
        }
        other => panic!("step {step} ({action}) {label}: unknown Quint Phase `{other}`"),
    }
}

fn dispatch_send<'a>(
    attempted: &'a mut Option<(u8, u64, u8)>,
    emitted: &'a mut Option<(u8, u64, u8)>,
    slot_id: u8,
    accept: bool,
) -> impl FnOnce(u64, u8) -> bool + 'a {
    move |a, k| {
        *attempted = Some((slot_id, a, k));
        if accept {
            *emitted = Some((slot_id, a, k));
        }
        accept
    }
}

fn dispatch_send_at(last_at: &mut Option<u64>, accept: bool) -> impl FnOnce(u64) -> bool + '_ {
    move |at| {
        *last_at = Some(at);
        accept
    }
}

#[test]
fn deadline_slot_itf_conformance_replay() {
    let trace = ItfTrace::load_checked_in("deadline_slot.itf.json");
    trace.assert_vars(EXPECTED_VARS);

    let mut hold: DeadlineSlot<u8> = DeadlineSlot::new();
    let mut opp: DeadlineSlot<u8> = DeadlineSlot::new();
    let mut visited = BTreeSet::new();

    for (step, st) in trace.states.iter().enumerate() {
        let action = st.field("lastAction").as_tag();
        visited.insert(action.to_string());
        let expect = ExpectStep::new(&trace.name, step, action);

        let now = st.field("now").as_u64();
        let req_at = st.field("reqAt").as_u64();
        let req_key = st.field("reqKey").as_u8();
        let req_accept = st.field("reqAccept").as_bool();
        let st_hold = st.field("hold");
        let st_opp = st.field("opp");
        let want_a_slot = st.field("attemptedSlot").as_u8();
        let want_a_at = st.field("attemptedAt").as_u64();
        let want_a_key = st.field("attemptedKey").as_u8();
        let want_e_slot = st.field("emittedSlot").as_u8();
        let want_e_at = st.field("emittedAt").as_u64();
        let want_e_key = st.field("emittedKey").as_u8();
        let want_f_slot = st.field("firedSlot").as_u8();
        let want_f_key = st.field("firedKey").as_u8();

        let mut attempted: Option<(u8, u64, u8)> = None;
        let mut emitted: Option<(u8, u64, u8)> = None;
        let mut fired: Option<(u8, u8)> = None;

        // Drive Rust strictly from explicit Quint inputs `(req_at, req_key, req_accept)` —
        // never reading expected post-state slots (`st_hold` / `st_opp`) as inputs!
        match action {
            "ActInit" => {
                assert_eq!(step, 0);
            }
            "ActTick" => {}
            "ActArmHoldAccept" | "ActArmHoldReject" => {
                let ok = hold.arm_hold(
                    now,
                    req_at,
                    req_key,
                    dispatch_send(&mut attempted, &mut emitted, 1, req_accept),
                );
                assert_eq!(
                    ok,
                    action == "ActArmHoldAccept",
                    "step {step}: arm_hold outcome"
                );
            }
            "ActArmEarlierHoldAccept" | "ActArmEarlierHoldReject" | "ActArmEarlierHoldKeep" => {
                let ok = hold.arm_earlier_hold(
                    now,
                    req_at,
                    req_key,
                    dispatch_send(&mut attempted, &mut emitted, 1, req_accept),
                );
                assert_eq!(
                    ok,
                    action != "ActArmEarlierHoldReject",
                    "step {step}: arm_earlier_hold outcome"
                );
            }
            "ActPollHoldAccept" | "ActPollHoldReject" => {
                let sh = hold.poll_retry(
                    now,
                    dispatch_send(&mut attempted, &mut emitted, 1, req_accept),
                );
                assert_eq!(sh, SleepHold::HoldWarmSram);
            }
            "ActFireHold" => {
                assert!(
                    hold.take_due(now, req_key),
                    "step {step}: hold.take_due expected true"
                );
                fired = Some((1, req_key));
            }
            "ActArmOppAccept" | "ActArmOppReject" | "ActSupersedeOppReject" => {
                let ok = opp.arm_opportunity(
                    now,
                    req_at,
                    req_key,
                    dispatch_send(&mut attempted, &mut emitted, 2, req_accept),
                );
                assert_eq!(
                    ok,
                    action == "ActArmOppAccept",
                    "step {step}: arm_opportunity outcome"
                );
            }
            "ActPollOppAccept" | "ActPollOppReject" | "ActExpireOpp" => {
                let sh = opp.poll_retry(
                    now,
                    dispatch_send(&mut attempted, &mut emitted, 2, req_accept),
                );
                let want_sh = match action {
                    "ActPollOppAccept" => SleepHold::Discardable,
                    "ActPollOppReject" => SleepHold::HoldWarmSram,
                    "ActExpireOpp" => SleepHold::Idle,
                    other => panic!("unexpected pollOpp action `{other}`"),
                };
                assert_eq!(sh, want_sh);
            }
            "ActFireOpp" => {
                assert!(
                    opp.take_due(now, req_key),
                    "step {step}: opp.take_due expected true"
                );
                fired = Some((2, req_key));
            }
            "ActEarlyFire" => {
                if hold.is_armed() && hold.armed_at_ms().is_some_and(|d| now < d) {
                    let k = hold.key().unwrap();
                    assert!(
                        !hold.take_due(now, k),
                        "step {step}: early hold fire must be fenced"
                    );
                } else {
                    let k = opp.key().unwrap();
                    assert!(
                        !opp.take_due(now, k),
                        "step {step}: early opp fire must be fenced"
                    );
                }
            }
            "ActStaleKeyFire" => {
                if let Some(k) = hold.key() {
                    let wrong = if k == 1 { 2 } else { 1 };
                    assert!(
                        !hold.take_due(now, wrong),
                        "step {step}: stale hold key must be fenced"
                    );
                }
                if let Some(k) = opp.key() {
                    let wrong = if k == 1 { 2 } else { 1 };
                    assert!(
                        !opp.take_due(now, wrong),
                        "step {step}: stale opp key must be fenced"
                    );
                }
            }
            "ActDuplicateFire" => {
                if hold.is_idle() {
                    assert!(
                        !hold.take_due(now, 1),
                        "step {step}: duplicate hold fire must be fenced"
                    );
                }
                if opp.is_idle() {
                    assert!(
                        !opp.take_due(now, 1),
                        "step {step}: duplicate opp fire must be fenced"
                    );
                }
            }
            "ActCancelHold" => hold.cancel(),
            "ActCancelOpp" => opp.cancel(),
            "ActReset" => {
                hold.cancel();
                opp.cancel();
            }
            other => panic!("unhandled Quint action in deadline_slot: `{other}`"),
        }

        let got_attempted = attempted.unwrap_or((0, 0, 0));
        assert_eq!(
            got_attempted,
            (want_a_slot, want_a_at, want_a_key),
            "step {step} ({action}): attempted enqueue mismatch"
        );
        let got_emitted = emitted.unwrap_or((0, 0, 0));
        assert_eq!(
            got_emitted,
            (want_e_slot, want_e_at, want_e_key),
            "step {step} ({action}): emitted mismatch"
        );
        let got_fired = fired.unwrap_or((0, 0));
        assert_eq!(
            got_fired,
            (want_f_slot, want_f_key),
            "step {step} ({action}): fired mismatch"
        );
        assert_slot_matches(step, action, "hold", &hold, st_hold, true);
        assert_slot_matches(step, action, "opp", &opp, st_opp, false);

        expect.verified();
    }

    assert_all_actions_covered(&trace.name, &visited, EXPECTED_ACTIONS);
}

/// Supplemental deterministic coverage for `DeadlineSlot<()>` singleton helpers,
/// `ArmedTimerGuard` accessors, and edge branches.
#[test]
fn deadline_slot_itf_singleton_and_guard_helpers() {
    use miser::timer::{ArmedTimerGuard, DeadlineMode};

    let mut last_at: Option<u64> = None;

    let mut s = DeadlineSlot::<()>::default();
    assert_eq!(s, DeadlineSlot::<()>::new());
    assert!(!format!("{s:?}").is_empty());
    assert!(s.is_idle());
    assert_eq!(s.armed_at_ms(), None);
    assert_eq!(s.retry_at_ms(), None);
    assert_eq!(s.mode(), None);
    assert!(s.arm_hold_at(10, 50, dispatch_send_at(&mut last_at, true)));
    assert_eq!(last_at.take(), Some(50));
    assert_eq!(s.mode(), Some(DeadlineMode::Hold));
    assert!(!format!("{s:?}").is_empty());
    assert_eq!(s, s);
    assert_ne!(s, DeadlineSlot::<()>::new());
    assert_eq!(s.retry_at_ms(), None);
    // Idempotent re-arm of identical deadline must not re-emit to host sink.
    assert!(s.arm_hold_at(10, 50, dispatch_send_at(&mut last_at, true)));
    assert_eq!(last_at.take(), None);
    assert!(s.arm_earlier_hold_at(15, 60, dispatch_send_at(&mut last_at, true)));
    assert_eq!(last_at.take(), None);
    assert!(!s.arm_earlier_hold_at(15, 30, dispatch_send_at(&mut last_at, false)));
    assert_eq!(last_at.take(), Some(30));
    assert!(!format!("{s:?}").is_empty());
    assert_eq!(s, s);
    assert_eq!(s.armed_at_ms(), None);
    assert_eq!(
        s.poll_retry_at(20, dispatch_send_at(&mut last_at, true)),
        SleepHold::HoldWarmSram
    );
    assert_eq!(last_at.take(), Some(30));
    assert!(s.take_due_at(30));
    assert!(s.is_idle());

    assert!(s.arm_opportunity_at(10, 25, dispatch_send_at(&mut last_at, true)));
    assert_eq!(last_at.take(), Some(25));
    assert_eq!(s.mode(), Some(DeadlineMode::Opportunity));
    assert!(s.arm_opportunity_at(10, 25, dispatch_send_at(&mut last_at, true)));
    assert_eq!(last_at.take(), None);
    assert_eq!(s.sleep_hold(), SleepHold::Discardable);
    assert!(!s.arm_opportunity_at(30, 25, dispatch_send_at(&mut last_at, true)));
    assert_eq!(last_at.take(), None);
    assert!(s.is_idle());

    assert!(ArmedTimerGuard::arm_timer(100, 7u8, |_, _| false).is_none());
    let g = ArmedTimerGuard::arm_timer(100, 7u8, |at, id| at == 100 && id == 7).unwrap();
    assert_eq!(g.at_ms(), 100);
    assert_eq!(g.timer_id(), 7);
    assert_eq!(g.consume(), (100, 7));

    let g2 = ArmedTimerGuard::arm_timer(200, 9u8, |_, _| true).unwrap();
    assert!(!format!("{g2:?}").is_empty());
    g2.disarm_on_rollback();
}

#[test]
#[should_panic(expected = "ArmedTimerGuard dropped without consume() or disarm_on_rollback()")]
fn deadline_slot_itf_armed_timer_guard_drop_bomb() {
    use miser::timer::ArmedTimerGuard;
    let _leaked = ArmedTimerGuard::arm_timer(300, 1u8, |_, _| true).unwrap();
}
