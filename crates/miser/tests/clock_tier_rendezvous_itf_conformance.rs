//! Zero-wildcard Quint ITF conformance replay for `formal/quint/clock_tier_rendezvous.qnt`
//! driving production `miser::rtc_margin::{RetainedSlotSchedule, pairwise_guard_ms, max_coasting_horizon_ms}`
//! and `miser::clocks::ClockQualityTier` (`HYP-11`).

#![forbid(unsafe_code)]

mod common;

use common::itf::{assert_all_actions_covered, ExpectStep, ItfTrace};
use miser::clocks::ClockQualityTier;
use miser::handoff::Clock;
use miser::retention::RtcAllocator;
use miser::rtc_margin::{
    max_coasting_horizon_ms, pairwise_guard_ms, PhasePullOutcome, PhaseSource,
    RetainedSlotSchedule, ScheduleExpired, RTC_SLOT_SCHEDULE_RETENTION_WORDS,
};
use std::collections::BTreeSet;

const EXPECTED_VARS: &[&str] = &[
    "now",
    "epochId",
    "phaseMs",
    "lastSyncMs",
    "localTier",
    "peerPpm",
    "phaseSource",
    "residualPhaseErrMs",
    "schedState",
    "pulls",
    "lastOpenRx",
    "lastCenter",
    "lastCloseRx",
    "lastGuard",
    "lastSlotsAdvanced",
    "lastStepMs",
    "lastAction",
];

const EXPECTED_ACTIONS: &[&str] = &[
    "ActInit",
    "ActWakeAdvanceOk",
    "ActWakeGuardExceeded",
    "ActWakeClockLost",
    "ActPeerPullIgnoredLower",
    "ActPeerPullEqualAvg",
    "ActPeerPullHigherFull",
    "ActAnchorResync",
];

const PERIOD_MS: u32 = 1_000;
const JITTER_FLOOR_MS: u32 = 5;
const MAX_GUARD_MS: u64 = 50;
const MAX_STEP_MS: u32 = 15;

fn parse_tier(tag: &str) -> ClockQualityTier {
    match tag {
        "TierUnknown" => ClockQualityTier::Unknown,
        "TierUncalRc" => ClockQualityTier::UncalibratedRc,
        "TierCalRc" => ClockQualityTier::CalibratedRc,
        "TierXtal32k" => ClockQualityTier::Xtal32k,
        other => panic!("unexpected ClockTier tag `{other}`"),
    }
}

fn parse_source(tag: &str) -> PhaseSource {
    match tag {
        "SrcAuthoritative" => PhaseSource::AuthoritativeAnchor,
        "SrcPeerCoasting" => PhaseSource::PeerCoasting,
        other => panic!("unexpected PhaseSrc tag `{other}`"),
    }
}

#[test]
fn clock_tier_rendezvous_itf_conformance_replay() {
    let trace = ItfTrace::load_checked_in("clock_tier_rendezvous.itf.json");
    trace.assert_vars(EXPECTED_VARS);

    let mut sched = RetainedSlotSchedule::new(
        1,
        1_000,
        PERIOD_MS,
        1_000,
        ClockQualityTier::CalibratedRc.default_ppm(),
        5_000,
        JITTER_FLOOR_MS,
        ClockQualityTier::CalibratedRc,
        PhaseSource::AuthoritativeAnchor,
    );

    let mut bank = [0u32; RTC_SLOT_SCHEDULE_RETENTION_WORDS];
    let mut alloc = RtcAllocator::for_bank(&bank);
    let slot = alloc
        .carve::<RetainedSlotSchedule>()
        .expect("slot schedule must fit in RTC bank");

    let mut visited = BTreeSet::new();

    for (step, st) in trace.states.iter().enumerate() {
        let action = st.field("lastAction").as_tag();
        visited.insert(action.to_string());
        let expect = ExpectStep::new(&trace.name, step, action);

        let now = st.field("now").as_u64();
        let want_epoch = st.field("epochId").as_u32();
        let want_phase = st.field("phaseMs").as_u64();
        let want_last_sync = st.field("lastSyncMs").as_u64();
        let want_tier = parse_tier(st.field("localTier").as_tag());
        let want_peer_ppm = st.field("peerPpm").as_u32();
        let want_source = parse_source(st.field("phaseSource").as_tag());
        let want_residual = st.field("residualPhaseErrMs").as_u32();
        let want_state = st.field("schedState").as_tag();
        let want_open = st.field("lastOpenRx").as_u64();
        let want_center = st.field("lastCenter").as_u64();
        let want_close = st.field("lastCloseRx").as_u64();
        let want_guard = st.field("lastGuard").as_u64();
        let want_slots = st.field("lastSlotsAdvanced").as_u64();
        let want_step = st.field("lastStepMs").as_i64();

        match action {
            "ActInit" => {
                assert_eq!(step, 0);
            }
            "ActWakeAdvanceOk" => {
                // Simulate deep-sleep stash + restore before advancing.
                slot.stash(&mut bank, &sched).expect("stash schedule");
                sched = slot.restore(&bank).expect("restore schedule");

                let win = sched
                    .next_usable_slot_from_clock(
                        Clock::Sample {
                            epoch: want_epoch,
                            ms: now,
                        },
                        MAX_GUARD_MS,
                    )
                    .expect("valid wake advance must succeed");
                assert_eq!(win.open_rx_at_ms, want_open, "step {step} open_rx");
                assert_eq!(win.expected_center_ms, want_center, "step {step} center");
                assert_eq!(win.close_rx_at_ms, want_close, "step {step} close_rx");
                assert_eq!(win.guard_ms, want_guard, "step {step} guard");
                assert_eq!(win.slots_advanced, want_slots, "step {step} slots_advanced");
                assert!(win.open_rx_at_ms >= now);
                assert!(win.open_rx_at_ms <= win.expected_center_ms);
                assert!(win.expected_center_ms <= win.close_rx_at_ms);
                assert_eq!(win.close_rx_at_ms - win.open_rx_at_ms, 2 * win.guard_ms);
                assert!(win.guard_ms <= MAX_GUARD_MS);
            }
            "ActWakeGuardExceeded" => {
                let err = sched
                    .next_usable_slot_from_clock(
                        Clock::Sample {
                            epoch: want_epoch,
                            ms: now,
                        },
                        MAX_GUARD_MS,
                    )
                    .expect_err("drift beyond MAX_GUARD_MS must fail closed");
                assert_eq!(err, ScheduleExpired::GuardBudgetExceeded, "step {step}");
                assert_eq!(want_state, "SchedExpired", "step {step}");
            }
            "ActWakeClockLost" => {
                let err_unknown = sched
                    .next_usable_slot_from_clock(Clock::Unknown, MAX_GUARD_MS)
                    .expect_err("Clock::Unknown must fail closed");
                assert_eq!(
                    err_unknown,
                    ScheduleExpired::ClockContinuityLost,
                    "step {step}"
                );

                let err_epoch = sched
                    .next_usable_slot_from_clock(
                        Clock::Sample {
                            epoch: want_epoch,
                            ms: now,
                        },
                        MAX_GUARD_MS,
                    )
                    .expect_err("epoch mismatch must fail closed");
                assert_eq!(
                    err_epoch,
                    ScheduleExpired::ClockContinuityLost,
                    "step {step}"
                );
                sched.epoch_id = want_epoch;
            }
            "ActPeerPullIgnoredLower" => {
                let before = sched;
                let out = sched.resync_from_peer_sample(
                    now,
                    0,
                    0,
                    ClockQualityTier::UncalibratedRc,
                    MAX_STEP_MS,
                );
                assert_eq!(out, PhasePullOutcome::IgnoredLowerTier, "step {step}");
                assert_eq!(sched, before, "step {step}");
                assert_eq!(want_step, 0, "step {step}");
            }
            "ActPeerPullEqualAvg" => {
                let out =
                    sched.resync_from_peer_sample(now + 24, 0, 0, sched.clock_tier, MAX_STEP_MS);
                assert_eq!(
                    out,
                    PhasePullOutcome::Applied {
                        applied_step_ms: want_step,
                        residual_error_ms: want_residual,
                        source: PhaseSource::PeerCoasting,
                    },
                    "step {step}"
                );
            }
            "ActPeerPullHigherFull" => {
                let out = sched.resync_from_peer_sample(
                    now,
                    24,
                    0,
                    ClockQualityTier::Xtal32k,
                    MAX_STEP_MS,
                );
                assert_eq!(
                    out,
                    PhasePullOutcome::Applied {
                        applied_step_ms: want_step,
                        residual_error_ms: want_residual,
                        source: PhaseSource::PeerCoasting,
                    },
                    "step {step}"
                );
            }
            "ActAnchorResync" => {
                sched = RetainedSlotSchedule::new(
                    want_epoch,
                    want_phase,
                    PERIOD_MS,
                    want_last_sync,
                    want_tier.default_ppm(),
                    want_peer_ppm,
                    JITTER_FLOOR_MS,
                    want_tier,
                    PhaseSource::AuthoritativeAnchor,
                );
            }
            other => panic!("unexpected action `{other}`"),
        }

        assert_eq!(sched.epoch_id, want_epoch, "step {step}");
        assert_eq!(sched.phase_ms, want_phase, "step {step}");
        assert_eq!(sched.last_sync_ms, want_last_sync, "step {step}");
        assert_eq!(sched.clock_tier, want_tier, "step {step}");
        assert_eq!(sched.peer_ppm, want_peer_ppm, "step {step}");
        assert_eq!(sched.phase_source, want_source, "step {step}");
        assert_eq!(sched.residual_phase_err_ms(), want_residual, "step {step}");
        expect.verified();
    }

    assert_all_actions_covered(&trace.name, &visited, EXPECTED_ACTIONS);

    // Verify exact coasting horizon tightness against pairwise_guard_ms.
    let h = max_coasting_horizon_ms(5_000, 5_000, JITTER_FLOOR_MS, MAX_GUARD_MS);
    assert_eq!(h, 4_500);
    assert!(pairwise_guard_ms(h, 5_000, 5_000, JITTER_FLOOR_MS) <= MAX_GUARD_MS);
    assert!(pairwise_guard_ms(h + 1, 5_000, 5_000, JITTER_FLOOR_MS) > MAX_GUARD_MS);
}
