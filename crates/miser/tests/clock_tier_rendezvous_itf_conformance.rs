//! Zero-wildcard Quint ITF conformance replay for `formal/quint/clock_tier_rendezvous.qnt`
//! driving production `miser::rtc_margin::{RetainedSlotSchedule, pairwise_guard_ms, max_coasting_horizon_ms}`
//! and `miser::clocks::ClockQualityTier` (`HYP-11`).

#![forbid(unsafe_code)]

mod common;

use common::itf::{assert_all_actions_covered, ExpectStep, ItfTrace};
use core::num::NonZeroU32;
use miser::clocks::ClockQualityTier;
use miser::handoff::Clock;
use miser::retention::RtcAllocator;
use miser::rtc_margin::{
    max_coasting_horizon_ms, pairwise_guard_ms, FreqRefState, PhasePullOutcome, PhaseSource,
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
    "ppmTrim",
    "ppmTrimSet",
    "freqRefKind",
    "freqRefPeerId",
    "freqRefLocalMs",
    "freqRefAnchorMs",
    "lastObsLocalMs",
    "lastObsSet",
    "clockLost",
    "schedState",
    "pulls",
    "lockedSyncs",
    "lastAnchorTsMs",
    "lastPeerId",
    "lastPeerOffsetMs",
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

fn parse_freq_ref(kind: &str, peer_id: u32, local_ms: u64, anchor_ms: u64) -> FreqRefState {
    match kind {
        "RefNone" => FreqRefState::None,
        "RefAnchor" => FreqRefState::Anchor {
            local_ms,
            anchor_ms,
        },
        "RefHigherPeer" => FreqRefState::HigherPeer {
            peer_id: NonZeroU32::new(peer_id).expect("RefHigherPeer must carry non-zero peer_id"),
            peer_slot_ms: local_ms,
        },
        other => panic!("unexpected FreqRefKind tag `{other}`"),
    }
}

#[test]
fn clock_tier_rendezvous_itf_conformance_replay() {
    let trace = ItfTrace::load_checked_in("clock_tier_rendezvous.itf.json");
    trace.assert_vars(EXPECTED_VARS);

    let default_peer_id = NonZeroU32::new(1).unwrap();
    let mut sched = RetainedSlotSchedule::new(
        1,
        1_000,
        NonZeroU32::new(PERIOD_MS).unwrap(),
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
    let mut prev_clock_lost = false;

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
        let want_ppm_trim = st.field("ppmTrim").as_i64() as i32;
        let want_ppm_trim_set = st.field("ppmTrimSet").as_bool();
        let want_freq_ref = parse_freq_ref(
            st.field("freqRefKind").as_tag(),
            st.field("freqRefPeerId").as_u32(),
            st.field("freqRefLocalMs").as_u64(),
            st.field("freqRefAnchorMs").as_u64(),
        );
        let want_last_obs = if st.field("lastObsSet").as_bool() {
            Some(st.field("lastObsLocalMs").as_u64())
        } else {
            None
        };
        let want_clock_lost = st.field("clockLost").as_bool();
        let want_state = st.field("schedState").as_tag();
        let want_anchor_ts = st.field("lastAnchorTsMs").as_u64();
        let want_peer_id = st.field("lastPeerId").as_u32();
        let want_peer_offset = st.field("lastPeerOffsetMs").as_i64();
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
                assert_eq!(
                    sched.next_slot_ms(win.slots_advanced),
                    Some(win.expected_center_ms),
                    "step {step} canonical next_slot_ms identity"
                );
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
                sched.set_epoch_id(want_epoch);
            }
            "ActPeerPullIgnoredLower" => {
                let before = sched;
                let out = sched.resync_from_peer_sample(
                    default_peer_id,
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
                let peer_id = NonZeroU32::new(want_peer_id).unwrap_or(default_peer_id);
                let (rx_done, toa) = if want_peer_offset >= 0 {
                    (now + want_peer_offset as u64, 0)
                } else {
                    (now, want_peer_offset.unsigned_abs() as u32)
                };
                let out = sched.resync_from_peer_sample(
                    peer_id,
                    rx_done,
                    toa,
                    0,
                    sched.clock_tier(),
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
            "ActPeerPullHigherFull" => {
                let peer_id =
                    NonZeroU32::new(want_peer_id).expect("higher-tier peer pull requires peer_id");
                let (rx_done, toa) = if want_peer_offset >= 0 {
                    (now + want_peer_offset as u64, 0)
                } else {
                    (now, want_peer_offset.unsigned_abs() as u32)
                };
                let out = sched.resync_from_peer_sample(
                    peer_id,
                    rx_done,
                    toa,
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
                if prev_clock_lost {
                    sched.reanchor_epoch(
                        want_epoch,
                        now,
                        want_anchor_ts,
                        want_phase,
                        want_tier,
                        want_tier.default_ppm(),
                    );
                } else {
                    if want_tier != sched.clock_tier() {
                        sched.set_clock_tier(want_tier, want_tier.default_ppm());
                    }
                    let learned = sched
                        .observe_anchor_sync(now, want_anchor_ts, want_phase)
                        .expect("authoritative anchor sync must succeed");
                    assert_eq!(
                        learned, want_ppm_trim,
                        "step {step} observe_anchor_sync trim"
                    );
                }
            }
            other => panic!("unexpected action `{other}`"),
        }

        prev_clock_lost = want_clock_lost;

        assert_eq!(sched.epoch_id(), want_epoch, "step {step}");
        assert_eq!(sched.phase_ms(), want_phase, "step {step}");
        assert_eq!(sched.last_sync_ms(), want_last_sync, "step {step}");
        assert_eq!(sched.clock_tier(), want_tier, "step {step}");
        assert_eq!(sched.peer_ppm(), want_peer_ppm, "step {step}");
        assert_eq!(sched.phase_source(), want_source, "step {step}");
        assert_eq!(sched.residual_phase_err_ms(), want_residual, "step {step}");
        assert_eq!(sched.ppm_trim(), want_ppm_trim, "step {step} ppm_trim");
        assert_eq!(
            sched.ppm_trim_opt().is_some(),
            want_ppm_trim_set,
            "step {step} ppmTrimSet"
        );
        assert_eq!(sched.freq_ref(), want_freq_ref, "step {step} freq_ref");
        assert_eq!(
            sched.last_obs_local_ms(),
            want_last_obs,
            "step {step} last_obs_local_ms"
        );
        expect.verified();
    }

    assert_all_actions_covered(&trace.name, &visited, EXPECTED_ACTIONS);

    // Verify exact coasting horizon tightness against pairwise_guard_ms.
    let h = max_coasting_horizon_ms(5_000, 5_000, JITTER_FLOOR_MS, MAX_GUARD_MS);
    assert_eq!(h, 4_500);
    assert!(pairwise_guard_ms(h, 5_000, 5_000, JITTER_FLOOR_MS) <= MAX_GUARD_MS);
    assert!(pairwise_guard_ms(h + 1, 5_000, 5_000, JITTER_FLOOR_MS) > MAX_GUARD_MS);
}
