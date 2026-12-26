use crate::clocks::{
    plan_sleep_clocks, BleCompanionController, BleIdleAction, BleIdlePolicy, BleSleepClockChoice,
    BoardClocks, LowFreqClockDiscovery, RtcClockRetention, RtcSlowClockChoice, SleepClockPlan,
    XtalProbeOutcome, MAX_SLEEP_CLOCK_PPM, MIN_SLEEP_CLOCK_PPM, RTC_CLOCK_RETENTION_WORDS,
};
use crate::retention::RtcAllocator;
use crate::rtc_margin::{
    CalibratedGuardState, Confidence, Coverage, RtcMarginEstimator, RtcPolicy,
    CALIBRATED_GUARD_HARD_EXPIRY_US, CALIBRATED_GUARD_REFRESH_US, CALIBRATED_GUARD_RETRY_US,
    RC_CALIBRATED_FLOOR_PPM, RC_STOCK_FALLBACK_PPM, RTC_MARGIN_PAYLOAD_WORDS,
};

/// Proof #10: `RtcMarginEstimator` 19-word retention bijection/corruption rejection,
/// `observe_at` ppm clamping & wraparound gap reset, and `CalibratedGuardState` fencing.
#[kani::proof]
#[kani::unwind(33)]
#[kani::solver(kissat)]
fn proof_rtc_margin_estimator_bounds_retention_and_calibrated_guard() {
    // 1. 19-word retention payload decode validation & universal-index 608-bit bijection.
    let raw: [u32; RTC_MARGIN_PAYLOAD_WORDS] = kani::any();
    let cov = if kani::any() {
        Coverage::P99
    } else {
        Coverage::P999
    };
    let conf = if kani::any() {
        Confidence::C95
    } else {
        Confidence::C99
    };
    let policy = RtcPolicy {
        coverage: cov,
        confidence: conf,
    };

    let decoded = RtcMarginEstimator::decode_retention_payload(&raw, policy);
    if let Some(est) = decoded {
        assert!(est.policy() == policy);
        let summary = est.estimate();
        let ppm = est.effective_ppm();
        assert!(ppm <= RC_STOCK_FALLBACK_PPM);
        assert!(summary.samples <= 16_384);
        assert!(raw[1] <= RC_STOCK_FALLBACK_PPM && raw[2] <= RC_STOCK_FALLBACK_PPM);
        assert!((raw[0] >> 24) == 0 && ((raw[0] >> 16) & 0xFF) < 8);
        assert!(raw[9] <= 8192 && raw[15] <= 8192);
        // Universal witness over all 19 words avoids 76-byte memcmp loop unrolling!
        let reenc = est.encode_retention_payload();
        let w: usize = kani::any();
        kani::assume(w < RTC_MARGIN_PAYLOAD_WORDS);
        assert!(reenc[w] == raw[w]);
    }

    // 2. Live Q19 observation bounds, timestamp wraparound gap reset, and retention roundtrip
    // (retention intentionally clears transient pre-sleep previous_period/previous_ms).
    let mut live = RtcMarginEstimator::new(policy);
    let new_q19: u32 = kani::any();
    let t0: u32 = kani::any();
    let dt: u32 = kani::any();
    let est_obs = live.observe_at(t0, 1u32 << 19, new_q19, 65_000);
    let eff = live.effective_ppm();
    assert!(eff >= RC_CALIBRATED_FLOOR_PPM && eff <= RC_STOCK_FALLBACK_PPM);
    if let Some(f) = est_obs.fast_ppm {
        assert!(f >= RC_CALIBRATED_FLOOR_PPM && f < RC_STOCK_FALLBACK_PPM);
    }
    let _ = live.observe_at(t0.wrapping_add(dt), new_q19, 1u32 << 19, 65_000);
    let eff2 = live.effective_ppm();
    assert!(eff2 >= RC_CALIBRATED_FLOOR_PPM && eff2 <= RC_STOCK_FALLBACK_PPM);
    let enc = live.encode_retention_payload();
    let restored = match RtcMarginEstimator::decode_retention_payload(&enc, policy) {
        Some(r) => r,
        None => panic!("live encoded RtcMarginEstimator must decode"),
    };
    assert!(restored.estimate() == live.estimate() && restored.effective_ppm() == eff2);

    // 3. CalibratedGuardState generation-fenced staging, refresh, hard expiry, and retry.
    let mut guard = CalibratedGuardState::new();
    let t_req: u64 = kani::any();
    let t_now: u64 = kani::any();
    let gen0: u32 = kani::any();
    let gen1: u32 = kani::any();
    let idle: bool = kani::any();

    guard.record_staged(t_req, gen0);
    let rem = guard.sync(t_now, gen1, idle);
    if !idle {
        assert!(rem.is_none() && !guard.is_measurement_due(t_now));
    } else if gen1 == gen0 {
        assert!(rem.is_none());
        assert!(
            guard.is_measurement_due(t_now)
                == (t_now.saturating_sub(t_req) >= CALIBRATED_GUARD_RETRY_US)
        );
    } else {
        let elapsed = t_now.saturating_sub(t_req);
        if elapsed >= CALIBRATED_GUARD_HARD_EXPIRY_US {
            assert!(rem.is_none() && guard.is_measurement_due(t_now));
        } else {
            assert!(rem == Some(CALIBRATED_GUARD_HARD_EXPIRY_US - elapsed));
            assert!(guard.is_measurement_due(t_now) == (elapsed >= CALIBRATED_GUARD_REFRESH_US));
        }
    }

    kani::cover!(decoded.is_some(), "valid 19-word retention payload decoded");
    kani::cover!(
        idle && gen1 != gen0 && t_now.saturating_sub(t_req) < CALIBRATED_GUARD_HARD_EXPIRY_US,
        "staged RC guard promoted on generation advance"
    );
}

/// Proof #17 (HYP-03): Unclamped RC accuracy (`> 500 ppm -> MainXtalDivided`),
/// `RtcClockRetention` (`RtcStorable`) roundtrip, and `BleCompanionController` idle policy.
fn assert_sleep_clock_plan(
    plan: SleepClockPlan,
    has_xtal: bool,
    probe: XtalProbeOutcome,
    raw_rc_ppm: u16,
    hf_fallback: bool,
) {
    assert!(plan.ble_sca_ppm >= MIN_SLEEP_CLOCK_PPM && plan.ble_sca_ppm <= MAX_SLEEP_CLOCK_PPM);
    if has_xtal && probe == XtalProbeOutcome::Oscillating {
        assert!(
            plan.uses_ext_xtal32k && plan.rtc_slow_clock == RtcSlowClockChoice::ExternalXtal32k
        );
        assert!(!plan.needs_rc_calibration);
        assert!(matches!(
            plan.ble_sleep_clock,
            BleSleepClockChoice::ExternalXtal32k { .. }
        ));
        return;
    }

    assert!(!plan.uses_ext_xtal32k && plan.rtc_slow_clock == RtcSlowClockChoice::InternalRc);
    assert!(plan.needs_rc_calibration);
    let expected_rc = if raw_rc_ppm == 0 {
        MAX_SLEEP_CLOCK_PPM
    } else {
        raw_rc_ppm
    };
    assert!(plan.accuracy_ppm == expected_rc);
    let expected_ble = if hf_fallback || expected_rc > MAX_SLEEP_CLOCK_PPM {
        BleSleepClockChoice::MainXtalDivided
    } else {
        BleSleepClockChoice::InternalRc {
            accuracy_ppm: expected_rc,
        }
    };
    assert!(plan.ble_sleep_clock == expected_ble);
}

#[kani::proof]
fn proof_ble_sleep_clock_unclamped_rc_retention_and_idle_policy() {
    let raw_rc_ppm: u16 = kani::any();
    let xtal_ppm: u16 = kani::any();
    let hf_fallback: bool = kani::any();
    let has_xtal: bool = kani::any();
    let probe_sel: u8 = kani::any();
    let probe = match probe_sel % 3 {
        0 => XtalProbeOutcome::Skipped,
        1 => XtalProbeOutcome::Oscillating,
        _ => XtalProbeOutcome::TimedOut,
    };

    let clocks = BoardClocks {
        lfclk: if has_xtal {
            LowFreqClockDiscovery::ProbeExternalXtal32k {
                xtal_accuracy_ppm: xtal_ppm,
                rc_accuracy_ppm: raw_rc_ppm,
            }
        } else {
            LowFreqClockDiscovery::InternalRcOnly {
                accuracy_ppm: raw_rc_ppm,
            }
        },
        hf_xtal_ble_lp_fallback: hf_fallback,
    };

    let plan = plan_sleep_clocks(clocks, probe);
    assert_sleep_clock_plan(plan, has_xtal, probe, raw_rc_ppm, hf_fallback);

    // RtcClockRetention roundtrip through RtcAllocator + RtcSlotHandle.
    let mut bank = [0u32; RTC_CLOCK_RETENTION_WORDS];
    let mut alloc = RtcAllocator::for_bank(&bank);
    let Ok(slot) = alloc.carve::<RtcClockRetention>() else {
        panic!("clock slot must fit");
    };
    let period: u32 = kani::any();
    let ret = RtcClockRetention::new(plan, Some(period));
    assert!(slot.stash(&mut bank, &ret).is_ok());
    let Ok(restored) = slot.restore(&bank) else {
        panic!("valid clock retention must restore");
    };
    assert!(restored.plan.uses_ext_xtal32k == plan.uses_ext_xtal32k);
    assert!(restored.plan.ble_sleep_clock == plan.ble_sleep_clock);
    assert!(restored.plan.ble_sca_ppm == plan.ble_sca_ppm);
    if plan.uses_ext_xtal32k || period == 0 {
        assert!(restored.last_rc_period_q19.is_none());
    } else {
        assert!(restored.last_rc_period_q19 == Some(period));
    }

    // BleIdlePolicy & BleCompanionController transitions.
    let timeout_ms: u32 = kani::any();
    let now_ms: u64 = kani::any();
    let elapsed_ms: u64 = kani::any();
    kani::assume(timeout_ms > 0 && timeout_ms <= 600_000);
    kani::assume(elapsed_ms <= 1_000_000 && now_ms <= u64::MAX - elapsed_ms);
    let policy = BleIdlePolicy::for_ble_clock(plan.ble_sleep_clock, timeout_ms);
    let mut ctrl = BleCompanionController::new(policy);
    assert!(ctrl.evaluate(now_ms) == BleIdleAction::None);
    ctrl.on_connect(now_ms);
    let act = ctrl.evaluate(now_ms + elapsed_ms);
    if plan.ble_sleep_clock == BleSleepClockChoice::MainXtalDivided
        && elapsed_ms >= u64::from(timeout_ms)
    {
        assert!(act == BleIdleAction::Disconnect);
    } else {
        assert!(act == BleIdleAction::None);
    }

    kani::cover!(
        !plan.uses_ext_xtal32k && !hf_fallback && raw_rc_ppm > MAX_SLEEP_CLOCK_PPM,
        "unclamped RC > 500 ppm forces MainXtalDivided"
    );
    kani::cover!(
        act == BleIdleAction::Disconnect,
        "MainXtalDivided disconnects after idle timeout"
    );
    kani::cover!(
        plan.uses_ext_xtal32k && act == BleIdleAction::None,
        "ExternalXtal32k stays connected"
    );
}
