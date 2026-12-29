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

/// Proof #10a: `RtcMarginEstimator` 19-word retention payload decode validation &
/// universal-index 608-bit bijection.
#[kani::proof]
#[kani::unwind(33)]
#[kani::solver(kissat)]
fn proof_rtc_margin_retention_bijection() {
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
        // Universal witness over all 19 words avoids 76-byte memcmp loop unrolling.
        let reenc = est.encode_retention_payload();
        let w: usize = kani::any();
        kani::assume(w < RTC_MARGIN_PAYLOAD_WORDS);
        assert!(reenc[w] == raw[w]);
    }

    kani::cover!(decoded.is_some(), "valid 19-word retention payload decoded");
    kani::cover!(
        decoded.is_none(),
        "corrupt 19-word retention payload rejected"
    );
}

/// Proof #10b: `RtcMarginEstimator` live Q19 `observe_at` ppm clamping, wraparound gap reset,
/// retention roundtrip, and `CalibratedGuardState` generation fencing.
#[kani::proof]
#[kani::unwind(33)]
#[kani::solver(kissat)]
fn proof_rtc_margin_live_observe_and_calibrated_guard() {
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

    // CalibratedGuardState generation-fenced staging, refresh, hard expiry, and retry.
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

/// Proof #34 (HYP-11): Zero-libcall restoring-division (`div_rem_u64_restoring`, `div_rem_u64`,
/// `div_ceil_u64`, `div_ceil_bounded_u16_by_u32`) checked against independent multiplication
/// inequalities (zero `u64 /` in oracle).
#[kani::proof]
#[kani::unwind(18)]
fn proof_math_restoring_div_exact() {
    use crate::math::{
        div_ceil_bounded_u16, div_ceil_bounded_u16_by_u32, div_ceil_u64, div_rem_u64,
        div_rem_u64_restoring,
    };

    // 1. Direct proof of pure shift-and-subtract `div_rem_u64_restoring` (exhaustive 8-bit domain).
    let n8: u8 = kani::any();
    let d8: u8 = kani::any();
    let rqr = div_rem_u64_restoring(u64::from(n8), u64::from(d8));
    if d8 == 0 {
        assert!(rqr.is_none());
    } else {
        let Some((rq, rr)) = rqr else {
            panic!("non-zero restoring denom must return Some");
        };
        assert!((rr as u16) < u16::from(d8));
        assert!((rq as u16) * u16::from(d8) + (rr as u16) == u16::from(n8));
    }

    // 2. Bounded 16-step ceiling division (`div_ceil_bounded_u16_by_u32`, exhaustive 8-bit domain).
    let bn: u8 = kani::any();
    let bd: u8 = kani::any();
    let max_q: u8 = kani::any();
    let bq = div_ceil_bounded_u16_by_u32(u64::from(bn), u32::from(bd), u16::from(max_q));
    let d16 = u16::from(bd);
    let n16 = u16::from(bn);
    if bd == 0 || n16 > d16 * u16::from(max_q) {
        assert!(bq.is_none());
    } else {
        let Some(q16) = bq else {
            panic!("in-range bounded ceil div must return Some");
        };
        assert!(q16 <= u16::from(max_q) && q16 * d16 >= n16);
        if q16 > 0 {
            assert!((q16 - 1) * d16 < n16);
        }
    }

    // 3. Full 64-bit `u64::MAX` & `> u32::MAX` boundary checks (including `div_ceil_bounded_u16`).
    assert!(div_rem_u64(u64::MAX, u64::MAX) == Some((1, 0)));
    assert!(div_ceil_u64(u64::MAX, 1u64 << 63) == Some(2));
    assert!(div_rem_u64_restoring((1u64 << 33) + 7, 1u64 << 32) == Some((2, 7)));
    assert!(div_ceil_bounded_u16(u64::from(bn), u64::from(bd), u16::from(max_q)) == bq);
    assert!(div_ceil_bounded_u16(u64::MAX, 1u64 << 50, 10).is_none());
    assert!(div_ceil_bounded_u16(u64::MAX, 1u64 << 62, 4) == Some(4));

    kani::cover!(d8 == 0, "div_rem_u64_restoring zero denom");
    kani::cover!(
        d8 > 0 && n8 > d8,
        "div_rem_u64_restoring non-trivial quotient"
    );
    kani::cover!(
        bq.is_some() && bn > 0,
        "div_ceil_bounded_u16_by_u32 in-range"
    );
    kani::cover!(
        bd > 0 && bq.is_none(),
        "div_ceil_bounded_u16_by_u32 overflow"
    );
}

/// Proof #35 (HYP-11): Zero-libcall `mul_div_floor_u64_by_u32` & `mul_div_ceil_u64_by_u32`
/// checked against independent 16-bit multiplication inequalities.
#[kani::proof]
#[kani::unwind(8)]
fn proof_math_mul_div_exact() {
    use crate::math::{mul_div_ceil_u64_by_u32, mul_div_floor_u64_by_u32};

    let a4: u8 = kani::any::<u8>() & 0x0F;
    let mul4: u8 = kani::any::<u8>() & 0x0F;
    let den4: u8 = kani::any::<u8>() & 0x0F;
    let a = u64::from(a4);
    let mul = u32::from(mul4);
    let den = u32::from(den4);

    if den4 == 0 {
        assert!(mul_div_floor_u64_by_u32(a, mul, 0).is_none());
        assert!(mul_div_ceil_u64_by_u32(a, mul, 0).is_none());
    } else {
        let Some(mf) = mul_div_floor_u64_by_u32(a, mul, den) else {
            panic!("non-zero denom must return Some");
        };
        let Some(mc) = mul_div_ceil_u64_by_u32(a, mul, den) else {
            panic!("non-zero denom must return Some");
        };
        let prod = u16::from(a4) * u16::from(mul4);
        let d16 = u16::from(den4);
        assert!((mf as u16) * d16 <= prod && ((mf as u16) + 1) * d16 > prod);
        assert!((mc as u16) * d16 >= prod);
        if mc > 0 {
            assert!(((mc as u16) - 1) * d16 < prod);
        }
    }

    kani::cover!(den4 == 0, "mul_div zero denom");
    kani::cover!(den4 > 0 && a4 > den4, "mul_div split-quotient path (a > d)");
    kani::cover!(
        den4 > 0 && a4 < den4 && mul4 > 0,
        "mul_div fast path (a < d)"
    );
}

/// Proof #36 (HYP-11): `pairwise_guard_ms` monotonicity and exact `max_coasting_horizon_ms`
/// tightness (`guard(h) <= max_guard < guard(h + 1)`).
#[kani::proof]
#[kani::unwind(6)]
fn proof_hyp11_pairwise_guard_and_horizon() {
    use crate::rtc_margin::{max_coasting_horizon_ms, pairwise_guard_ms};

    let lp: u32 = 5_000;
    let pp: u32 = 5_000;
    let jf: u32 = u32::from(kani::any::<u8>() & 0x07);
    let mg: u64 = u64::from(kani::any::<u8>() & 0x0F);

    let horizon = max_coasting_horizon_ms(lp, pp, jf, mg);
    if u64::from(jf) <= mg {
        assert!(pairwise_guard_ms(horizon, lp, pp, jf) <= mg);
        assert!(pairwise_guard_ms(horizon + 1, lp, pp, jf) > mg);
    } else {
        assert!(horizon == 0);
    }

    kani::cover!(
        u64::from(jf) <= mg && horizon > 0,
        "tight non-zero coasting horizon"
    );
    kani::cover!(u64::from(jf) > mg, "jitter floor exceeds max guard");
}

/// Proof #37 (HYP-11): Exact `O(1)` `RetainedSlotSchedule::advance_missed_slots` monotonic
/// multi-miss slot advance, bounded guard window (`<= max_guard_ms`), minimality, completeness
/// on `Err(GuardBudgetExceeded)`, and divider-free independent multiplication-inequality oracles.
#[kani::proof]
#[kani::unwind(6)]
#[kani::solver(kissat)]
fn proof_hyp11_multi_miss_slot_advance() {
    use crate::clocks::ClockQualityTier;
    use crate::handoff::Clock;
    use crate::math::PPM_SCALE;
    use crate::rtc_margin::{PhaseSource, RetainedSlotSchedule, ScheduleExpired};

    let tier_raw: u8 = kani::any::<u8>() & 0x03;
    let Some(clock_tier) = ClockQualityTier::from_raw(tier_raw) else {
        panic!("0..=3 must decode ClockQualityTier");
    };
    let period_ms: u32 = 16;
    let phase_ms: u8 = kani::any::<u8>() & 0x3F;
    let last_sync_ms: u8 = kani::any::<u8>() & 0x3F;
    let now_ms: u8 = kani::any::<u8>() & 0x7F;
    let jitter_ms: u8 = kani::any::<u8>() & 0x07;
    let max_guard_ms: u8 = kani::any::<u8>() & 0x1F;

    let local_ppm: u32 = 70_000;
    let peer_ppm: u32 = 70_000;
    let sum_ppm: u64 = u64::from(local_ppm + peer_ppm);
    let scale: u64 = u64::from(PPM_SCALE);

    // Zero-period schedule MUST fail closed with InvalidSchedule.
    let zero_period = RetainedSlotSchedule {
        epoch_id: 7,
        phase_ms: u64::from(phase_ms),
        period_ms: 0,
        last_sync_ms: u64::from(last_sync_ms),
        local_ppm,
        peer_ppm,
        jitter_floor_ms: u32::from(jitter_ms),
        clock_tier: ClockQualityTier::CalibratedRc,
        phase_source: PhaseSource::AuthoritativeAnchor,
    };
    assert!(
        zero_period.advance_missed_slots(u64::from(now_ms), u64::from(max_guard_ms))
            == Err(ScheduleExpired::InvalidSchedule)
    );

    let sched = RetainedSlotSchedule {
        epoch_id: 7,
        phase_ms: u64::from(phase_ms),
        period_ms,
        last_sync_ms: u64::from(last_sync_ms),
        local_ppm,
        peer_ppm,
        jitter_floor_ms: u32::from(jitter_ms),
        clock_tier,
        phase_source: PhaseSource::AuthoritativeAnchor,
    };

    // Clock::Unknown and epoch mismatch MUST always fail closed.
    assert!(
        sched.next_usable_slot_from_clock(Clock::Unknown, u64::from(max_guard_ms))
            == Err(ScheduleExpired::ClockContinuityLost)
    );
    assert!(
        sched.next_usable_slot_from_clock(
            Clock::Sample {
                epoch: 8,
                ms: u64::from(now_ms)
            },
            u64::from(max_guard_ms)
        ) == Err(ScheduleExpired::ClockContinuityLost)
    );

    let res = sched.advance_missed_slots(u64::from(now_ms), u64::from(max_guard_ms));
    match res {
        Ok(win) => {
            assert!(clock_tier.is_known() && now_ms >= last_sync_ms);
            assert!(win.open_rx_at_ms >= u64::from(now_ms));
            assert!(win.open_rx_at_ms <= win.expected_center_ms);
            assert!(win.expected_center_ms <= win.close_rx_at_ms);
            assert!(win.guard_ms <= u64::from(max_guard_ms));
            assert!(win.close_rx_at_ms - win.open_rx_at_ms == 2 * win.guard_ms);
            assert!(
                win.expected_center_ms
                    == u64::from(phase_ms) + win.slots_advanced * u64::from(period_ms)
            );
            // Independent divider-free minimality oracle: `k - 1` MUST NOT be usable.
            // `prev_center < now + jitter + ceil(prev_e * S / M)` iff
            // `prev_center < now + jitter` OR `prev_e * S > (prev_center - now - jitter) * M`.
            if win.slots_advanced > 0 {
                let prev_center =
                    u64::from(phase_ms) + (win.slots_advanced - 1) * u64::from(period_ms);
                let prev_e = prev_center.saturating_sub(u64::from(last_sync_ms));
                let floor_edge = u64::from(now_ms) + u64::from(jitter_ms);
                let prev_unusable = prev_center < floor_edge
                    || prev_e * sum_ppm > (prev_center - floor_edge) * scale;
                assert!(prev_unusable);
            }
        }
        Err(ScheduleExpired::InvalidSchedule) => {
            assert!(!clock_tier.is_known());
        }
        Err(ScheduleExpired::ClockContinuityLost) => {
            assert!(now_ms < last_sync_ms);
        }
        Err(ScheduleExpired::GuardBudgetExceeded) => {
            assert!(clock_tier.is_known() && now_ms >= last_sync_ms);
            // Independent divider-free completeness oracle: NO candidate slot `probe_k` in `0..=15`
            // can be both usable (`probe_center >= now + guard`) AND within `max_guard_ms`.
            let probe_k: u64 = u64::from(kani::any::<u8>() & 0x0F);
            let probe_center = u64::from(phase_ms) + probe_k * u64::from(period_ms);
            let probe_e = probe_center.saturating_sub(u64::from(last_sync_ms));
            let floor_edge = u64::from(now_ms) + u64::from(jitter_ms);
            let probe_usable = probe_center >= floor_edge
                && probe_e * sum_ppm <= (probe_center - floor_edge) * scale;
            let probe_within_cap = max_guard_ms >= jitter_ms
                && probe_e * sum_ppm <= u64::from(max_guard_ms - jitter_ms) * scale;
            assert!(!(probe_usable && probe_within_cap));
        }
        Err(ScheduleExpired::TimestampOverflow) => {}
    }

    kani::cover!(
        matches!(res, Ok(w) if w.slots_advanced >= 2),
        "multi-miss deep-sleep slot advance (>= 2 slots)"
    );
    kani::cover!(
        res == Err(ScheduleExpired::GuardBudgetExceeded),
        "fail-closed when drift exceeds max_guard_ms"
    );
    kani::cover!(
        res == Err(ScheduleExpired::InvalidSchedule),
        "fail-closed on Unknown tier or zero period"
    );
}

/// Proof #38 (HYP-11): Full `u64::MAX` timestamp-overflow fail-closed safety and
/// `sum_ppm >= PPM_SCALE` degenerate-drift boundaries in `advance_missed_slots`.
#[kani::proof]
#[kani::unwind(66)]
#[kani::solver(kissat)]
fn proof_hyp11_slot_advance_u64_overflow_and_high_ppm() {
    use crate::clocks::ClockQualityTier;
    use crate::rtc_margin::{PhaseSource, RetainedSlotSchedule, ScheduleExpired};

    // 1. Full u64 timestamp-overflow fail-closed check near u64::MAX (zero panics).
    let delta: u8 = kani::any();
    let near_max = RetainedSlotSchedule {
        epoch_id: 7,
        phase_ms: u64::MAX - u64::from(delta),
        period_ms: 100,
        last_sync_ms: 0,
        local_ppm: 70_000,
        peer_ppm: 70_000,
        jitter_floor_ms: 5,
        clock_tier: ClockQualityTier::UncalibratedRc,
        phase_source: PhaseSource::AuthoritativeAnchor,
    };
    assert!(
        near_max.advance_missed_slots(u64::MAX - u64::from(delta), u64::MAX)
            == Err(ScheduleExpired::TimestampOverflow)
    );

    // 2. Degenerate `sum_ppm >= PPM_SCALE` boundaries.
    let s_eq = RetainedSlotSchedule {
        epoch_id: 1,
        phase_ms: 100,
        period_ms: 50,
        last_sync_ms: 100,
        local_ppm: 500_000,
        peer_ppm: 500_000,
        jitter_floor_ms: 0,
        clock_tier: ClockQualityTier::UncalibratedRc,
        phase_source: PhaseSource::AuthoritativeAnchor,
    };
    let Ok(w_eq) = s_eq.advance_missed_slots(100, 10) else {
        panic!("sum_ppm == PPM_SCALE at exact sync with 0 jitter must succeed");
    };
    assert!(w_eq.open_rx_at_ms == 100 && w_eq.guard_ms == 0);
    assert!(s_eq.advance_missed_slots(101, 100) == Err(ScheduleExpired::GuardBudgetExceeded));

    let s_gt = RetainedSlotSchedule {
        local_ppm: 600_000,
        peer_ppm: 600_000,
        ..s_eq
    };
    let Ok(w_gt) = s_gt.advance_missed_slots(100, 10) else {
        panic!("sum_ppm > PPM_SCALE at exact phase == last_sync with 0 jitter must succeed");
    };
    assert!(w_gt.open_rx_at_ms == 100 && w_gt.guard_ms == 0);
    let s_gt_misaligned = RetainedSlotSchedule {
        phase_ms: 101,
        ..s_gt
    };
    assert!(
        s_gt_misaligned.advance_missed_slots(100, 100) == Err(ScheduleExpired::GuardBudgetExceeded)
    );

    kani::cover!(delta > 0, "u64::MAX overflow fail-closed");
}

/// Proof #37 (HYP-11): `ClockQualityTier` dominance, `RetainedSlotSchedule` `RtcStorable`
/// roundtrip, and `resync_from_peer_sample` lower-tier non-mutation & bounded `PeerCoasting`.
#[kani::proof]
#[kani::unwind(18)]
#[kani::solver(kissat)]
fn proof_hyp11_slot_schedule_retention_and_peer_pull() {
    use crate::clocks::ClockQualityTier;
    use crate::rtc_margin::{
        PhasePullOutcome, PhaseSource, RetainedSlotSchedule, RTC_SLOT_SCHEDULE_RETENTION_WORDS,
    };

    assert!(ClockQualityTier::Xtal32k.dominates(ClockQualityTier::CalibratedRc));
    assert!(ClockQualityTier::CalibratedRc.dominates(ClockQualityTier::UncalibratedRc));
    assert!(ClockQualityTier::UncalibratedRc.dominates(ClockQualityTier::Unknown));
    assert!(ClockQualityTier::Xtal32k.default_ppm() < ClockQualityTier::CalibratedRc.default_ppm());
    assert!(
        ClockQualityTier::CalibratedRc.default_ppm()
            < ClockQualityTier::UncalibratedRc.default_ppm()
    );

    let tier_raw: u8 = kani::any();
    let peer_tier_raw: u8 = kani::any();
    kani::assume(tier_raw <= 3 && peer_tier_raw <= 3);
    let Some(clock_tier) = ClockQualityTier::from_raw(tier_raw) else {
        panic!("0..=3 must decode ClockQualityTier");
    };
    let Some(peer_tier) = ClockQualityTier::from_raw(peer_tier_raw) else {
        panic!("0..=3 must decode peer tier");
    };

    let period_ms: u16 = kani::any();
    let phase_ms: u16 = kani::any();
    let last_sync_ms: u16 = kani::any();
    let rx_done_ms: u16 = kani::any();
    let toa_ms: u8 = kani::any();
    let subslot_ms: u8 = kani::any();
    let max_step_ms: u8 = kani::any();

    let sched = RetainedSlotSchedule {
        epoch_id: 3,
        phase_ms: u64::from(phase_ms),
        period_ms: u32::from(period_ms),
        last_sync_ms: u64::from(last_sync_ms),
        local_ppm: clock_tier.default_ppm(),
        peer_ppm: 5_000,
        jitter_floor_ms: 5,
        clock_tier,
        phase_source: PhaseSource::AuthoritativeAnchor,
    };

    // RtcStorable roundtrip through RtcAllocator + RtcSlotHandle.
    if period_ms > 0 {
        let mut bank = [0u32; RTC_SLOT_SCHEDULE_RETENTION_WORDS];
        let mut alloc = RtcAllocator::for_bank(&bank);
        let Ok(slot) = alloc.carve::<RetainedSlotSchedule>() else {
            panic!("slot schedule must fit in RTC bank");
        };
        assert!(slot.stash(&mut bank, &sched).is_ok());
        let Ok(restored) = slot.restore(&bank) else {
            panic!("stashed RetainedSlotSchedule must restore");
        };
        assert!(restored == sched);
    }

    let mut pull_sched = sched;
    let pull_out = pull_sched.resync_from_peer_sample(
        u64::from(rx_done_ms),
        u32::from(toa_ms),
        u32::from(subslot_ms),
        peer_tier,
        u32::from(max_step_ms),
    );

    if period_ms == 0 || !clock_tier.is_known() || !peer_tier.is_known() || peer_tier < clock_tier {
        assert!(pull_out == PhasePullOutcome::IgnoredLowerTier);
        assert!(pull_sched == sched);
    } else {
        let PhasePullOutcome::Applied {
            applied_step_ms,
            source,
        } = pull_out
        else {
            panic!("eligible peer tier must apply pull");
        };
        assert!(source == PhaseSource::PeerCoasting);
        assert!(pull_sched.phase_source == PhaseSource::PeerCoasting);
        assert!(pull_sched.last_sync_ms == sched.last_sync_ms);
        assert!(applied_step_ms >= -i64::from(max_step_ms));
        assert!(applied_step_ms <= i64::from(max_step_ms));
    }

    kani::cover!(
        pull_out == PhasePullOutcome::IgnoredLowerTier && clock_tier == ClockQualityTier::Xtal32k,
        "Xtal32k ignores lower-tier peer pull"
    );
    kani::cover!(
        matches!(pull_out, PhasePullOutcome::Applied { .. }) && peer_tier.dominates(clock_tier),
        "higher-tier peer pulls lower-tier schedule into PeerCoasting"
    );
    kani::cover!(
        matches!(pull_out, PhasePullOutcome::Applied { .. }) && peer_tier == clock_tier,
        "equal-tier peer averages phase into PeerCoasting"
    );
}
