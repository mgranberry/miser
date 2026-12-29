use super::fixture::*;
use super::*;
use crate::clocks::{
    plan_sleep_clocks, BoardClocks, LowFreqClockDiscovery, RtcClockRetention, XtalProbeOutcome,
};
use crate::rtc_margin::{Confidence, Coverage, RtcMarginEstimator, RtcPolicy};

fn ctx() -> DeepSleepWakeContext {
    DeepSleepWakeContext::wakeable(5, true, true, false)
}

fn sample() -> Pair {
    let mut pair = Pair::default();
    pair.0.value.0 = 19;
    pair.1.value.0 = 73;
    pair
}

fn image() -> [u32; 16] {
    let mut bank = [0; 16];
    bank::stage(&sample(), &mut bank, START).unwrap();
    bank::publish(&mut bank).unwrap();
    bank
}

fn assert_lost(bank: &mut [u32; 16]) {
    let mut pair = sample();
    let mut lock = SleepLock::new();
    let mut ready = Ready::boot(&mut lock, &mut pair, bank, Boot::DeepSleep(START)).unwrap();
    let owners = ready.owners();
    assert_eq!((owners.0.value.0, owners.1.value.0), (u32::MAX, u32::MAX));
    assert_eq!((owners.0.elapsed, owners.1.elapsed), (None, None));
    assert_eq!(bank[0], 0);
}

#[test]
fn no_partial_recovery_on_any_single_bit_error_or_mixed_generation() {
    let original = image();
    for bit in 0..512 {
        let mut corrupt = original;
        corrupt[bit / 32] ^= 1 << (bit % 32);
        assert_lost(&mut corrupt);
    }
    let mut next = original;
    let mut pair = sample();
    pair.1.value.0 = 88;
    bank::stage(&pair, &mut next, START).unwrap();
    bank::publish(&mut next).unwrap();
    assert_eq!((next[8], next[12]), (2, 2));
    next[12..].copy_from_slice(&original[12..]);
    assert_lost(&mut next);
}

struct Cut {
    words: [u32; 16],
    remaining: usize,
}
impl RtcWordBank for Cut {
    fn len_words(&self) -> usize {
        16
    }
    fn read_word(&self, i: usize) -> u32 {
        self.words[i]
    }
    fn write_word(&mut self, i: usize, value: u32) {
        if self.remaining > 0 {
            self.words[i] = value;
            self.remaining -= 1;
        }
    }
}

#[test]
fn every_write_prefix_from_consumed_bank_is_unpublished() {
    let mut consumed = image();
    let mut pair = Pair::default();
    let mut lock = SleepLock::new();
    let _ready = Ready::boot(&mut lock, &mut pair, &mut consumed, Boot::DeepSleep(START)).unwrap();
    pair.1.value.0 = 99;
    // 7 prefix writes, 2 x (invalidate, payload, checksum, header, stamp), CRC, publish.
    for remaining in 0..=19 {
        let mut cut = Cut {
            words: consumed,
            remaining,
        };
        let result = bank::stage(&pair, &mut cut, START).and_then(|()| bank::publish(&mut cut));
        if remaining < 19 {
            assert!(result.is_err());
            assert_lost(&mut cut.words);
        } else {
            result.unwrap();
            assert_eq!(cut.words[0], 0x31464f48);
            assert_eq!(cut.words[14], 99);
        }
    }
}

#[test]
fn failed_consumption_or_blocked_recovery_never_returns_ready() {
    let mut pair = sample();
    let mut cut = Cut {
        words: image(),
        remaining: 0,
    };
    let mut lock = SleepLock::new();
    assert_eq!(
        Ready::boot(&mut lock, &mut pair, &mut cut, Boot::DeepSleep(START)).err(),
        Some(Error::Storage(RetentionError::EmptyOrTorn))
    );
    assert_eq!(pair.0.elapsed, None);
    pair.1.blocked = true;
    let mut lock = SleepLock::new();
    assert_eq!(
        Ready::boot(&mut lock, &mut pair, &mut cut.words, Boot::DeepSleep(START)).err(),
        Some(Error::RecoveryBlocked)
    );
    assert_lost(&mut cut.words);
}

#[test]
fn clock_discontinuity_preserves_records_without_credit() {
    for wake in [
        Clock::Unknown,
        Clock::Sample { epoch: 7, ms: 100 },
        Clock::Sample {
            epoch: 8,
            ms: u64::MAX,
        },
    ] {
        let mut bank = image();
        let mut pair = Pair::default();
        let mut lock = SleepLock::new();
        let mut ready =
            Ready::boot(&mut lock, &mut pair, &mut bank, Boot::DeepSleep(wake)).unwrap();
        let owners = ready.owners();
        assert_eq!((owners.0.value.0, owners.1.value.0), (19, 73));
        assert_eq!((owners.0.elapsed, owners.1.elapsed), (None, None));
        assert_lost(&mut bank);
    }
}

#[test]
fn refusal_abort_and_retry_preserve_live_state() {
    let mut pair = Pair::default();
    let mut bank = image();
    let mut lock = SleepLock::new();
    let mut ready = Ready::boot(&mut lock, &mut pair, &mut bank, Boot::DeepSleep(START)).unwrap();
    let plan = SleepPinPlan::empty();
    ready.owners().1.busy = true;
    let timer = NonZeroU64::new(301);
    assert_eq!(
        ready
            .prepare(&plan, ctx(), IdleAuditReport::default(), timer, START)
            .err(),
        Some(Error::Busy)
    );
    ready.owners().1.busy = false;
    assert_eq!(
        ready
            .prepare(&plan, ctx(), IdleAuditReport::default(), None, START)
            .err(),
        Some(Error::InvalidPlan)
    );
    let prepared = ready
        .prepare(&plan, ctx(), IdleAuditReport::default(), timer, START)
        .unwrap();
    assert_eq!(prepared.wake_after_ms(), Some(301));
    prepared.abort();
    assert_eq!(ready.owners().1.value.0, 73);
    assert_lost(&mut bank);
}

#[test]
#[should_panic(expected = "explicitly enter or abort")]
fn abandoned_prepare_trips_guard() {
    let mut owners = sample();
    let mut bank = image();
    let mut lock = SleepLock::new();
    let mut ready = Ready::boot(&mut lock, &mut owners, &mut bank, Boot::DeepSleep(START)).unwrap();
    drop(
        ready
            .prepare(
                &SleepPinPlan::empty(),
                ctx(),
                IdleAuditReport::default(),
                NonZeroU64::new(1),
                START,
            )
            .unwrap(),
    );
}

#[test]
fn duplicate_tags_and_short_arena_are_rejected_before_writing() {
    let mut bank = [23; 16];
    assert_eq!(
        bank::stage(
            &(Owner::<16>::default(), Owner::<16>::default()),
            &mut bank,
            START
        ),
        Err(Error::Storage(RetentionError::InvalidTag))
    );
    assert_eq!(bank, [23; 16]);
    let mut short = [23; 15];
    assert_eq!(
        bank::stage(&sample(), &mut short, START),
        Err(Error::Storage(RetentionError::BankTooSmall))
    );
    assert_eq!(short, [23; 15]);
}

#[test]
fn clock_and_estimator_share_one_checkpoint_and_consent_to_shutdown() {
    let plan = plan_sleep_clocks(
        BoardClocks {
            lfclk: LowFreqClockDiscovery::InternalRcOnly { accuracy_ppm: 500 },
            hf_xtal_ble_lp_fallback: false,
        },
        XtalProbeOutcome::Skipped,
    );
    let policy = RtcPolicy {
        coverage: Coverage::P99,
        confidence: Confidence::C95,
    };
    let mut owners = (
        RtcClockRetention::new(plan, Some(41)),
        RtcMarginEstimator::new(policy),
    );
    owners.1.observe(10000, 10001);
    let mut bank = [0; 35];
    bank::stage(&owners, &mut bank, START).unwrap();
    bank::publish(&mut bank).unwrap();
    owners.0.last_rc_period_q19 = None;
    owners.1.reset();
    let mut lock = SleepLock::new();
    let mut ready = Ready::boot(
        &mut lock,
        &mut owners,
        &mut bank,
        Boot::DeepSleep(Clock::Unknown),
    )
    .unwrap();
    assert_eq!(ready.owners().0.last_rc_period_q19, Some(41));
    assert_eq!(ready.owners().1.estimate().samples, 1);
    let mut pins = SleepPinPlan::empty();
    pins.power_latch = crate::sleep_plan::PowerLatchMode::HoldPin {
        enable_pin: 1,
        button_pin: None,
    };
    let mut ctx = DeepSleepWakeContext::wakeable(5, false, false, false);
    ctx.allow_power_latch_shutdown = true;
    ready
        .prepare_shutdown(&pins, ctx, IdleAuditReport::default())
        .unwrap()
        .abort();
}

#[test]
fn stateless_ready_enforces_admission_and_publishes_without_bank() {
    let mut lock = SleepLock::new();
    let mut ready = Ready::boot_stateless(&mut lock);
    let plan = SleepPinPlan::empty();
    let timer = NonZeroU64::new(500);

    // Invalid plan combinations rejected before admit.
    let mut bad_ctx = ctx();
    bad_ctx.allow_power_latch_shutdown = true;
    assert_eq!(
        ready
            .prepare(&plan, bad_ctx, IdleAuditReport::default(), timer)
            .err(),
        Some(Error::InvalidPlan)
    );
    assert_eq!(
        ready
            .prepare(&plan, ctx(), IdleAuditReport::default(), None)
            .err(),
        Some(Error::InvalidPlan)
    );

    // Dirty idle audit rejected.
    let leak = IdleAuditReport::with_raw_detail(crate::dormant::IdleLeakFlags(1), 7);
    assert_eq!(
        ready.prepare(&plan, ctx(), leak, timer).err(),
        Some(Error::IdleLeak(leak))
    );

    // Unwakeable context is denied by DeepSleepPermit::try_new.
    assert!(matches!(
        ready.prepare(
            &plan,
            DeepSleepWakeContext::wakeable(0, false, false, false),
            IdleAuditReport::default(),
            None
        ),
        Err(Error::Denied(_))
    ));
    assert!(matches!(
        ready.prepare_shutdown(
            &plan,
            DeepSleepWakeContext::wakeable(0, false, false, false),
            IdleAuditReport::default()
        ),
        Err(Error::Denied(_))
    ));

    // Valid stateless deep sleep publishes cleanly with bank == None.
    let prepared = ready
        .prepare(&plan, ctx(), IdleAuditReport::default(), timer)
        .unwrap();
    assert_eq!(prepared.wake_after_ms(), Some(500));
    assert_eq!(prepared.publish(), Ok(()));

    // Shutdown rejects armed timer and power-latch without consent, succeeds when valid.
    assert_eq!(
        ready
            .prepare_shutdown(&plan, ctx(), IdleAuditReport::default())
            .err(),
        Some(Error::InvalidPlan)
    );
    let mut latch_plan = SleepPinPlan::empty();
    latch_plan.power_latch = crate::sleep_plan::PowerLatchMode::HoldPin {
        enable_pin: 1,
        button_pin: None,
    };
    let mut shut_ctx = DeepSleepWakeContext::wakeable(1, false, false, false);
    assert_eq!(
        ready
            .prepare_shutdown(&latch_plan, shut_ctx, IdleAuditReport::default())
            .err(),
        Some(Error::InvalidPlan)
    );
    shut_ctx.allow_power_latch_shutdown = true;
    ready
        .prepare_shutdown(&latch_plan, shut_ctx, IdleAuditReport::default())
        .unwrap()
        .abort();
}

#[cfg(all(feature = "power-model", not(target_os = "none")))]
#[test]
fn simulator_refusal_preserves_retry_and_success_requires_reboot() {
    let mut owners = Pair::default();
    let mut bank = image();
    let mut lock = SleepLock::new();
    let ready = Ready::boot(&mut lock, &mut owners, &mut bank, Boot::DeepSleep(START)).unwrap();
    let plan = SleepPinPlan::empty();
    let timer = NonZeroU64::new(500);
    let leak = IdleAuditReport::with_raw_detail(crate::dormant::IdleLeakFlags(1), 17);
    let (error, ready) = ready
        .simulate_sleep(&plan, ctx(), leak, timer, START)
        .unwrap_err();
    assert_eq!(error, Error::IdleLeak(leak));
    assert!(ready
        .simulate_sleep(&plan, ctx(), IdleAuditReport::default(), timer, START)
        .is_ok());
    let mut fresh = Pair::default();
    let mut lock = SleepLock::new();
    let mut rebooted = Ready::boot(
        &mut lock,
        &mut fresh,
        &mut bank,
        Boot::DeepSleep(Clock::Sample { epoch: 7, ms: 601 }),
    )
    .unwrap();
    assert_eq!(rebooted.owners().1.value.0, 73);
    assert_eq!(rebooted.owners().1.elapsed, Some(500));
    assert_lost(&mut bank);
}

// Deliberately provide no usable by-value decoder for this large record.
struct Stream(u32);
impl RtcStorable for Stream {
    const TAG: crate::retention::RtcBlockTag = crate::retention::RtcBlockTag(99);
    const VERSION: u8 = 1;
    const PAYLOAD_WORDS: usize = 66;
    fn payload_word(&self, i: usize) -> u32 {
        self.0 + i as u32
    }
    fn validate_words(read: impl Fn(usize) -> u32) -> Result<(), RetentionError> {
        if read(65) > 100 {
            return Err(RetentionError::InvalidPayload);
        }
        Ok(())
    }
    fn decode_from_words(_: impl Fn(usize) -> u32) -> Result<Self, RetentionError> {
        panic!("large record materialized")
    }
}
impl SleepObligation for Stream {
    type Record = Self;
    fn checkpoint(&self) -> Result<&Self, Error> {
        Ok(self)
    }
    fn recover(&mut self, state: Recovery<'_, Self>) -> Result<(), Error> {
        let Recovery::Retained { record, .. } = state else {
            return Err(Error::RecoveryBlocked);
        };
        assert_eq!(record.word(66), None);
        assert_eq!(record.word(usize::MAX), None);
        self.0 = record.word(65).unwrap();
        Ok(())
    }
}

#[test]
fn stream_large_payload_in_place_and_reject_invalid_data() {
    let mut bank = [0; 77];
    assert_eq!(
        bank::stage(&(Stream(36),), &mut bank, START),
        Err(Error::Storage(RetentionError::InvalidPayload))
    );
    assert_eq!(bank[0], 0);
    bank::stage(&(Stream(35),), &mut bank, START).unwrap();
    bank::publish(&mut bank).unwrap();
    let mut records = (Stream(0),);
    let mut lock = SleepLock::new();
    let mut ready =
        Ready::boot(&mut lock, &mut records, &mut bank, Boot::DeepSleep(START)).unwrap();
    assert_eq!(ready.owners().0 .0, 100);
}
