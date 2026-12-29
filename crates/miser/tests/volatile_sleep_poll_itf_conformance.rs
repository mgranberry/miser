//! Zero-wildcard Quint ITF conformance replay for `formal/quint/volatile_sleep_poll.qnt`
//! driving production `miser::handoff::{SleepHold, VolatileState, Ready, Boot, Recovery}`
//! over a composite owner (`DeadlineSlot` Hold + `DeadlineSlot` Opportunity + `WindowLease`).

#![forbid(unsafe_code)]

mod common;

use common::itf::{assert_all_actions_covered, ExpectStep, ItfTrace};
use core::num::NonZeroU64;
use miser::dormant::IdleAuditReport;
use miser::handoff::{
    Boot, Clock, Error, Ready, Recovery, SleepHold, SleepObligation, VolatileState,
};
use miser::lease::WindowLease;
use miser::retention::{RetentionError, RtcBlockTag, RtcStorable};
use miser::sleep_lock::{DeepSleepWakeContext, SleepLock};
use miser::sleep_plan::{PowerLatchMode, SleepPinPlan};
use miser::timer::DeadlineSlot;
use std::collections::BTreeSet;

const EXPECTED_VARS: &[&str] = &[
    "holdSlot",
    "oppSlot",
    "winLease",
    "shutdownConsent",
    "checkpointSaved",
    "recovered",
    "power",
    "polledHold",
    "reqAccept",
    "reqExpired",
    "pollAttempts",
    "lastAction",
];

const EXPECTED_ACTIONS: &[&str] = &[
    "ActInit",
    "ActArmHold",
    "ActCompleteHold",
    "ActArmOpp",
    "ActCompleteOpp",
    "ActOpenWindow",
    "ActCloseWindowBlocked",
    "ActCloseWindowOk",
    "ActSetConsent",
    "ActPollVolatile",
    "ActDenyWarmSleep",
    "ActEnterWarmSleep",
    "ActWakeWarmSleep",
    "ActDenyDeepSleep",
    "ActEnterDeepSleep",
    "ActWakeDeepSleep",
    "ActDenyShutdown",
    "ActEnterShutdown",
    "ActBootReset",
];

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
struct AppRecord {
    shutdown_consent: bool,
}

impl RtcStorable for AppRecord {
    const TAG: RtcBlockTag = RtcBlockTag(0x10);
    const VERSION: u8 = 1;
    const PAYLOAD_WORDS: usize = 1;

    fn payload_word(&self, index: usize) -> u32 {
        assert_eq!(index, 0);
        u32::from(self.shutdown_consent)
    }

    fn decode_from_words(read: impl Fn(usize) -> u32) -> Result<Self, RetentionError> {
        let w = read(0);
        if w > 1 {
            Err(RetentionError::InvalidPayload)
        } else {
            Ok(Self {
                shutdown_consent: w != 0,
            })
        }
    }
}

struct MockSink {
    accept: bool,
    attempts: usize,
}

impl MockSink {
    fn try_submit(&mut self) -> bool {
        self.attempts += 1;
        self.accept
    }
}

struct CompositeVolatile {
    hold: DeadlineSlot<u8>,
    opp: DeadlineSlot<u8>,
    win: WindowLease<u8, u32>,
    record: AppRecord,
    recovered_tag: &'static str,
    now_ms: u64,
}

impl CompositeVolatile {
    fn new() -> Self {
        Self {
            hold: DeadlineSlot::new(),
            opp: DeadlineSlot::new(),
            win: WindowLease::idle(),
            record: AppRecord::default(),
            recovered_tag: "RecClean",
            now_ms: 0,
        }
    }

    fn sleep_hold(&self) -> SleepHold {
        self.hold
            .sleep_hold()
            .join(self.opp.sleep_hold())
            .join(self.win.sleep_hold())
    }

    fn has_pending_retry(&self) -> bool {
        self.hold.is_retry_pending() || self.opp.is_retry_pending() || self.win.is_pending_reap()
    }

    fn reset_volatile(&mut self) {
        self.hold.cancel();
        self.opp.cancel();
        self.win.force_close_infallible(|_| {});
    }
}

impl VolatileState<MockSink> for CompositeVolatile {
    fn poll_volatile(&mut self, now_ms: u64, sink: &mut MockSink) -> SleepHold {
        let h = self.hold.poll_retry(now_ms, |_, _| sink.try_submit());
        let o = self.opp.poll_retry(now_ms, |_, _| sink.try_submit());
        let w = self
            .win
            .poll_reap(|l| if sink.try_submit() { Ok(()) } else { Err(l) });
        h.join(o).join(w)
    }
}

impl SleepObligation for CompositeVolatile {
    type Record = AppRecord;

    fn checkpoint(&self) -> Result<&Self::Record, Error> {
        if !self.sleep_hold().can_deep_sleep() {
            return Err(Error::Busy);
        }
        Ok(&self.record)
    }

    fn recover(&mut self, state: Recovery<'_, Self::Record>) -> Result<(), Error> {
        self.reset_volatile();
        match state {
            Recovery::Retained { record, .. } => {
                self.record = record.decode()?;
                self.recovered_tag = "RecRetained";
            }
            Recovery::Lost => {
                self.record = AppRecord::default();
                self.recovered_tag = "RecLost";
            }
        }
        Ok(())
    }

    fn allow_shutdown(&self) -> Result<(), Error> {
        if !self.sleep_hold().can_deep_sleep() {
            return Err(Error::Busy);
        }
        if !self.record.shutdown_consent {
            return Err(Error::LossForbidden);
        }
        Ok(())
    }
}

fn parse_sleep_hold(tag: &str) -> SleepHold {
    match tag {
        "ShIdle" => SleepHold::Idle,
        "ShDiscardable" => SleepHold::Discardable,
        "ShHoldWarmSram" => SleepHold::HoldWarmSram,
        other => panic!("unknown Quint SleepHold `{other}`"),
    }
}

#[test]
fn volatile_sleep_poll_itf_conformance_replay() {
    let trace = ItfTrace::load_checked_in("volatile_sleep_poll.itf.json");
    trace.assert_vars(EXPECTED_VARS);

    let mut lock = SleepLock::new();
    let plan = SleepPinPlan::empty();
    let mut shutdown_plan = SleepPinPlan::empty();
    shutdown_plan.power_latch = PowerLatchMode::HoldPin {
        enable_pin: 1,
        button_pin: Some(2),
    };
    let mut bank = [0u32; 16];
    let mut owners = (CompositeVolatile::new(),);

    let deep_ctx = DeepSleepWakeContext::wakeable(5, true, true, false);
    let mut shutdown_ctx = DeepSleepWakeContext::wakeable(5, true, false, false);
    shutdown_ctx.allow_power_latch_shutdown = true;

    let mut power = "PwAwake";
    let mut checkpoint_saved = false;
    let mut visited = BTreeSet::new();

    for (step, st) in trace.states.iter().enumerate() {
        let action = st.field("lastAction").as_tag();
        visited.insert(action.to_string());
        let expect = ExpectStep::new(&trace.name, step, action);

        let req_accept = st.field("reqAccept").as_bool();
        let req_expired = st.field("reqExpired").as_bool();
        let want_attempts = st.field("pollAttempts").as_usize();
        let want_hold = st.field("holdSlot").as_tag();
        let want_opp = st.field("oppSlot").as_tag();
        let want_win = st.field("winLease").as_tag();
        let want_consent = st.field("shutdownConsent").as_bool();
        let want_saved = st.field("checkpointSaved").as_bool();
        let want_rec = st.field("recovered").as_tag();
        let want_power = st.field("power").as_tag();
        let want_polled = parse_sleep_hold(st.field("polledHold").as_tag());

        let mut attempts: usize = 0;

        // Drive Rust strictly from explicit Quint inputs `(req_accept, req_expired)` —
        // never inferring sink acceptance from expected post-state phases — and record every
        // queue/reap callback invocation BEFORE returning acceptance!
        match action {
            "ActInit" => assert_eq!(step, 0),
            "ActArmHold" => {
                let o = &mut owners.0;
                let ok = o.hold.arm_hold(o.now_ms, o.now_ms + 10, 1, |_, _| {
                    attempts += 1;
                    req_accept
                });
                assert_eq!(ok, req_accept);
            }
            "ActCompleteHold" => {
                let o = &mut owners.0;
                o.now_ms += 10;
                assert!(o.hold.take_due(o.now_ms, 1));
            }
            "ActArmOpp" => {
                let o = &mut owners.0;
                let ok = o.opp.arm_opportunity(o.now_ms, o.now_ms + 10, 1, |_, _| {
                    attempts += 1;
                    req_accept
                });
                assert_eq!(ok, req_accept);
            }
            "ActCompleteOpp" => {
                let o = &mut owners.0;
                o.now_ms += 10;
                assert!(o.opp.take_due(o.now_ms, 1));
            }
            "ActOpenWindow" => {
                let o = &mut owners.0;
                let now = o.now_ms;
                o.win
                    .open_until::<()>(
                        now + 10,
                        1,
                        |_, _| {
                            attempts += 1;
                            true
                        },
                        |g| {
                            let _ = g.consume();
                            Ok(1)
                        },
                    )
                    .unwrap();
            }
            "ActCloseWindowBlocked" => {
                let o = &mut owners.0;
                o.now_ms += 10;
                let now = o.now_ms;
                assert!(!o.win.close_if_due(now, 1, |l| {
                    attempts += 1;
                    Err(l)
                }));
            }
            "ActCloseWindowOk" => {
                let o = &mut owners.0;
                o.now_ms += 10;
                let now = o.now_ms;
                assert!(o.win.close_if_due(now, 1, |_| {
                    attempts += 1;
                    Ok(())
                }));
            }
            "ActSetConsent" => {
                owners.0.record.shutdown_consent = req_accept;
            }
            "ActPollVolatile" => {
                let o = &mut owners.0;
                let poll_now = if req_expired {
                    o.now_ms + 100
                } else {
                    o.now_ms
                };
                let mut sink = MockSink {
                    accept: req_accept,
                    attempts: 0,
                };
                let sh = o.poll_volatile(poll_now, &mut sink);
                attempts = sink.attempts;
                assert_eq!(sh, want_polled);
            }
            "ActDenyWarmSleep" => {
                assert!(owners.0.has_pending_retry());
            }
            "ActEnterWarmSleep" => {
                assert!(!owners.0.has_pending_retry());
                assert!(lock.can_light_sleep());
                power = "PwWarmSleep";
                checkpoint_saved = false;
            }
            "ActWakeWarmSleep" => {
                assert_eq!(power, "PwWarmSleep");
                power = "PwAwake";
            }
            "ActDenyDeepSleep" => {
                assert_eq!(owners.0.checkpoint(), Err(Error::Busy));
            }
            "ActEnterDeepSleep" => {
                // Stage & publish real RTC checkpoint via `Ready::prepare` + `PreparedSleep::enter`.
                let mut staging_owners = (CompositeVolatile::new(),);
                staging_owners.0.record = owners.0.record;
                let mut ready = Ready::boot(&mut lock, &mut staging_owners, &mut bank, Boot::Reset)
                    .expect("boot clean");
                ready.owners().0.record = owners.0.record;
                let clock = Clock::Sample {
                    epoch: 1,
                    ms: owners.0.now_ms,
                };
                let prepared = ready
                    .prepare(
                        &plan,
                        deep_ctx,
                        IdleAuditReport::default(),
                        Some(NonZeroU64::new(100).unwrap()),
                        clock,
                    )
                    .expect("deep sleep prepare must succeed");
                assert_eq!(prepared.wake_after_ms(), Some(100));
                let _ = std::panic::catch_unwind(std::panic::AssertUnwindSafe(move || {
                    let _ = prepared.enter(|| panic!("enter_deep_sleep"));
                }));
                assert_ne!(bank[0], 0, "checkpoint must be published to RTC word bank");
                power = "PwDeepSleep";
                checkpoint_saved = true;
            }
            "ActWakeDeepSleep" => {
                let wake_clock = Clock::Sample {
                    epoch: 1,
                    ms: owners.0.now_ms + 100,
                };
                let _ready = Ready::boot(
                    &mut lock,
                    &mut owners,
                    &mut bank,
                    Boot::DeepSleep(wake_clock),
                )
                .expect("deep sleep wake must recover retained checkpoint");
                assert_eq!(bank[0], 0, "one-shot checkpoint must be cleared on wake");
                power = "PwAwake";
                checkpoint_saved = false;
            }
            "ActDenyShutdown" => {
                assert!(owners.0.allow_shutdown().is_err());
            }
            "ActEnterShutdown" => {
                let mut staging_owners = (CompositeVolatile::new(),);
                let mut ready = Ready::boot(&mut lock, &mut staging_owners, &mut bank, Boot::Reset)
                    .expect("boot clean");
                ready.owners().0.record = owners.0.record;
                let prepared = ready
                    .prepare_shutdown(&shutdown_plan, shutdown_ctx, IdleAuditReport::default())
                    .expect("shutdown prepare must succeed");
                prepared.abort();
                power = "PwShutdown";
                checkpoint_saved = false;
            }
            "ActBootReset" => {
                let _ready = Ready::boot(&mut lock, &mut owners, &mut bank, Boot::Reset)
                    .expect("cold reset boot must succeed");
                assert_eq!(bank[0], 0);
                power = "PwAwake";
                checkpoint_saved = false;
            }
            other => panic!("unhandled Quint action in volatile_sleep_poll: `{other}`"),
        }

        let o = &owners.0;
        assert_eq!(
            attempts, want_attempts,
            "step {step} ({action}): queue/reap attempt count mismatch"
        );
        assert_eq!(
            o.sleep_hold(),
            want_polled,
            "step {step} ({action}): SleepHold lattice mismatch"
        );
        assert_eq!(
            o.record.shutdown_consent, want_consent,
            "step {step} ({action}): consent mismatch"
        );
        assert_eq!(power, want_power, "step {step} ({action}): power mismatch");
        assert_eq!(
            checkpoint_saved, want_saved,
            "step {step} ({action}): checkpoint mismatch"
        );
        assert_eq!(
            o.recovered_tag, want_rec,
            "step {step} ({action}): recovery mismatch"
        );

        let got_hold = if o.hold.is_idle() {
            "Idle"
        } else if o.hold.is_armed() {
            "Armed"
        } else {
            "Retry"
        };
        let got_opp = if o.opp.is_idle() {
            "Idle"
        } else if o.opp.is_armed() {
            "Armed"
        } else {
            "Retry"
        };
        let got_win = if o.win.is_idle() {
            "WinIdle"
        } else if o.win.is_open() {
            "WinOpen"
        } else {
            "WinPendingReap"
        };
        assert_eq!(
            got_hold, want_hold,
            "step {step} ({action}): holdSlot mismatch"
        );
        assert_eq!(
            got_opp, want_opp,
            "step {step} ({action}): oppSlot mismatch"
        );
        assert_eq!(
            got_win, want_win,
            "step {step} ({action}): winLease mismatch"
        );

        expect.verified();
    }

    assert_all_actions_covered(&trace.name, &visited, EXPECTED_ACTIONS);
}
