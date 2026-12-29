//! One-shot handoff across a reset boundary and structural [`SleepHold`] / [`VolatileState`]
//! folding (`#![no_std]`, `#![forbid(unsafe_code)]`).
//!
//! ## Which primitive should I use?
//! - **Fold volatile deadlines/leases into a sleep-hold verdict**: [`SleepHold::{Idle, Discardable, HoldWarmSram}`]
//!   (`join`, `can_deep_sleep`, `blocks_destructive_sleep`) + [`VolatileState::poll_volatile`].
//! - **Boot-bound RTC handoff & deep-sleep/shutdown gating**: [`Ready::boot`], [`Ready::boot_stateless`]
//!   ([`StatelessReady`] for boards with no `miser::handoff` RTC retention obligations), [`Ready::prepare`],
//!   [`Ready::prepare_shutdown`] with [`SleepObligation`] (`crate::retention::RtcStorable`,
//!   `crate::sleep_plan::{SleepPinPlan, PowerLatchMode}`, `crate::dormant::IdleAuditReport::default()`).
//!   For power-latch shutdown, set `ctx.allow_power_latch_shutdown = true` and `ctx.timer_armed = false`.
//!
//! ```
//! use miser::handoff::SleepHold;
//!
//! let hold = SleepHold::Idle.join(SleepHold::Discardable);
//! assert!(hold.can_deep_sleep());
//! assert!(hold.join(SleepHold::HoldWarmSram).blocks_destructive_sleep());
//! ```
//!
//! Reserve a dedicated [`RtcWordBank`] whose first word stays invalid until the terminal sleep
//! call. The board supplies [`Boot`] and conservative RTC time; a clock epoch must change on any
//! discontinuity. Checksums detect corruption, not external replay.

use crate::dormant::IdleAuditReport;
use crate::retention::{RetentionError, RtcStorable, RtcWordBank};
use crate::sleep_lock::{DeepSleepDenyReason, DeepSleepPermit, DeepSleepWakeContext, SleepLock};
use crate::sleep_plan::SleepPinPlan;
use core::convert::Infallible;
use core::num::NonZeroU64;

mod bank;
mod records;
pub use records::{Obligations, Record};

/// Structural volatile sleep-hold lattice folded across an owner's fields.
///
/// Ordered from least restrictive (`Idle`) to most restrictive (`HoldWarmSram`):
/// - `Idle`: nothing volatile active; safe for destructive `DeepSleep` / `Shutdown`.
/// - `Discardable`: only discardable slot opportunities armed; safe to lose SRAM if
///   retained sleep obligations reconstruct schedule state on wake.
/// - `HoldWarmSram`: live mandatory deadline, unsubmitted backpressure retry, or open /
///   pending-reap resource lease; MUST hold `WarmSleep` SRAM.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord)]
#[repr(u8)]
pub enum SleepHold {
    #[default]
    Idle = 0,
    Discardable = 1,
    HoldWarmSram = 2,
}

impl SleepHold {
    /// Structural lattice join (`max`).
    pub const fn join(self, other: Self) -> Self {
        if (self as u8) >= (other as u8) {
            self
        } else {
            other
        }
    }

    /// `true` when SRAM-losing `DeepSleep` / `Shutdown` is permitted.
    pub const fn can_deep_sleep(self) -> bool {
        !matches!(self, Self::HoldWarmSram)
    }

    /// `true` when destructive sleep must be blocked to preserve volatile obligations.
    pub const fn blocks_destructive_sleep(self) -> bool {
        matches!(self, Self::HoldWarmSram)
    }
}

/// Static structural fold over an owner's volatile fields (`DeadlineSlot`, `WindowLease`).
///
/// Implement by destructuring `let Self { ... } = self;` so every volatile field is
/// polled for backpressure retries and joined into one `SleepHold` decision with zero
/// central registries or dynamic dispatch.
///
/// # Examples
///
/// Compile-checked structural retry + sleep-hold fold across an owner's fields:
/// ```
/// use miser::handoff::{SleepHold, VolatileState};
/// use miser::lease::WindowLease;
/// use miser::timer::DeadlineSlot;
///
/// struct MockSink { accept: bool }
///
/// struct UplinkFsm {
///     ack_timer: DeadlineSlot<u8>,
///     rx_window: WindowLease<u8, u16>,
///     sent_packets: u32,
/// }
///
/// impl VolatileState<MockSink> for UplinkFsm {
///     fn poll_volatile(&mut self, now_ms: u64, sink: &mut MockSink) -> SleepHold {
///         // Destructuring forces a compile error if a new timer/lease field is added later:
///         let Self { ack_timer, rx_window, sent_packets: _ } = self;
///         let h_ack = ack_timer.poll_retry(now_ms, |_, _| sink.accept);
///         let h_win = rx_window.poll_reap(|lease| if sink.accept { Ok(()) } else { Err(lease) });
///         h_ack.join(h_win)
///     }
/// }
///
/// let mut fsm = UplinkFsm {
///     ack_timer: DeadlineSlot::new(),
///     rx_window: WindowLease::idle(),
///     sent_packets: 0,
/// };
/// let mut sink = MockSink { accept: false };
/// assert!(!fsm.ack_timer.arm_hold(100, 500, 1, |_, _| sink.accept));
/// assert!(!fsm.poll_volatile(150, &mut sink).can_deep_sleep());
///
/// sink.accept = true;
/// assert_eq!(fsm.poll_volatile(150, &mut sink), SleepHold::HoldWarmSram);
/// assert!(fsm.ack_timer.take_due(500, 1));
/// assert!(fsm.poll_volatile(500, &mut sink).can_deep_sleep());
/// ```
pub trait VolatileState<Sink: ?Sized> {
    fn poll_volatile(&mut self, now_ms: u64, sink: &mut Sink) -> SleepHold;
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Clock {
    Unknown,
    Sample { epoch: u32, ms: u64 },
}

#[derive(Debug, PartialEq, Eq)]
pub enum Boot {
    Reset,
    DeepSleep(Clock),
}

/// Only available by reference while applying a validated checkpoint.
///
/// ```compile_fail
/// let fake = miser::handoff::Elapsed(60_000);
/// ```
/// ```
/// fn credit(elapsed: &miser::handoff::Elapsed) -> u64 { elapsed.millis() }
/// ```
#[derive(Debug)]
pub struct Elapsed(u64);
impl Elapsed {
    pub const fn millis(&self) -> u64 {
        self.0
    }

    fn between(saved: Clock, wake: Clock) -> Option<Self> {
        match (saved, wake) {
            (
                Clock::Sample {
                    epoch: a,
                    ms: start,
                },
                Clock::Sample { epoch: b, ms: end },
            ) if a == b => end.checked_sub(start).map(Self),
            _ => None,
        }
    }
}

/// No time evidence still preserves the record. Lost requires conservative recovery.
pub enum Recovery<'a, T: RtcStorable> {
    Lost,
    Retained {
        record: Record<'a, T>,
        elapsed: Option<&'a Elapsed>,
    },
}

#[derive(Debug, PartialEq, Eq)]
pub enum Error {
    Denied(DeepSleepDenyReason),
    Storage(RetentionError),
    Busy,
    LossForbidden,
    RecoveryBlocked,
    InvalidPlan,
    IdleLeak(IdleAuditReport),
}
impl From<RetentionError> for Error {
    fn from(value: RetentionError) -> Self {
        Self::Storage(value)
    }
}

/// One mandatory owner. Supply a tuple in fixed schema order with unique tags.
/// Recovery must replace stale volatile state and tolerate another reset at any point.
/// A recovery error withholds Ready. A retry receives Lost for every record.
pub trait SleepObligation {
    type Record: RtcStorable;
    fn checkpoint(&self) -> Result<&Self::Record, Error>;
    fn recover(&mut self, state: Recovery<'_, Self::Record>) -> Result<(), Error>;
    /// Explicit consent for a shutdown that destroys this record.
    fn allow_shutdown(&self) -> Result<(), Error> {
        Err(Error::LossForbidden)
    }
}

/// A runner may execute only during an awake borrow of the recovered device.
///
/// ```compile_fail
/// use miser::{handoff::WakeAccess, sleep_lock::SleepLock};
/// let lock = SleepLock::new();
/// let forged = WakeAccess { lock: &lock };
/// ```
/// ```
/// use miser::handoff::{Obligations, Ready};
/// fn awake<S: Obligations>(ready: &mut Ready<'_, S>) {
///     let cycle = ready.awake();
///     assert!(cycle.access.lock().can_deep_sleep());
/// }
/// ```
#[must_use]
pub struct WakeAccess<'a> {
    lock: &'a SleepLock,
}

impl WakeAccess<'_> {
    pub fn lock(&self) -> &SleepLock {
        self.lock
    }
}

pub struct Awake<'a, S> {
    pub access: WakeAccess<'a>,
    pub owners: &'a mut S,
}

/// Exclusive access after every mandatory owner has recovered. Keep raw owners
/// private in the device and expose application entry points through this type.
/// One exclusive sleep lock from boot through terminal admission. An awake
/// capability cannot survive into preparation, even with a different plan.
///
/// ```compile_fail,E0499
/// use miser::{handoff::*, sleep_plan::SleepPinPlan, sleep_lock::DeepSleepWakeContext, dormant::IdleAuditReport};
/// fn overlap<S: Obligations>(r: &mut Ready<'_, S>, p: &SleepPinPlan, c: DeepSleepWakeContext) {
///     let awake = r.awake();
///     let _attempt = r.prepare_shutdown(p, c, IdleAuditReport::default());
///     let _ = awake.access.lock();
/// }
/// ```
/// ```
/// use miser::{handoff::*, sleep_plan::SleepPinPlan, sleep_lock::DeepSleepWakeContext, dormant::IdleAuditReport};
/// fn sequential<S: Obligations>(r: &mut Ready<'_, S>, p: &SleepPinPlan, c: DeepSleepWakeContext) {
///     let awake = r.awake();
///     let _ = awake.access.lock();
///     if let Ok(prepared) = r.prepare_shutdown(p, c, IdleAuditReport::default()) {
///         prepared.abort();
///     }
/// }
/// ```
#[must_use]
pub struct Ready<'a, S> {
    lock: &'a mut SleepLock,
    owners: &'a mut S,
    bank: &'a mut dyn RtcWordBank,
}

impl<'a, S: Obligations> Ready<'a, S> {
    /// A non-sleep reset consumes any old checkpoint without granting credit.
    /// A zero-length bank supports only loss recovery and deliberate shutdown.
    pub fn boot(
        lock: &'a mut SleepLock,
        owners: &'a mut S,
        bank: &'a mut dyn RtcWordBank,
        cause: Boot,
    ) -> Result<Self, Error> {
        let restored = bank::take::<S>(bank, cause)?;
        match restored {
            Some(checkpoint) => owners.apply(bank, checkpoint)?,
            None => owners.lost()?,
        }
        Ok(Self { lock, owners, bank })
    }

    pub fn owners(&mut self) -> &mut S {
        self.owners
    }

    /// Split the owner borrow so a mandatory future can use the recovered
    /// state while Hypnos holds the runner admission witness.
    pub fn awake<'s>(&'s mut self) -> Awake<'s, S> {
        Awake {
            access: WakeAccess { lock: self.lock },
            owners: self.owners,
        }
    }

    /// The terminal borrow freezes the set, sleep lock, pin plan and bank together.
    ///
    /// ```compile_fail
    /// use miser::{handoff::{Clock, Obligations, Ready}, sleep_lock::DeepSleepWakeContext, sleep_plan::SleepPinPlan};
    /// fn race<S: Obligations>(r: &mut Ready<'_, S>, p: &SleepPinPlan, c: DeepSleepWakeContext) {
    ///     let tx = r.prepare(p, c, Default::default(), None, Clock::Unknown).unwrap();
    ///     let _changed = r.owners();
    ///     tx.abort();
    /// }
    /// ```
    /// ```
    /// use miser::{handoff::{Clock, Obligations, Ready}, sleep_lock::DeepSleepWakeContext, sleep_plan::SleepPinPlan};
    /// fn retry<S: Obligations>(r: &mut Ready<'_, S>, p: &SleepPinPlan, c: DeepSleepWakeContext) {
    ///     let tx = r.prepare(p, c, Default::default(), None, Clock::Unknown).unwrap();
    ///     tx.abort();
    ///     let _changed = r.owners();
    /// }
    /// ```
    pub fn prepare<'s>(
        &'s mut self,
        plan: &'s SleepPinPlan,
        ctx: DeepSleepWakeContext,
        audit: IdleAuditReport,
        wake_after_ms: Option<NonZeroU64>,
        clock: Clock,
    ) -> Result<PreparedSleep<'s>, Error> {
        if ctx.allow_power_latch_shutdown || ctx.timer_armed != wake_after_ms.is_some() {
            return Err(Error::InvalidPlan);
        }
        let permit = admit(self.lock, plan, ctx, audit)?;
        bank::stage(self.owners, self.bank, clock)?;
        Ok(PreparedSleep {
            bank: Some(self.bank),
            plan,
            wake_after_ms,
            _permit: permit,
            guard: Guard,
        })
    }

    /// Host simulators consume the awake session on success. A refusal
    /// returns it intact for retry. Re-enter through boot after simulated reset.
    #[cfg(all(feature = "power-model", not(target_os = "none")))]
    pub fn simulate_sleep(
        mut self,
        plan: &SleepPinPlan,
        ctx: DeepSleepWakeContext,
        audit: IdleAuditReport,
        wake_after_ms: Option<NonZeroU64>,
        clock: Clock,
    ) -> Result<(), (Error, Self)> {
        let result = self
            .prepare(plan, ctx, audit, wake_after_ms, clock)
            .and_then(PreparedSleep::publish);
        result.map_err(|error| (error, self))
    }

    pub fn prepare_shutdown<'s>(
        &'s mut self,
        plan: &'s SleepPinPlan,
        ctx: DeepSleepWakeContext,
        audit: IdleAuditReport,
    ) -> Result<PreparedShutdown<'s>, Error> {
        if ctx.timer_armed || (plan.can_release_power_latch() && !ctx.allow_power_latch_shutdown) {
            return Err(Error::InvalidPlan);
        }
        let _permit = admit(self.lock, plan, ctx, audit)?;
        self.owners.shutdown()?;
        Ok(PreparedShutdown { plan, guard: Guard })
    }
}

fn admit(
    lock: &SleepLock,
    plan: &SleepPinPlan,
    ctx: DeepSleepWakeContext,
    audit: IdleAuditReport,
) -> Result<DeepSleepPermit, Error> {
    if !audit.is_clean() {
        return Err(Error::IdleLeak(audit));
    }
    DeepSleepPermit::try_new(lock, plan, ctx).map_err(Error::Denied)
}

struct Guard;
#[cfg(any(test, debug_assertions, kani))]
impl Drop for Guard {
    fn drop(&mut self) {
        panic!("explicitly enter or abort the prepared transition");
    }
}

/// Unpublished until entry. Aborting leaves word zero invalid.
///
/// ```compile_fail
/// use miser::handoff::PreparedSleep;
/// fn twice(p: PreparedSleep<'_>) { p.abort(); p.abort(); }
/// ```
/// ```
/// use miser::handoff::PreparedSleep;
/// fn once(p: PreparedSleep<'_>) { p.abort(); }
/// ```
#[must_use]
pub struct PreparedSleep<'a> {
    bank: Option<&'a mut dyn RtcWordBank>,
    plan: &'a SleepPinPlan,
    _permit: DeepSleepPermit,
    wake_after_ms: Option<NonZeroU64>,
    guard: Guard,
}

impl<'a> PreparedSleep<'a> {
    pub fn plan(&self) -> &'a SleepPinPlan {
        self.plan
    }
    pub fn wake_after_ms(&self) -> Option<u64> {
        self.wake_after_ms.map(NonZeroU64::get)
    }
    pub fn abort(self) {
        self.guard.disarm();
    }

    fn publish(self) -> Result<(), Error> {
        self.guard.disarm();
        match self.bank {
            Some(bank) => bank::publish(bank),
            None => Ok(()),
        }
    }

    /// Call after all fallible hardware preflight. The callback must enter
    /// hardware sleep immediately, with no intervening application work.
    pub fn enter(self, terminal: impl FnOnce() -> Infallible) -> Result<Infallible, Error> {
        self.publish().map(|()| terminal())
    }
}

/// Exclusive sleep-lock handoff for boards that manage no `miser::handoff`
/// RTC retention obligations (zero dummy bank or owner tuple).
///
/// Enforces the same compile-time non-overlap between [`Self::awake`] and
/// [`Self::prepare`] / [`Self::prepare_shutdown`] as [`Ready`], minting the
/// same [`WakeAccess`], [`PreparedSleep`], and [`PreparedShutdown`] tokens.
///
/// ```compile_fail,E0499
/// use miser::{handoff::*, sleep_lock::{DeepSleepWakeContext, SleepLock}, sleep_plan::SleepPinPlan, dormant::IdleAuditReport};
/// fn overlap(lock: &mut SleepLock, p: &SleepPinPlan, c: DeepSleepWakeContext) {
///     let mut r = Ready::boot_stateless(lock);
///     let awake = r.awake();
///     let _attempt = r.prepare_shutdown(p, c, IdleAuditReport::default());
///     let _ = awake.lock();
/// }
/// ```
/// ```
/// use miser::{handoff::*, sleep_lock::{DeepSleepWakeContext, SleepLock}, sleep_plan::SleepPinPlan, dormant::IdleAuditReport};
/// fn sequential(lock: &mut SleepLock, p: &SleepPinPlan, c: DeepSleepWakeContext) {
///     let mut r = Ready::boot_stateless(lock);
///     let awake = r.awake();
///     assert!(awake.lock().can_deep_sleep());
///     if let Ok(prepared) = r.prepare_shutdown(p, c, IdleAuditReport::default()) {
///         prepared.abort();
///     }
/// }
/// ```
#[must_use]
pub struct StatelessReady<'a> {
    lock: &'a mut SleepLock,
}

impl<'a> Ready<'a, ()> {
    /// Enter an exclusive awake/sleep handoff session with no `miser::handoff`
    /// RTC retention obligations (zero dummy bank or owner tuple).
    pub fn boot_stateless(lock: &'a mut SleepLock) -> StatelessReady<'a> {
        StatelessReady { lock }
    }
}

impl<'a> StatelessReady<'a> {
    /// Borrow [`WakeAccess`] for awake runtime tasks; must be dropped before
    /// [`Self::prepare`] or [`Self::prepare_shutdown`].
    pub fn awake(&mut self) -> WakeAccess<'_> {
        WakeAccess { lock: self.lock }
    }

    /// Admit a timed or untimed deep sleep without an RTC checkpoint bank.
    pub fn prepare<'s>(
        &'s mut self,
        plan: &'s SleepPinPlan,
        ctx: DeepSleepWakeContext,
        audit: IdleAuditReport,
        wake_after_ms: Option<NonZeroU64>,
    ) -> Result<PreparedSleep<'s>, Error> {
        if ctx.allow_power_latch_shutdown || ctx.timer_armed != wake_after_ms.is_some() {
            return Err(Error::InvalidPlan);
        }
        let permit = admit(self.lock, plan, ctx, audit)?;
        Ok(PreparedSleep {
            bank: None,
            plan,
            wake_after_ms,
            _permit: permit,
            guard: Guard,
        })
    }

    /// Admit a System OFF or power-latch shutdown.
    pub fn prepare_shutdown<'s>(
        &'s mut self,
        plan: &'s SleepPinPlan,
        ctx: DeepSleepWakeContext,
        audit: IdleAuditReport,
    ) -> Result<PreparedShutdown<'s>, Error> {
        if ctx.timer_armed || (plan.can_release_power_latch() && !ctx.allow_power_latch_shutdown) {
            return Err(Error::InvalidPlan);
        }
        let _permit = admit(self.lock, plan, ctx, audit)?;
        Ok(PreparedShutdown { plan, guard: Guard })
    }
}

/// Consent to lose all records on System OFF or latch shutdown.
///
/// ```compile_fail
/// use miser::handoff::PreparedShutdown;
/// fn twice(p: PreparedShutdown<'_>) { p.abort(); p.abort(); }
/// ```
/// ```
/// use miser::handoff::PreparedShutdown;
/// fn once(p: PreparedShutdown<'_>) { p.abort(); }
/// ```
#[must_use]
pub struct PreparedShutdown<'a> {
    plan: &'a SleepPinPlan,
    guard: Guard,
}
impl<'a> PreparedShutdown<'a> {
    pub fn plan(&self) -> &'a SleepPinPlan {
        self.plan
    }
    pub fn abort(self) {
        self.guard.disarm();
    }
    pub fn enter(self, terminal: impl FnOnce() -> Infallible) -> Infallible {
        self.guard.disarm();
        terminal()
    }
}

impl Guard {
    fn disarm(self) {
        #[cfg(any(test, debug_assertions, kani))]
        core::mem::forget(self);
    }
}

#[cfg(any(kani, all(test, not(loom))))]
mod fixture;
#[cfg(kani)]
mod proofs;
#[cfg(all(test, not(loom)))]
mod tests;
