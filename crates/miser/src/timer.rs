//! Volatile millisecond deadline & linear timer-guard primitives for push-only host queues.
//!
//! ## Which primitive should I use?
//! - **Mandatory work** (flush, ACK check, DTN drain, regulatory retry): [`DeadlineSlot::arm_hold`]
//!   / [`DeadlineSlot::arm_earlier_hold`] + [`DeadlineSlot::take_due`] *(blocks `DeepSleep` while live)*.
//! - **Slotted wake opportunity** (periodic beacon/RX slot that expires if missed):
//!   [`DeadlineSlot::arm_opportunity`] + [`DeadlineSlot::take_due`] *(reports `SleepHold::Discardable` once armed)*.
//! - **Layer-1 timed hardware/radio/rail lease**: [`ArmedTimerGuard::arm_timer`] *(for Layer-2 code,
//!   prefer [`crate::lease::WindowLease::open_until`] which wraps `ArmedTimerGuard` automatically)*.
//!
//! ```
//! use miser::timer::DeadlineSlot;
//!
//! let mut slot: DeadlineSlot<u8> = DeadlineSlot::new();
//! assert!(slot.arm_hold(100, 500, 1, |at, key| at == 500 && key == 1));
//! assert!(!slot.take_due(499, 1)); // early -> fenced
//! assert!(!slot.take_due(500, 2)); // stale key -> fenced
//! assert!(slot.take_due(500, 1));  // due & exact key -> fires once
//! assert!(!slot.take_due(500, 1)); // duplicate -> fenced
//! ```

use crate::handoff::SleepHold;

/// Linear `#[must_use]` capability token proving a close/expiry timer was accepted by the host
/// queue (`push_timer` returned `true`).
///
/// Cannot be cloned, copied, or forged outside [`Self::arm_timer`]. In `test`, `debug_assertions`,
/// and `kani` builds, dropping a live guard without calling [`Self::consume`] or
/// [`Self::disarm_on_rollback`] panics immediately (zero release binary cost).
///
/// Prefer [`crate::lease::WindowLease::open_until`] in Layer-2 protocol code; use
/// `ArmedTimerGuard` directly only at Layer-1 resource/hardware boundaries.
///
/// ## Compile-time linear & forgery fences
///
/// Cloning an `ArmedTimerGuard` fails to compile (`!Clone`, `!Copy`):
/// ```compile_fail
/// use miser::timer::ArmedTimerGuard;
/// fn require_clone<T: Clone>(_: T) {}
/// let g = ArmedTimerGuard::arm_timer(500, 1u8, |_, _| true).unwrap();
/// require_clone(g);
/// ```
///
/// Forging an `ArmedTimerGuard` without host acceptance fails to compile (private fields):
/// ```compile_fail
/// use miser::timer::ArmedTimerGuard;
/// let forged = ArmedTimerGuard { at_ms: 500, timer_id: 1u8 };
/// ```
///
/// Compiling twin (minted via `arm_timer` and consumed once):
/// ```
/// use miser::timer::ArmedTimerGuard;
/// let g = ArmedTimerGuard::arm_timer(500, 1u8, |at, id| at == 500 && id == 1).unwrap();
/// assert_eq!(g.consume(), (500, 1u8));
/// ```
#[must_use = "use WindowLease::open_until in Layer-2 code; consume() or disarm_on_rollback() an ArmedTimerGuard"]
#[derive(Debug, PartialEq, Eq)]
pub struct ArmedTimerGuard<Id> {
    at_ms: u64,
    timer_id: Id,
}

impl<Id: Copy> ArmedTimerGuard<Id> {
    /// Push `(at_ms, timer_id)` to the host timer queue and mint a linear guard **only** if accepted.
    pub fn arm_timer(at_ms: u64, timer_id: Id, push: impl FnOnce(u64, Id) -> bool) -> Option<Self> {
        if !push(at_ms, timer_id) {
            return None;
        }
        Some(Self { at_ms, timer_id })
    }

    pub const fn at_ms(&self) -> u64 {
        self.at_ms
    }

    pub const fn timer_id(&self) -> Id {
        self.timer_id
    }

    /// Consume the guard at the authoritative resource-open boundary, disarming its drop-bomb.
    pub fn consume(self) -> (u64, Id) {
        let out = (self.at_ms, self.timer_id);
        #[cfg(any(test, debug_assertions, kani))]
        core::mem::forget(self);
        out
    }

    /// Disarm the guard when the paired resource failed to open (atomic rollback).
    pub fn disarm_on_rollback(self) {
        #[cfg(any(test, debug_assertions, kani))]
        core::mem::forget(self);
    }
}

#[cfg(any(test, debug_assertions, kani))]
impl<Id> Drop for ArmedTimerGuard<Id> {
    fn drop(&mut self) {
        panic!("ArmedTimerGuard dropped without consume() or disarm_on_rollback()");
    }
}

/// Sleep-retention and late-retry semantics of a [`DeadlineSlot`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum DeadlineMode {
    /// Mandatory work: clamps missed retries to `at_ms.max(now_ms)` and holds `WarmSleep` SRAM.
    Hold = 0,
    /// Slotted wake opportunity: expires quietly to `Idle` if `now_ms > at_ms` while unsubmitted,
    /// and reports `SleepHold::Discardable` once armed.
    Opportunity = 1,
    /// Handoff-only retry buffer: clamps missed retries to `at_ms.max(now_ms)`, holds `WarmSleep`
    /// while `Retry`, and returns to `Idle` immediately upon host acceptance.
    Handoff = 2,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum SlotPhase<K> {
    Idle,
    Retry {
        at_ms: u64,
        key: K,
        mode: DeadlineMode,
    },
    Armed {
        at_ms: u64,
        key: K,
        mode: DeadlineMode,
    },
}

/// Single-owner volatile deadline fence for push-only / non-canceling host timer queues.
///
/// Unifies mandatory `Hold` deadlines and discardable `Opportunity` slots with automatic
/// backpressure retry (`poll_retry`), coalescing (`arm_earlier_hold`), equal-deadline key
/// supersession, early/stale/duplicate callback fencing (`take_due`), and structural
/// [`SleepHold`] reporting.
///
/// # When to use
/// - **Mandatory protocol/device work** (`arm_hold` / `arm_earlier_hold`): ACK timeouts,
///   coalesced sync flushes, DTN drains, or regulatory backoff retries that must never be
///   dropped by backpressure or SRAM-losing `DeepSleep`.
/// - **Periodic or slotted wake opportunities** (`arm_opportunity`): beacon slots, RX windows,
///   or opportunistic polls that should expire quietly if the queue is still full after `at_ms`.
///
/// # When NOT to use
/// - **Timed hardware/PHY/rail leases** that must guarantee close/restore teardown: use
///   [`crate::lease::WindowLease`] instead.
/// - **State that must survive SRAM-losing `DeepSleep` / `System OFF`**: checkpoint durable
///   schedule state via [`crate::handoff::SleepObligation`].
///
/// # Examples
///
/// Mandatory coalescing `Hold` recovering from host queue backpressure:
/// ```
/// use miser::handoff::SleepHold;
/// use miser::timer::DeadlineSlot;
///
/// let mut flush = DeadlineSlot::new();
/// // Queue full at t = 100: retains earliest coalesced deadline (250 ms) in `Retry`.
/// assert!(!flush.arm_earlier_hold_at(100, 400, |_| false));
/// assert!(!flush.arm_earlier_hold_at(120, 250, |_| false));
/// assert_eq!(flush.sleep_hold(), SleepHold::HoldWarmSram);
///
/// // Queue drains at t = 300 (past 250): `poll_retry_at` clamps emission to `now_ms` (300).
/// let mut emitted = None;
/// assert_eq!(
///     flush.poll_retry_at(300, |at| { emitted = Some(at); true }),
///     SleepHold::HoldWarmSram,
/// );
/// assert_eq!(emitted, Some(300));
/// assert!(flush.take_due_at(300));
/// assert_eq!(flush.sleep_hold(), SleepHold::Idle);
/// ```
///
/// Keyed `Opportunity` expiring quietly when a time slot is missed under backpressure:
/// ```
/// use miser::handoff::SleepHold;
/// use miser::timer::DeadlineSlot;
///
/// let mut rx_slot: DeadlineSlot<u16> = DeadlineSlot::new();
/// // Armed for epoch 1 at t = 500 -> safe to discard on DeepSleep (`Discardable`).
/// assert!(rx_slot.arm_opportunity(100, 500, 1, |_, _| true));
/// assert_eq!(rx_slot.sleep_hold(), SleepHold::Discardable);
///
/// // Superseded by epoch 2 at t = 500 while queue is full -> epoch 1 callback is fenced!
/// assert!(!rx_slot.arm_opportunity(120, 500, 2, |_, _| false));
/// assert!(!rx_slot.take_due(500, 1));
///
/// // Queue only frees up at t = 550 (slot 500 already missed) -> expires quietly to `Idle`!
/// assert_eq!(
///     rx_slot.poll_retry(550, |_, _| panic!("must not emit late opportunity")),
///     SleepHold::Idle,
/// );
/// assert!(rx_slot.is_idle());
/// ```
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct DeadlineSlot<K = ()> {
    phase: SlotPhase<K>,
}

impl<K> Default for DeadlineSlot<K> {
    fn default() -> Self {
        Self::new()
    }
}

impl<K> DeadlineSlot<K> {
    pub const EMPTY: Self = Self {
        phase: SlotPhase::Idle,
    };

    pub const fn new() -> Self {
        Self::EMPTY
    }

    pub const fn is_idle(&self) -> bool {
        matches!(self.phase, SlotPhase::Idle)
    }

    pub const fn is_retry_pending(&self) -> bool {
        matches!(self.phase, SlotPhase::Retry { .. })
    }

    pub const fn is_armed(&self) -> bool {
        matches!(self.phase, SlotPhase::Armed { .. })
    }

    pub const fn armed_at_ms(&self) -> Option<u64> {
        match self.phase {
            SlotPhase::Armed { at_ms, .. } => Some(at_ms),
            _ => None,
        }
    }

    pub const fn retry_at_ms(&self) -> Option<u64> {
        match self.phase {
            SlotPhase::Retry { at_ms, .. } => Some(at_ms),
            _ => None,
        }
    }

    pub const fn pending_at_ms(&self) -> Option<u64> {
        match self.phase {
            SlotPhase::Idle => None,
            SlotPhase::Retry { at_ms, .. } | SlotPhase::Armed { at_ms, .. } => Some(at_ms),
        }
    }

    pub const fn mode(&self) -> Option<DeadlineMode> {
        match self.phase {
            SlotPhase::Idle => None,
            SlotPhase::Retry { mode, .. } | SlotPhase::Armed { mode, .. } => Some(mode),
        }
    }

    /// Structural sleep-hold requirement of this slot:
    /// - `Idle` -> `SleepHold::Idle`
    /// - `Armed(Opportunity)` -> `SleepHold::Discardable`
    /// - `Armed(Hold)` or any `Retry` -> `SleepHold::HoldWarmSram`
    pub const fn sleep_hold(&self) -> SleepHold {
        match self.phase {
            SlotPhase::Idle => SleepHold::Idle,
            SlotPhase::Armed {
                mode: DeadlineMode::Opportunity,
                ..
            } => SleepHold::Discardable,
            SlotPhase::Armed {
                mode: DeadlineMode::Hold | DeadlineMode::Handoff,
                ..
            }
            | SlotPhase::Retry { .. } => SleepHold::HoldWarmSram,
        }
    }

    /// Cancel any armed or pending-retry deadline (in-flight host callbacks will be fenced).
    pub fn cancel(&mut self) {
        self.phase = SlotPhase::Idle;
    }
}

impl<K: Copy + Eq> DeadlineSlot<K> {
    pub const fn key(&self) -> Option<K> {
        match self.phase {
            SlotPhase::Idle => None,
            SlotPhase::Retry { key, .. } | SlotPhase::Armed { key, .. } => Some(key),
        }
    }

    /// Arm a mandatory `Hold` deadline at `at_ms.max(now_ms)` for `key`.
    ///
    /// Returns `true` if the host queue accepted the timer (or an identical `Hold` was already
    /// armed); returns `false` and retains `Retry` for [`Self::poll_retry`] on backpressure.
    pub fn arm_hold(
        &mut self,
        now_ms: u64,
        at_ms: u64,
        key: K,
        send: impl FnOnce(u64, K) -> bool,
    ) -> bool {
        let target = at_ms.max(now_ms);
        if matches!(
            self.phase,
            SlotPhase::Armed {
                at_ms: cur_at,
                key: cur_key,
                mode: DeadlineMode::Hold,
            } if cur_at == target && cur_key == key
        ) {
            return true;
        }
        if send(target, key) {
            self.phase = SlotPhase::Armed {
                at_ms: target,
                key,
                mode: DeadlineMode::Hold,
            };
            return true;
        }
        self.phase = SlotPhase::Retry {
            at_ms: target,
            key,
            mode: DeadlineMode::Hold,
        };
        false
    }

    /// Coalescing `Hold` arm: keeps the earliest pending deadline (`at_ms.max(now_ms)`).
    ///
    /// If an earlier-or-equal `Hold` is already `Armed`, keeps it without emitting a duplicate
    /// timer. If a `Retry` is pending, merges to the earlier deadline (preserving the earlier
    /// key on ties) and retries submission immediately.
    pub fn arm_earlier_hold(
        &mut self,
        now_ms: u64,
        at_ms: u64,
        key: K,
        send: impl FnOnce(u64, K) -> bool,
    ) -> bool {
        let target = at_ms.max(now_ms);
        match self.phase {
            SlotPhase::Armed {
                at_ms: cur_at,
                mode: DeadlineMode::Hold,
                ..
            } if cur_at <= target => true,
            SlotPhase::Retry {
                at_ms: cur_at,
                key: cur_key,
                mode: DeadlineMode::Hold,
            } => {
                let (merged_at, merged_key) = if cur_at <= target {
                    (cur_at.max(now_ms), cur_key)
                } else {
                    (target, key)
                };
                self.arm_hold(now_ms, merged_at, merged_key, send)
            }
            _ => self.arm_hold(now_ms, target, key, send),
        }
    }

    /// Coalescing `Hold` arm that first reaps any overdue unconsumed `Armed(cur_at <= now_ms)`.
    ///
    /// Use for periodic wake owners (`beacon_wake`, `discovery_scan`, `scheduled_micro_pull`)
    /// where an asynchronous RX event at `now_ms >= cur_at` can arrive before the overdue
    /// `TimerFired(cur_at)` callback is drained; prevents stale `Armed(cur_at <= now_ms)` from
    /// suppressing the next scheduled wakeup.
    pub fn arm_earlier_hold_reaping_stale(
        &mut self,
        now_ms: u64,
        at_ms: u64,
        key: K,
        send: impl FnOnce(u64, K) -> bool,
    ) -> bool {
        if matches!(
            self.phase,
            SlotPhase::Armed {
                at_ms: cur_at,
                mode: DeadlineMode::Hold,
                ..
            } if cur_at <= now_ms
        ) {
            self.phase = SlotPhase::Idle;
        }
        self.arm_earlier_hold(now_ms, at_ms, key, send)
    }

    /// Arm a slotted `Opportunity` deadline at `at_ms` for `key`.
    ///
    /// If `now_ms > at_ms`, expires quietly to `Idle` without pushing. Replacing an existing
    /// `Armed` key when the host queue rejects immediately transitions to `Retry` with the new
    /// key so the superseded callback is fenced.
    pub fn arm_opportunity(
        &mut self,
        now_ms: u64,
        at_ms: u64,
        key: K,
        send: impl FnOnce(u64, K) -> bool,
    ) -> bool {
        if now_ms > at_ms {
            self.phase = SlotPhase::Idle;
            return false;
        }
        if matches!(
            self.phase,
            SlotPhase::Armed {
                at_ms: cur_at,
                key: cur_key,
                mode: DeadlineMode::Opportunity,
            } if cur_at == at_ms && cur_key == key
        ) {
            return true;
        }
        if send(at_ms, key) {
            self.phase = SlotPhase::Armed {
                at_ms,
                key,
                mode: DeadlineMode::Opportunity,
            };
            return true;
        }
        self.phase = SlotPhase::Retry {
            at_ms,
            key,
            mode: DeadlineMode::Opportunity,
        };
        false
    }

    /// Retry a backpressure-deferred submission and return the updated [`SleepHold`].
    ///
    /// - `Hold` retries clamp `target = at_ms.max(now_ms)`.
    /// - `Opportunity` retries expire quietly to `Idle` if `now_ms > at_ms`.
    pub fn poll_retry(&mut self, now_ms: u64, send: impl FnOnce(u64, K) -> bool) -> SleepHold {
        let SlotPhase::Retry { at_ms, key, mode } = self.phase else {
            return self.sleep_hold();
        };
        match mode {
            DeadlineMode::Hold => {
                let target = at_ms.max(now_ms);
                if send(target, key) {
                    self.phase = SlotPhase::Armed {
                        at_ms: target,
                        key,
                        mode: DeadlineMode::Hold,
                    };
                }
            }
            DeadlineMode::Opportunity => {
                if now_ms > at_ms {
                    self.phase = SlotPhase::Idle;
                } else if send(at_ms, key) {
                    self.phase = SlotPhase::Armed {
                        at_ms,
                        key,
                        mode: DeadlineMode::Opportunity,
                    };
                }
            }
            DeadlineMode::Handoff => {
                let target = at_ms.max(now_ms);
                if send(target, key) {
                    self.phase = SlotPhase::Idle;
                }
            }
        }
        self.sleep_hold()
    }

    /// Submit a one-shot handoff deadline (`at_ms.max(now_ms)`) for FSMs that fence their own
    /// callbacks and only need a backpressure retry buffer.
    ///
    /// Returns to `Idle` immediately on host acceptance (never leaving a stale `Armed` deadline
    /// that could suppress a later handoff); retains `Retry` (`DeadlineMode::Handoff`,
    /// `SleepHold::HoldWarmSram`) on rejection until [`Self::poll_handoff`] / [`Self::poll_retry`]
    /// succeeds.
    pub fn arm_handoff(
        &mut self,
        now_ms: u64,
        at_ms: u64,
        key: K,
        send: impl FnOnce(u64, K) -> bool,
    ) -> bool {
        let target = at_ms.max(now_ms);
        if send(target, key) {
            self.phase = SlotPhase::Idle;
            return true;
        }
        self.phase = SlotPhase::Retry {
            at_ms: target,
            key,
            mode: DeadlineMode::Handoff,
        };
        false
    }

    /// Coalescing handoff submit: if a prior handoff is in `Retry`, keeps the earliest deadline
    /// (preserving the earlier key on ties) and retries immediately; returns to `Idle` on accept.
    pub fn arm_earlier_handoff(
        &mut self,
        now_ms: u64,
        at_ms: u64,
        key: K,
        send: impl FnOnce(u64, K) -> bool,
    ) -> bool {
        let target = at_ms.max(now_ms);
        match self.phase {
            SlotPhase::Retry {
                at_ms: cur_at,
                key: cur_key,
                mode: DeadlineMode::Handoff,
            } => {
                let (merged_at, merged_key) = if cur_at <= target {
                    (cur_at.max(now_ms), cur_key)
                } else {
                    (target, key)
                };
                self.arm_handoff(now_ms, merged_at, merged_key, send)
            }
            _ => self.arm_handoff(now_ms, target, key, send),
        }
    }

    /// Retry a backpressure-deferred submission, preserving the original obligation's provenance
    /// (`Handoff -> Idle`, `Hold -> Armed`, `Opportunity -> Armed/Idle`).
    pub fn poll_handoff(&mut self, now_ms: u64, send: impl FnOnce(u64, K) -> bool) -> SleepHold {
        self.poll_retry(now_ms, send)
    }

    /// Consume a due host timer callback iff `self` is `Armed` with `key` and `now_ms >= at_ms`.
    ///
    /// Fences early, stale-key, duplicate, `Retry`, and post-cancel callbacks in one check.
    #[must_use]
    pub fn take_due(&mut self, now_ms: u64, key: K) -> bool {
        let SlotPhase::Armed {
            at_ms,
            key: armed_key,
            ..
        } = self.phase
        else {
            return false;
        };
        if armed_key != key || now_ms < at_ms {
            return false;
        }
        self.phase = SlotPhase::Idle;
        true
    }
}

/// Zero-noise convenience helpers for unkeyed singleton [`DeadlineSlot<()>`] fields.
impl DeadlineSlot<()> {
    pub fn arm_hold_at(&mut self, now_ms: u64, at_ms: u64, send: impl FnOnce(u64) -> bool) -> bool {
        self.arm_hold(now_ms, at_ms, (), |at, ()| send(at))
    }

    pub fn arm_earlier_hold_at(
        &mut self,
        now_ms: u64,
        at_ms: u64,
        send: impl FnOnce(u64) -> bool,
    ) -> bool {
        self.arm_earlier_hold(now_ms, at_ms, (), |at, ()| send(at))
    }

    pub fn arm_opportunity_at(
        &mut self,
        now_ms: u64,
        at_ms: u64,
        send: impl FnOnce(u64) -> bool,
    ) -> bool {
        self.arm_opportunity(now_ms, at_ms, (), |at, ()| send(at))
    }

    pub fn poll_retry_at(&mut self, now_ms: u64, send: impl FnOnce(u64) -> bool) -> SleepHold {
        self.poll_retry(now_ms, |at, ()| send(at))
    }

    #[must_use]
    pub fn take_due_at(&mut self, now_ms: u64) -> bool {
        self.take_due(now_ms, ())
    }
}

/// Niche-optimized 8-byte optional millisecond deadline (`Option<NonZeroU64>`).
///
/// Replaces `0`-sentinel `u64` timestamps with `0 B` SRAM overhead while making
/// "unset" vs. "armed" explicit in the type system.
///
/// ```
/// use miser::timer::NonZeroDeadline;
///
/// assert_eq!(core::mem::size_of::<NonZeroDeadline>(), core::mem::size_of::<u64>());
/// let mut d = NonZeroDeadline::NONE;
/// assert!(d.is_none());
/// assert!(!d.is_due(0));
/// d.set(500);
/// assert!(d.is_active(499));
/// assert!(!d.is_due(499));
/// assert!(d.is_due(500));
/// d.clear();
/// assert_eq!(d.raw_or_zero(), 0);
/// ```
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[repr(transparent)]
pub struct NonZeroDeadline(Option<core::num::NonZeroU64>);

impl NonZeroDeadline {
    /// Unset deadline (`None`).
    pub const NONE: Self = Self(None);

    /// Construct from a raw `u64` timestamp (`0` maps to [`Self::NONE`]).
    #[inline]
    pub const fn from_raw(ms: u64) -> Self {
        Self(core::num::NonZeroU64::new(ms))
    }

    /// Construct from a non-zero timestamp.
    #[inline]
    pub const fn from_nonzero(ms: core::num::NonZeroU64) -> Self {
        Self(Some(ms))
    }

    /// Return the armed deadline timestamp, or `None` if unset.
    #[inline]
    pub const fn get(self) -> Option<u64> {
        match self.0 {
            Some(d) => Some(d.get()),
            None => None,
        }
    }

    /// Return the armed [`core::num::NonZeroU64`] deadline, or `None` if unset.
    #[inline]
    pub const fn get_nonzero(self) -> Option<core::num::NonZeroU64> {
        self.0
    }

    /// Return the raw timestamp, or `0` if unset.
    #[inline]
    pub const fn raw_or_zero(self) -> u64 {
        match self.0 {
            Some(d) => d.get(),
            None => 0,
        }
    }

    /// `true` if a deadline is armed.
    #[inline]
    pub const fn is_some(self) -> bool {
        self.0.is_some()
    }

    /// `true` if no deadline is armed.
    #[inline]
    pub const fn is_none(self) -> bool {
        self.0.is_none()
    }

    /// `true` if armed and `now_ms >= deadline`. Always `false` when unset.
    #[inline]
    pub const fn is_due(self, now_ms: u64) -> bool {
        match self.0 {
            Some(d) => now_ms >= d.get(),
            None => false,
        }
    }

    /// `true` if armed and `now_ms < deadline`. Always `false` when unset.
    #[inline]
    pub const fn is_active(self, now_ms: u64) -> bool {
        match self.0 {
            Some(d) => now_ms < d.get(),
            None => false,
        }
    }

    /// Set from a raw `u64` (`0` clears the deadline).
    #[inline]
    pub fn set(&mut self, ms: u64) {
        self.0 = core::num::NonZeroU64::new(ms);
    }

    /// Set from a non-zero timestamp.
    #[inline]
    pub fn set_nonzero(&mut self, ms: core::num::NonZeroU64) {
        self.0 = Some(ms);
    }

    /// Clear the deadline back to [`Self::NONE`].
    #[inline]
    pub fn clear(&mut self) {
        self.0 = None;
    }
}

#[cfg(test)]
mod nonzero_deadline_tests {
    use super::*;

    #[test]
    fn niche_size_and_alignment_match_u64() {
        assert_eq!(
            core::mem::size_of::<NonZeroDeadline>(),
            core::mem::size_of::<u64>()
        );
        assert_eq!(
            core::mem::align_of::<NonZeroDeadline>(),
            core::mem::align_of::<u64>()
        );
    }

    #[test]
    fn zero_maps_to_none_and_due_active_partition_armed_timestamps() {
        let mut d = NonZeroDeadline::from_raw(0);
        assert!(d.is_none());
        assert!(!d.is_some());
        assert_eq!(d.get(), None);
        assert_eq!(d.raw_or_zero(), 0);
        assert!(!d.is_due(0));
        assert!(!d.is_due(u64::MAX));
        assert!(!d.is_active(0));

        d.set(1_000);
        assert!(d.is_some());
        assert_eq!(d.get(), Some(1_000));
        assert_eq!(d.raw_or_zero(), 1_000);
        assert!(d.is_active(999));
        assert!(!d.is_due(999));
        assert!(!d.is_active(1_000));
        assert!(d.is_due(1_000));
        assert!(d.is_due(u64::MAX));

        d.clear();
        assert!(d.is_none());
    }
}
