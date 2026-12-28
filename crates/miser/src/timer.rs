//! Volatile millisecond deadlines for push-only host queues.
//! A pending retry needs another service opportunity before sleep. On reset,
//! discard volatile deadlines and reconstruct durable work from the sleep handoff.
//! A due callback services the current deadline regardless of which queue entry
//! woke the host. Use a destination generation check for identity-sensitive work.

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum TimerState<T> {
    Idle,
    Retry(u64, T),
    Armed(u64),
}

/// Single-owner fence for push-only / non-canceling timer queues (`SimEther`, Embassy).
///
/// Guarantees that at most ONE live periodic/singleton timer chain can execute at a time:
/// any stale in-flight timer left in the host queue after a phase transition, early
/// reschedule, or `reset()`/`cold_boot()` is rejected when it fires (`now_ms < armed_at_ms`
/// or disarmed), preventing zombie periodic timer chain multiplication.
///
/// ```compile_fail
/// use miser::timer::ObligationTimer;
///
/// fn bypass_fence(t: &mut ObligationTimer) {
///     t.0 = None;
/// }
/// ```
///
/// ```
/// use miser::timer::ObligationTimer;
///
/// let mut slot = ObligationTimer::new();
/// assert!(slot.record_deadline(10_000));
/// // Early reschedule supersedes 10_000:
/// assert!(slot.try_arm_earlier(1_000, 4_000));
/// // Early timer fires at 4_000 and re-arms next period at 14_000:
/// assert!(slot.try_fire(4_000));
/// assert!(slot.record_deadline(14_000));
/// // Stale 10_000 timer arrives later -> fenced!
/// assert!(!slot.try_fire(10_000));
/// assert_eq!(slot.armed_at_ms(), Some(14_000));
/// ```
///
/// Use `schedule` and `arm_*` for singleton callbacks fenced here. Use `replace` or `coalesce`
/// for a handoff whose callback is fenced by its destination (e.g. TxId).
/// Allocate one timer per independently outstanding operation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ObligationTimer<T = ()>(TimerState<T>);

impl<T: Copy> ObligationTimer<T> {
    pub const EMPTY: Self = Self(TimerState::Idle);

    pub const fn is_idle(&self) -> bool {
        matches!(self.0, TimerState::Idle)
    }
    pub const fn is_retry_pending(&self) -> bool {
        matches!(self.0, TimerState::Retry(..))
    }
    pub const fn retry_at_ms(&self) -> Option<u64> {
        match self.0 {
            TimerState::Retry(at, _) => Some(at),
            _ => None,
        }
    }
    pub const fn armed_at_ms(&self) -> Option<u64> {
        match self.0 {
            TimerState::Armed(at) => Some(at),
            _ => None,
        }
    }
    pub fn disarm(&mut self) {
        self.0 = TimerState::Idle;
    }

    /// Replace a superseded generation. Only the destination owns accepted callbacks.
    pub fn replace(&mut self, at: u64, payload: T, send: impl FnOnce(u64, T) -> bool) {
        self.0 = TimerState::Retry(at, payload);
        self.retry(0, send);
    }

    /// Same operation. Keep the earliest deadline paired with its original payload.
    pub fn coalesce(&mut self, at: u64, payload: T, send: impl FnOnce(u64, T) -> bool) {
        if self.retry_at_ms().is_none_or(|old| at < old) {
            self.0 = TimerState::Retry(at, payload);
        }
        self.retry(0, send);
    }

    pub fn retry(&mut self, now: u64, send: impl FnOnce(u64, T) -> bool) {
        let TimerState::Retry(at, payload) = self.0 else {
            return;
        };
        if send(at.max(now), payload) {
            self.disarm();
        }
    }
}

impl ObligationTimer {
    pub const fn new() -> Self {
        Self::EMPTY
    }
    pub const fn is_armed_after(&self, now: u64) -> bool {
        matches!(self.0, TimerState::Armed(t) if t > now)
    }

    /// For owners which already accepted the timer or fence a logical deadline locally.
    pub fn record_deadline(&mut self, at: u64) -> bool {
        if self.armed_at_ms() == Some(at) {
            return false;
        }
        self.0 = TimerState::Armed(at);
        true
    }

    pub fn try_arm_if_idle(&mut self, now: u64, at: u64) -> bool {
        if self.is_armed_after(now) {
            return false;
        }
        self.0 = TimerState::Armed(at);
        true
    }

    pub fn try_arm_earlier(&mut self, now: u64, at: u64) -> bool {
        if self.is_armed_after(now) && self.armed_at_ms().is_some_and(|t| t <= at) {
            return false;
        }
        self.0 = TimerState::Armed(at);
        true
    }

    /// A singleton becomes armed only after host acceptance.
    pub fn schedule(&mut self, at: u64, send: impl FnOnce(u64) -> bool) -> bool {
        if self.armed_at_ms() == Some(at) {
            return true;
        }
        if !send(at) {
            self.0 = TimerState::Retry(at, ());
            return false;
        };
        self.0 = TimerState::Armed(at);
        true
    }

    pub fn arm_earlier(&mut self, now: u64, at: u64, send: impl FnOnce(u64) -> bool) -> bool {
        if self.is_armed_after(now) && self.armed_at_ms().is_some_and(|t| t <= at) {
            return true;
        }
        let target = self.retry_at_ms().map_or(at, |old| old.min(at)).max(now);
        self.schedule(target, send)
    }

    pub fn arm_if_unarmed(&mut self, at: u64, send: impl FnOnce(u64) -> bool) -> bool {
        if self.armed_at_ms().is_some() {
            return true;
        }
        self.schedule(self.retry_at_ms().map_or(at, |old| old.min(at)), send)
    }

    pub fn retry_if_pending(&mut self, now: u64, send: impl FnOnce(u64) -> bool) -> bool {
        let Some(at) = self.retry_at_ms() else {
            return false;
        };
        self.schedule(at.max(now), send)
    }

    #[must_use]
    pub fn try_fire(&mut self, now: u64) -> bool {
        if !matches!(self.0, TimerState::Armed(at) if now >= at) {
            return false;
        }
        self.disarm();
        true
    }

    /// Externally triggered singletons also accept an unsolicited initial tick.
    #[must_use]
    pub fn try_fire_or_unarmed(&mut self, now: u64) -> bool {
        self.is_idle() || self.try_fire(now)
    }
}

impl Default for ObligationTimer {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(kani)]
#[kani::proof]
fn proof_timer_handoff_and_fence() {
    let first: u64 = kani::any();
    let next: u64 = kani::any();
    let now: u64 = kani::any();
    let mut timer = ObligationTimer::new();
    assert!(!timer.schedule(first, |_| false));
    assert!(!timer.try_fire_or_unarmed(u64::MAX));
    let expected = if next < first { next } else { first };
    assert!(timer.arm_earlier(0, next, |at| {
        assert!(at == expected);
        true
    }));
    assert!(timer.try_fire(now) == (now >= expected));
    assert!(timer.try_fire(u64::MAX) == (now < expected));
    assert!(!timer.try_fire(u64::MAX));

    let mut payload = ObligationTimer::EMPTY;
    payload.replace(first, 1u8, |_, _| false);
    payload.coalesce(next, 2, |_, _| false);
    let mut sent = None;
    payload.retry(now, |at, value| {
        sent = Some((at, value));
        true
    });
    assert!(
        sent == Some((
            if expected < now { now } else { expected },
            if next < first { 2 } else { 1 }
        ))
    );
    assert!(payload.is_idle());
    kani::cover!(next < first && now > next);
    kani::cover!(next == first && now < first);
}
