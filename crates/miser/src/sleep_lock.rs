//! Cooperative two-level RAII sleep lock (`SleepLock` / `SleepGuard`).
//!
//! - [`SleepLevel::Deep`]: inhibits Deep Sleep / Power-Down while **allowing** MCU Light Sleep
//!   (e.g., autonomous `SX1262` continuous RX, BLE connected idle, Wi-Fi DTIM ModemSleep).
//! - [`SleepLevel::Light`]: inhibits both Light Sleep and Deep Sleep (active DMA, SPI, TX, flash).

use core::cell::{Cell, RefCell};
use core::future::poll_fn;
use core::marker::PhantomData;
use core::task::{Poll, Waker};

use crate::sleep_plan::SleepPinPlan;

/// Sleep depth inhibited by a [`SleepGuard`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum SleepLevel {
    /// Inhibits both light sleep and deep sleep.
    Light = 0,
    /// Inhibits deep sleep while still allowing MCU Light Sleep.
    Deep = 1,
}

/// Error returned when a [`SleepLock`] counter reaches `u16::MAX` and cannot
/// safely track another concurrent guard without risking overflow/undercount.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SleepLockCapacityError {
    /// Light-sleep inhibitor counter (`no_light`) is at `u16::MAX`.
    LightCounterFull,
    /// Deep-sleep inhibitor counter (`no_deep`) is at `u16::MAX`.
    DeepCounterFull,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
struct Counts {
    no_light: u16,
    no_deep: u16,
}

/// Cooperative, zero-allocation RAII sleep inhibitor for single-executor embedded runtimes.
#[derive(Debug, Default)]
pub struct SleepLock {
    counts: Cell<Counts>,
    deep_waker: RefCell<Option<Waker>>,
}

impl SleepLock {
    pub const fn new() -> Self {
        Self {
            counts: Cell::new(Counts {
                no_light: 0,
                no_deep: 0,
            }),
            deep_waker: RefCell::new(None),
        }
    }

    #[cfg(any(all(test, not(loom)), kani))]
    pub(crate) fn seed_counts_for_test(&self, no_light: u16, no_deep: u16) {
        self.counts.set(Counts { no_light, no_deep });
    }

    pub fn acquire_no_deep_sleep(&self) -> Result<SleepGuard<'_>, SleepLockCapacityError> {
        let mut c = self.counts.get();
        let Some(next) = c.no_deep.checked_add(1) else {
            return Err(SleepLockCapacityError::DeepCounterFull);
        };
        c.no_deep = next;
        self.counts.set(c);
        Ok(SleepGuard {
            lock: self,
            level: SleepLevel::Deep,
            _not_send: PhantomData,
        })
    }

    pub fn acquire_no_light_sleep(&self) -> Result<SleepGuard<'_>, SleepLockCapacityError> {
        let mut c = self.counts.get();
        let Some(next) = c.no_light.checked_add(1) else {
            return Err(SleepLockCapacityError::LightCounterFull);
        };
        c.no_light = next;
        self.counts.set(c);
        Ok(SleepGuard {
            lock: self,
            level: SleepLevel::Light,
            _not_send: PhantomData,
        })
    }

    /// Acquire a linear [`SleepLockToken`] inhibiting Deep Sleep that MUST be explicitly
    /// surrendered via [`SleepLockToken::release`] (trips a zero-release-cost drop-bomb
    /// in tests/debug/Kani if silently dropped).
    pub fn acquire_linear_no_deep_sleep(
        &self,
    ) -> Result<SleepLockToken<'_>, SleepLockCapacityError> {
        let mut c = self.counts.get();
        let Some(next) = c.no_deep.checked_add(1) else {
            return Err(SleepLockCapacityError::DeepCounterFull);
        };
        c.no_deep = next;
        self.counts.set(c);
        Ok(SleepLockToken {
            lock: self,
            level: SleepLevel::Deep,
            _not_send: PhantomData,
        })
    }

    /// Acquire a linear [`SleepLockToken`] inhibiting Light & Deep Sleep that MUST be
    /// explicitly surrendered via [`SleepLockToken::release`].
    pub fn acquire_linear_no_light_sleep(
        &self,
    ) -> Result<SleepLockToken<'_>, SleepLockCapacityError> {
        let mut c = self.counts.get();
        let Some(next) = c.no_light.checked_add(1) else {
            return Err(SleepLockCapacityError::LightCounterFull);
        };
        c.no_light = next;
        self.counts.set(c);
        Ok(SleepLockToken {
            lock: self,
            level: SleepLevel::Light,
            _not_send: PhantomData,
        })
    }

    pub fn can_light_sleep(&self) -> bool {
        self.counts.get().no_light == 0
    }

    pub fn can_deep_sleep(&self) -> bool {
        let c = self.counts.get();
        c.no_light == 0 && c.no_deep == 0
    }

    pub fn active_light_guards(&self) -> u16 {
        self.counts.get().no_light
    }

    pub fn active_deep_guards(&self) -> u16 {
        self.counts.get().no_deep
    }

    /// Zero-polling async wait until [`Self::can_deep_sleep`] becomes `true`.
    pub async fn wait_can_deep_sleep(&self) {
        poll_fn(|cx| {
            if self.can_deep_sleep() {
                Poll::Ready(())
            } else {
                *self.deep_waker.borrow_mut() = Some(cx.waker().clone());
                Poll::Pending
            }
        })
        .await;
    }

    fn release(&self, level: SleepLevel) {
        let mut c = self.counts.get();
        match level {
            SleepLevel::Light => c.no_light = c.no_light.saturating_sub(1),
            SleepLevel::Deep => c.no_deep = c.no_deep.saturating_sub(1),
        }
        self.counts.set(c);
        if c.no_light == 0 && c.no_deep == 0 {
            if let Some(w) = self.deep_waker.borrow_mut().take() {
                w.wake();
            }
        }
    }
}

/// Move-only `#[must_use]` RAII guard that releases a [`SleepLock`] hold on drop.
///
/// ```compile_fail
/// use miser::sleep_lock::SleepLock;
/// let lock = SleepLock::new();
/// let g = lock.acquire_no_deep_sleep().unwrap();
/// let _g2 = g.clone();
/// ```
///
/// Compiling twin:
/// ```
/// use miser::sleep_lock::SleepLock;
/// let lock = SleepLock::new();
/// {
///     let _g = lock.acquire_no_deep_sleep().unwrap();
///     assert!(lock.can_light_sleep());
///     assert!(!lock.can_deep_sleep());
/// }
/// assert!(lock.can_deep_sleep());
/// ```
#[must_use = "SleepGuard releases the sleep inhibition immediately if dropped"]
#[derive(Debug)]
pub struct SleepGuard<'a> {
    lock: &'a SleepLock,
    level: SleepLevel,
    _not_send: PhantomData<*mut ()>,
}

impl SleepGuard<'_> {
    pub const fn level(&self) -> SleepLevel {
        self.level
    }

    /// Explicitly release this sleep inhibition guard.
    #[inline]
    pub fn release(self) {
        drop(self);
    }
}

impl Drop for SleepGuard<'_> {
    fn drop(&mut self) {
        self.lock.release(self.level);
    }
}

/// Move-only (`!Clone`, `!Copy`) linear sleep-lock token that MUST be explicitly
/// surrendered via [`Self::release`].
///
/// In `test`, `debug_assertions`, and `kani` builds, dropping without calling `release()`
/// trips a linear drop-bomb assertion (0 B and zero runtime overhead in release builds).
///
/// ```compile_fail
/// use miser::sleep_lock::SleepLock;
/// fn require_clone<T: Clone>(_: T) {}
/// let lock = SleepLock::new();
/// let tok = lock.acquire_linear_no_deep_sleep().unwrap();
/// require_clone(tok);
/// ```
///
/// Compiling twin:
/// ```
/// use miser::sleep_lock::{SleepLevel, SleepLock};
/// let lock = SleepLock::new();
/// let tok = lock.acquire_linear_no_deep_sleep().unwrap();
/// assert_eq!(tok.level(), SleepLevel::Deep);
/// assert!(!lock.can_deep_sleep());
/// tok.release();
/// assert!(lock.can_deep_sleep());
/// ```
#[must_use = "SleepLockToken must be explicitly surrendered via release()"]
#[derive(Debug)]
pub struct SleepLockToken<'a> {
    lock: &'a SleepLock,
    level: SleepLevel,
    _not_send: PhantomData<*mut ()>,
}

impl SleepLockToken<'_> {
    pub const fn level(&self) -> SleepLevel {
        self.level
    }

    /// Explicitly release the sleep-lock hold and disarm the linear token.
    pub fn release(self) {
        self.lock.release(self.level);
        core::mem::forget(self);
    }
}

#[cfg(any(test, debug_assertions, kani))]
impl Drop for SleepLockToken<'_> {
    fn drop(&mut self) {
        panic!("SleepLockToken dropped without explicit release()!");
    }
}

/// Pure, zero-allocation duty-cycle and longest-hold tracker for high-energy
/// windows (e.g. `SleepLock` holds, radio continuous-RX windows, or TCP
/// session durations).
///
/// Time is injected via `now_ms: u64` so callers on MCUs, host tests, and
/// simulators share identical saturating accounting.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct ActiveWindowTracker {
    active_since_ms: Option<u64>,
    completed_total_ms: u64,
    completed_max_ms: u64,
    completed_windows: u32,
}

impl ActiveWindowTracker {
    pub const fn new() -> Self {
        Self {
            active_since_ms: None,
            completed_total_ms: 0,
            completed_max_ms: 0,
            completed_windows: 0,
        }
    }

    /// Marks the start of an active window at `now_ms`. Idempotent if a window
    /// is already open (preserves the original start timestamp).
    pub fn on_enter(&mut self, now_ms: u64) {
        if self.active_since_ms.is_none() {
            self.active_since_ms = Some(now_ms);
        }
    }

    /// Closes the current active window at `now_ms`, folding its duration into
    /// `total_active_ms` and `max_window_ms`. No-op if already idle.
    pub fn on_exit(&mut self, now_ms: u64) {
        if let Some(start) = self.active_since_ms.take() {
            let dur = now_ms.saturating_sub(start);
            self.completed_total_ms = self.completed_total_ms.saturating_add(dur);
            if dur > self.completed_max_ms {
                self.completed_max_ms = dur;
            }
            self.completed_windows = self.completed_windows.saturating_add(1);
        }
    }

    pub const fn is_active(&self) -> bool {
        self.active_since_ms.is_some()
    }

    /// Elapsed milliseconds of the currently open window (`0` when idle).
    pub const fn current_window_ms(&self, now_ms: u64) -> u64 {
        match self.active_since_ms {
            Some(start) => now_ms.saturating_sub(start),
            None => 0,
        }
    }

    /// Cumulative active milliseconds including any currently open window.
    pub const fn total_active_ms(&self, now_ms: u64) -> u64 {
        self.completed_total_ms
            .saturating_add(self.current_window_ms(now_ms))
    }

    /// Longest single active window in milliseconds, including any currently
    /// open window.
    pub const fn max_window_ms(&self, now_ms: u64) -> u64 {
        let cur = self.current_window_ms(now_ms);
        if cur > self.completed_max_ms {
            cur
        } else {
            self.completed_max_ms
        }
    }

    /// Number of completed (closed) active windows.
    pub const fn completed_windows(&self) -> u32 {
        self.completed_windows
    }
}

/// Hardware and runtime wakeability context used to mint a [`DeepSleepPermit`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct DeepSleepWakeContext {
    /// Highest valid GPIO pin number capable of deep-sleep wake on this MCU
    /// (e.g., `47` on nRF52840, `21` on ESP32-C3 / ESP32-S3 RTC_GPIO).
    pub max_wake_pin: u8,
    /// `true` if this MCU supports timed RTC wakeup from deep sleep
    /// (`true` on ESP32, `false` on nRF52840 System OFF).
    pub timer_wake_capable: bool,
    /// `true` if a protocol or application timer is armed for wakeup.
    pub timer_armed: bool,
    /// `true` if an autonomous subsystem (e.g., LoRa radio RX) remains powered
    /// during sleep and can assert a `WakePinKind::PoweredSubsystem` pin.
    pub autonomous_subsys_awake: bool,
    /// `true` when the caller intends an explicit external power-latch shutdown
    /// rather than a wakeable deep sleep.
    pub allow_power_latch_shutdown: bool,
}

impl DeepSleepWakeContext {
    /// Convenience constructor for wakeable deep sleep (`allow_power_latch_shutdown = false`).
    pub const fn wakeable(
        max_wake_pin: u8,
        timer_wake_capable: bool,
        timer_armed: bool,
        autonomous_subsys_awake: bool,
    ) -> Self {
        Self {
            max_wake_pin,
            timer_wake_capable,
            timer_armed,
            autonomous_subsys_awake,
            allow_power_latch_shutdown: false,
        }
    }
}

/// Reason why [`DeepSleepPermit::try_new`] refused deep-sleep entry.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DeepSleepDenyReason {
    /// One or more [`SleepGuard`] holds (`Light` or `Deep`) are active on [`SleepLock`].
    SleepLocked,
    /// A timer is armed (`timer_armed == true`), but this MCU cannot timer-wake from deep sleep.
    TimerWakeUnsupported,
    /// No live wake source is configured (and no permitted power-latch shutdown applies).
    NoWakeSource,
}

/// Move-only `#[must_use]` capability token proving that deep sleep is unlocked and
/// wakeable (or an explicitly permitted power-latch shutdown).
///
/// Private fields prevent forging a permit outside [`DeepSleepPermit::try_new`], and
/// omitting `Clone`/`Copy` prevents reusing a stale permit after re-acquiring a [`SleepGuard`].
///
/// ```compile_fail
/// use miser::sleep_lock::{DeepSleepPermit, DeepSleepWakeContext, SleepLock};
/// use miser::sleep_plan::SleepPinPlan;
/// fn require_clone<T: Clone>(_: T) {}
/// let lock = SleepLock::new();
/// let plan = SleepPinPlan::empty();
/// let ctx = DeepSleepWakeContext::wakeable(21, true, true, false);
/// let permit = DeepSleepPermit::try_new(&lock, &plan, ctx).unwrap();
/// require_clone(permit);
/// ```
///
/// ```compile_fail
/// use miser::sleep_lock::DeepSleepPermit;
/// let _forged = DeepSleepPermit { timer_armed: false, max_wake_pin: 21, _sealed: () };
/// ```
///
/// Compiling twin:
/// ```
/// use miser::sleep_lock::{DeepSleepDenyReason, DeepSleepPermit, DeepSleepWakeContext, SleepLock};
/// use miser::sleep_plan::SleepPinPlan;
/// let lock = SleepLock::new();
/// let plan = SleepPinPlan::empty();
/// let ctx = DeepSleepWakeContext::wakeable(21, true, true, false);
/// let permit = DeepSleepPermit::try_new(&lock, &plan, ctx).unwrap();
/// assert!(permit.timer_armed());
/// assert_eq!(permit.max_wake_pin(), 21);
/// let _guard = lock.acquire_no_deep_sleep().unwrap();
/// assert_eq!(
///     DeepSleepPermit::try_new(&lock, &plan, ctx).unwrap_err(),
///     DeepSleepDenyReason::SleepLocked
/// );
/// ```
#[must_use = "DeepSleepPermit proves deep sleep is wakeable and unlocked"]
#[derive(Debug)]
pub struct DeepSleepPermit {
    timer_armed: bool,
    max_wake_pin: u8,
    _sealed: (),
}

impl DeepSleepPermit {
    /// Mint a [`DeepSleepPermit`] strictly when:
    /// 1. `lock.can_deep_sleep()` is `true` (no `Light` or `Deep` guards held),
    /// 2. `!ctx.timer_armed || ctx.timer_wake_capable`, and
    /// 3. `plan.can_enter_wakeable_deep_sleep_for_max_pin(...)` is `true`, OR
    ///    `ctx.allow_power_latch_shutdown && plan.can_release_power_latch()`.
    pub fn try_new(
        lock: &SleepLock,
        plan: &SleepPinPlan,
        ctx: DeepSleepWakeContext,
    ) -> Result<Self, DeepSleepDenyReason> {
        if !lock.can_deep_sleep() {
            return Err(DeepSleepDenyReason::SleepLocked);
        }
        if ctx.timer_armed && !ctx.timer_wake_capable {
            return Err(DeepSleepDenyReason::TimerWakeUnsupported);
        }
        let wakeable = plan.can_enter_wakeable_deep_sleep_for_max_pin(
            ctx.max_wake_pin,
            ctx.timer_wake_capable,
            ctx.timer_armed,
            ctx.autonomous_subsys_awake,
        );
        let latch_ok = ctx.allow_power_latch_shutdown && plan.can_release_power_latch();
        if !wakeable && !latch_ok {
            return Err(DeepSleepDenyReason::NoWakeSource);
        }
        Ok(Self {
            timer_armed: ctx.timer_armed,
            max_wake_pin: ctx.max_wake_pin,
            _sealed: (),
        })
    }

    /// Whether a wakeup timer was armed when this permit was minted.
    #[inline]
    pub const fn timer_armed(&self) -> bool {
        self.timer_armed
    }

    /// Maximum wake-capable GPIO pin validated when this permit was minted.
    #[inline]
    pub const fn max_wake_pin(&self) -> u8 {
        self.max_wake_pin
    }
}
