//! RAII exclusive ownership leases, linear [`LeaseSlot<L>`], and timed [`WindowLease<K, L>`]
//! (`#![no_std]`, `#![forbid(unsafe_code)]`).
//!
//! ## Which primitive should I use?
//! - **Timed hardware/radio/rail lease with fallible close/reap**: [`WindowLease::idle()`] +
//!   [`WindowLease::open_until(until_ms, key, push_timer, open)`](WindowLease::open_until)
//!   *(note: `until_ms` first, `key` second; `open` returns `Result<L, (ArmedTimerGuard<K>, E)>`)*,
//!   [`WindowLease::close_if_due`], [`WindowLease::poll_reap`], [`WindowLease::force_close`].
//! - **Non-timed linear token slot (bans bare `*slot = None`)**: [`LeaseSlot::empty()`] +
//!   [`LeaseSlot::install_empty`] / [`LeaseSlot::take_for_reap`].
//! - **Exclusive bus/peripheral borrow**: [`ExclusiveOwner`] / [`LocalExclusiveOwner`] /
//!   [`PortableExclusiveOwner`] / [`AtomicSlotGuard`].
//!
//! ```
//! use miser::lease::{WindowLease, WindowOpenError};
//!
//! let mut win: WindowLease<u8, u32> = WindowLease::idle();
//! win.open_until::<()>(500, 1, |_, _| true, |g| { let _ = g.consume(); Ok(7) }).unwrap();
//! assert_eq!(win.active_key(), Some(1));
//! assert!(win.close_if_due(500, 1, |lease| { assert_eq!(lease, 7); Ok(()) }));
//! assert!(win.is_idle());
//! ```

use crate::handoff::SleepHold;
use crate::timer::ArmedTimerGuard;
use core::cell::Cell;
use core::marker::PhantomData;
#[cfg(target_has_atomic = "32")]
use core::num::NonZeroU32;
use core::ops::{Deref, DerefMut};

#[cfg(all(target_has_atomic = "32", not(all(test, loom))))]
use core::sync::atomic::{AtomicU32, Ordering};
#[cfg(all(target_has_atomic = "32", all(test, loom)))]
use loom::sync::atomic::{AtomicU32, Ordering};

/// Single-task interior-mutable exclusive owner backed by `Cell<Option<T>>` (zero `unsafe`).
pub struct ExclusiveOwner<T> {
    slot: Cell<Option<T>>,
}

impl<T> ExclusiveOwner<T> {
    pub const fn new(value: T) -> Self {
        Self {
            slot: Cell::new(Some(value)),
        }
    }

    pub fn is_leased(&self) -> bool {
        let taken = self.slot.take();
        let leased = taken.is_none();
        self.slot.set(taken);
        leased
    }

    pub fn try_lease(&self) -> Option<OwnerLease<'_, T>> {
        let value = self.slot.take()?;
        Some(OwnerLease {
            owner: self,
            value: Some(value),
        })
    }
}

/// Move-only RAII lease guard returned by [`ExclusiveOwner::try_lease`].
///
/// ```compile_fail
/// use miser::lease::OwnerLease;
/// fn require_clone<T: Clone>(_: T) {}
/// fn dup<'a>(g: OwnerLease<'a, u8>) {
///     require_clone(g);
/// }
/// ```
///
/// Compiling twin:
/// ```
/// use miser::lease::ExclusiveOwner;
/// let owner = ExclusiveOwner::new(5u8);
/// {
///     let mut g = owner.try_lease().unwrap();
///     *g = 9;
/// }
/// assert_eq!(*owner.try_lease().unwrap(), 9);
/// ```
#[must_use = "dropping an OwnerLease immediately releases exclusive ownership"]
pub struct OwnerLease<'a, T> {
    owner: &'a ExclusiveOwner<T>,
    value: Option<T>,
}

impl<T> Deref for OwnerLease<'_, T> {
    type Target = T;
    fn deref(&self) -> &Self::Target {
        match self.value.as_ref() {
            Some(v) => v,
            None => unreachable!("OwnerLease holds value until Drop"),
        }
    }
}

impl<T> DerefMut for OwnerLease<'_, T> {
    fn deref_mut(&mut self) -> &mut Self::Target {
        match self.value.as_mut() {
            Some(v) => v,
            None => unreachable!("OwnerLease holds value until Drop"),
        }
    }
}

impl<T> Drop for OwnerLease<'_, T> {
    fn drop(&mut self) {
        if let Some(value) = self.value.take() {
            self.owner.slot.set(Some(value));
        }
    }
}

/// Explicit single-executor exclusive owner whose lease is statically `!Send` and `!Sync`.
///
/// ```compile_fail
/// use miser::lease::LocalExclusiveOwner;
/// fn require_send<T: Send>(_: T) {}
/// let owner = LocalExclusiveOwner::new(7u8);
/// let lease = owner.try_lease().unwrap();
/// require_send(lease);
/// ```
///
/// Compiling twin:
/// ```
/// use miser::lease::LocalExclusiveOwner;
/// let owner = LocalExclusiveOwner::new(7u8);
/// {
///     let mut lease = owner.try_lease().unwrap();
///     *lease = 9;
/// }
/// assert!(!owner.is_leased());
/// ```
pub struct LocalExclusiveOwner<T> {
    inner: ExclusiveOwner<T>,
    _not_send_sync: PhantomData<*mut ()>,
}

impl<T> LocalExclusiveOwner<T> {
    pub const fn new(value: T) -> Self {
        Self {
            inner: ExclusiveOwner::new(value),
            _not_send_sync: PhantomData,
        }
    }

    pub fn is_leased(&self) -> bool {
        self.inner.is_leased()
    }

    pub fn try_lease(&self) -> Option<LocalOwnerLease<'_, T>> {
        let lease = self.inner.try_lease()?;
        Some(LocalOwnerLease {
            lease,
            _not_send_sync: PhantomData,
        })
    }
}

#[must_use = "dropping an OwnerLease immediately releases exclusive ownership"]
pub struct LocalOwnerLease<'a, T> {
    lease: OwnerLease<'a, T>,
    _not_send_sync: PhantomData<*mut ()>,
}

impl<T> Deref for LocalOwnerLease<'_, T> {
    type Target = T;
    fn deref(&self) -> &Self::Target {
        &self.lease
    }
}

impl<T> DerefMut for LocalOwnerLease<'_, T> {
    fn deref_mut(&mut self) -> &mut Self::Target {
        &mut self.lease
    }
}

/// `Send + Sync`-compatible exclusive owner enforced by Rust `&mut` borrow lifetimes.
///
/// ```compile_fail
/// use miser::lease::PortableExclusiveOwner;
/// let mut owner = PortableExclusiveOwner::new(42u32);
/// let mut first = owner.try_lease().unwrap();
/// let _second = owner.try_lease();
/// *first = 99;
/// ```
///
/// Compiling twin:
/// ```
/// use miser::lease::PortableExclusiveOwner;
/// let mut owner = PortableExclusiveOwner::new(42u32);
/// {
///     let mut first = owner.try_lease().unwrap();
///     *first = 99;
/// }
/// assert_eq!(*owner.try_lease().unwrap(), 99);
/// ```
pub struct PortableExclusiveOwner<T> {
    value: T,
    leased: bool,
}

impl<T> PortableExclusiveOwner<T> {
    pub const fn new(value: T) -> Self {
        Self {
            value,
            leased: false,
        }
    }

    pub const fn is_leased(&self) -> bool {
        self.leased
    }

    pub fn try_lease(&mut self) -> Option<PortableOwnerLease<'_, T>> {
        if self.leased {
            return None;
        }
        self.leased = true;
        Some(PortableOwnerLease { owner: self })
    }
}

#[must_use = "dropping an OwnerLease immediately releases exclusive ownership"]
pub struct PortableOwnerLease<'a, T> {
    owner: &'a mut PortableExclusiveOwner<T>,
}

impl<T> Deref for PortableOwnerLease<'_, T> {
    type Target = T;
    fn deref(&self) -> &Self::Target {
        &self.owner.value
    }
}

impl<T> DerefMut for PortableOwnerLease<'_, T> {
    fn deref_mut(&mut self) -> &mut Self::Target {
        &mut self.owner.value
    }
}

impl<T> Drop for PortableOwnerLease<'_, T> {
    fn drop(&mut self) {
        self.owner.leased = false;
    }
}

/// Maximum 31-bit generation value stored in [`AtomicSlotGuard`] before wrapping to `1`.
#[cfg(target_has_atomic = "32")]
pub const MAX_ATOMIC_SLOT_GENERATION: u32 = 0x7FFF_FFFF;

/// Cross-task / cross-thread / ISR-safe `#![forbid(unsafe_code)]` generation-fenced exclusive
/// slot guard backed by a single `AtomicU32` (`bit 0 = locked`, `bits 1..32 = generation`).
///
/// ```compile_fail
/// use miser::lease::AtomicSlotGuard;
/// let guard = AtomicSlotGuard::new();
/// let lease = guard.try_acquire().unwrap();
/// let _dup = lease.clone();
/// ```
///
/// Compiling twin:
/// ```
/// use miser::lease::AtomicSlotGuard;
/// let guard = AtomicSlotGuard::new();
/// let g1 = {
///     let lease = guard.try_acquire().unwrap();
///     assert!(guard.is_leased());
///     assert!(guard.try_acquire().is_none());
///     assert!(guard.is_generation_active(lease.generation()));
///     lease.generation()
/// };
/// assert!(!guard.is_leased());
/// assert!(!guard.is_generation_active(g1));
/// ```
#[cfg(target_has_atomic = "32")]
#[derive(Debug)]
pub struct AtomicSlotGuard {
    state: AtomicU32,
}

#[cfg(all(target_has_atomic = "32", not(all(test, loom))))]
impl Default for AtomicSlotGuard {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(target_has_atomic = "32")]
impl AtomicSlotGuard {
    #[cfg(not(all(test, loom)))]
    pub const fn new() -> Self {
        Self {
            state: AtomicU32::new(0),
        }
    }

    #[cfg(all(test, loom))]
    pub fn new() -> Self {
        Self {
            state: AtomicU32::new(0),
        }
    }

    #[cfg(kani)]
    pub(crate) const fn with_generation_for_proof(generation: u32) -> Self {
        Self {
            state: AtomicU32::new((generation & MAX_ATOMIC_SLOT_GENERATION) << 1),
        }
    }

    pub fn is_leased(&self) -> bool {
        (self.state.load(Ordering::Acquire) & 1) != 0
    }

    pub fn is_generation_active(&self, generation: NonZeroU32) -> bool {
        let cur = self.state.load(Ordering::Acquire);
        (cur & 1) != 0 && (cur >> 1) == generation.get()
    }

    pub fn try_acquire(&self) -> Option<AtomicSlotLease<'_>> {
        let mut cur = self.state.load(Ordering::Acquire);
        loop {
            if (cur & 1) != 0 {
                return None;
            }
            let prev_gen = cur >> 1;
            let next_gen = if prev_gen >= MAX_ATOMIC_SLOT_GENERATION {
                1
            } else {
                prev_gen + 1
            };
            let next_state = (next_gen << 1) | 1;
            match self
                .state
                .compare_exchange(cur, next_state, Ordering::AcqRel, Ordering::Acquire)
            {
                Ok(_) => {
                    let nz = match NonZeroU32::new(next_gen) {
                        Some(v) => v,
                        None => unreachable!("next_gen is normalized to 1..=0x7FFF_FFFF"),
                    };
                    return Some(AtomicSlotLease {
                        guard: self,
                        generation: nz,
                    });
                }
                Err(actual) => cur = actual,
            }
        }
    }

    fn release_generation(&self, generation: NonZeroU32) {
        let expected = (generation.get() << 1) | 1;
        let unlocked = generation.get() << 1;
        let _ =
            self.state
                .compare_exchange(expected, unlocked, Ordering::AcqRel, Ordering::Acquire);
    }
}

/// Move-only `#[must_use]` RAII lease returned by [`AtomicSlotGuard::try_acquire`].
#[cfg(target_has_atomic = "32")]
#[must_use = "dropping an AtomicSlotLease immediately releases exclusive slot ownership"]
#[derive(Debug)]
pub struct AtomicSlotLease<'a> {
    guard: &'a AtomicSlotGuard,
    generation: NonZeroU32,
}

#[cfg(target_has_atomic = "32")]
impl AtomicSlotLease<'_> {
    pub const fn generation(&self) -> NonZeroU32 {
        self.generation
    }
}

#[cfg(target_has_atomic = "32")]
impl Drop for AtomicSlotLease<'_> {
    fn drop(&mut self) {
        self.guard.release_generation(self.generation);
    }
}

/// Private-field lease holder banning bare `*slot = None` drops (closing Rust's affine-drop hole).
///
/// In `test`, `debug_assertions`, and `kani` builds, dropping an occupied `LeaseSlot` without
/// explicitly calling [`Self::take_for_reap`] panics immediately (zero release binary cost).
///
/// Directly clearing the private `inner` field fails to compile:
/// ```compile_fail
/// use miser::lease::LeaseSlot;
/// let mut slot = LeaseSlot::occupied(7u8);
/// slot.inner = None;
/// ```
///
/// Compiling twin (explicit extraction via `take_for_reap`):
/// ```
/// use miser::lease::LeaseSlot;
/// let mut slot = LeaseSlot::occupied(7u8);
/// assert_eq!(slot.take_for_reap(), Some(7u8));
/// ```
#[derive(Debug, PartialEq, Eq)]
pub struct LeaseSlot<L> {
    inner: Option<L>,
}

impl<L> Default for LeaseSlot<L> {
    fn default() -> Self {
        Self::empty()
    }
}

impl<L> LeaseSlot<L> {
    pub const fn empty() -> Self {
        Self { inner: None }
    }

    pub const fn occupied(lease: L) -> Self {
        Self { inner: Some(lease) }
    }

    pub const fn is_occupied(&self) -> bool {
        self.inner.is_some()
    }

    pub const fn is_empty(&self) -> bool {
        self.inner.is_none()
    }

    pub const fn as_ref(&self) -> Option<&L> {
        self.inner.as_ref()
    }

    pub fn as_mut(&mut self) -> Option<&mut L> {
        self.inner.as_mut()
    }

    /// Install `lease` only when empty; returns `Err(lease)` unchanged if already occupied.
    pub fn install_empty(&mut self, lease: L) -> Result<(), L> {
        if self.inner.is_some() {
            return Err(lease);
        }
        self.inner = Some(lease);
        Ok(())
    }

    /// Extract the live lease so the caller can explicitly reap/restore its hardware state.
    #[must_use = "extracted lease must be reaped or re-installed"]
    pub fn take_for_reap(&mut self) -> Option<L> {
        self.inner.take()
    }

    /// Replace any previously stored lease and return the displaced lease so it cannot drop silently.
    #[must_use = "any replaced lease must be explicitly reaped"]
    pub fn replace_after_reap(&mut self, next: L) -> Option<L> {
        self.inner.replace(next)
    }
}

#[cfg(any(test, debug_assertions, kani))]
impl<L> Drop for LeaseSlot<L> {
    fn drop(&mut self) {
        if let Some(v) = self.inner.take() {
            // Disarm any inner linear drop-bomb before panicking so dropping an occupied
            // `LeaseSlot<Bomb>` unwinds cleanly instead of double-panicking (`SIGABRT`).
            core::mem::forget(v);
            panic!("LeaseSlot dropped while occupied — call take_for_reap() before dropping");
        }
    }
}

/// Typed failure returned by [`WindowLease::open_until`] with zero state mutation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum WindowOpenError<E> {
    /// Window is already `Open` or `PendingReap`.
    Busy,
    /// Host timer queue rejected the pre-armed close timer before `open` ran.
    CloseTimerRejected,
    /// `open` failed after pre-arming the close timer; the `ArmedTimerGuard` was auto-disarmed.
    OpenFailed(E),
}

/// A half-open time span `[start_ms, start_ms + duration_ms + guard_ms)` checked
/// against a [`WindowLease`] deadline (`until_ms`).
///
/// Named fields prevent callers from transposing `start_ms`, `duration_ms`, and `guard_ms`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct WindowSpan {
    /// Start timestamp of the operation in milliseconds.
    pub start_ms: u64,
    /// Active duration of the operation in milliseconds.
    pub duration_ms: u64,
    /// Trailing safety/turnaround guard margin in milliseconds.
    pub guard_ms: u64,
}

impl WindowSpan {
    /// Returns `true` iff `start_ms < until_ms`, `start_ms + duration_ms + guard_ms` does not
    /// overflow `u64`, and `end_ms <= until_ms` (i.e. the half-open span `[start_ms, end_ms)`
    /// starts strictly before `until_ms` and finishes at or before `until_ms`).
    ///
    /// Returns `false` if `start_ms >= until_ms`, on any `u64` addition overflow, or if
    /// `end_ms > until_ms`.
    #[must_use]
    pub const fn fits_until(self, until_ms: u64) -> bool {
        if self.start_ms >= until_ms {
            return false;
        }
        let Some(after_dur) = self.start_ms.checked_add(self.duration_ms) else {
            return false;
        };
        let Some(end_ms) = after_dur.checked_add(self.guard_ms) else {
            return false;
        };
        end_ms <= until_ms
    }
}

#[derive(Debug, PartialEq, Eq)]
enum WindowPhase<K, L> {
    Idle,
    Open {
        until_ms: u64,
        key: K,
        lease: LeaseSlot<L>,
    },
    PendingReap {
        lease: LeaseSlot<L>,
    },
}

/// Self-closing timed resource window composing [`ArmedTimerGuard`] and [`LeaseSlot`].
///
/// Guarantees:
/// 1. Pre-arms the close timer *before* calling `open(guard)`, auto-disarming `guard` if `open` fails.
/// 2. Fences early, stale-key, and duplicate close callbacks.
/// 3. Retains `PendingReap(L)` (and `SleepHold::HoldWarmSram`) if `reap` fails under backpressure,
///    retrying cleanly via [`Self::poll_reap`].
/// 4. Trips the debug/test/Kani linear drop-bomb if dropped while `Open` or `PendingReap`.
///
/// # When to use
/// - Any Layer-2 timed radio RX window, PHY lease, sensor rail, or temporary clock/sleep hold
///   whose teardown (`reap`) can fail when an output command queue is full.
///
/// # Examples
///
/// Pre-armed window surviving backpressure during teardown (`PendingReap` -> `poll_reap`):
/// ```
/// use miser::handoff::SleepHold;
/// use miser::lease::{WindowLease, WindowOpenError};
///
/// #[derive(Debug, PartialEq, Eq)]
/// struct RadioRxLease(u8);
///
/// let mut win: WindowLease<u32, RadioRxLease> = WindowLease::idle();
///
/// // 1. Close timer pre-armed at 1_000 ms for burst 7 before opening the RX lease:
/// win.open_until(
///     1_000,
///     7,
///     |at, id| at == 1_000 && id == 7,
///     |guard| {
///         let (_at, _id) = guard.consume();
///         Ok::<_, (_, ())>(RadioRxLease(3))
///     },
/// )
/// .unwrap();
///
/// // 2. Early or wrong-burst close callbacks are ignored:
/// assert!(!win.close_if_due(999, 7, |_| Ok(())));
/// assert!(!win.close_if_due(1_000, 6, |_| Ok(())));
///
/// // 3. Due at 1_000 ms, but output queue is full so restoring base RX fails -> `PendingReap`:
/// assert!(!win.close_if_due(1_000, 7, Err));
/// assert!(win.is_pending_reap());
/// assert_eq!(win.sleep_hold(), SleepHold::HoldWarmSram);
///
/// // 4. Next maintenance poll drains `PendingReap` once the queue has room:
/// let mut restored_phy = None;
/// assert_eq!(
///     win.poll_reap(|lease| { restored_phy = Some(lease.0); Ok(()) }),
///     SleepHold::Idle,
/// );
/// assert_eq!(restored_phy, Some(3));
/// assert!(win.is_idle());
/// ```
///
/// Cloning a `WindowLease` fails to compile (`!Clone`):
/// ```compile_fail
/// use miser::lease::WindowLease;
/// fn require_clone<T: Clone>(_: T) {}
/// let win: WindowLease<u8, u16> = WindowLease::idle();
/// require_clone(win);
/// ```
///
/// Compiling twin (`open_until` -> `close_if_due`):
/// ```
/// use miser::lease::WindowLease;
/// let mut win: WindowLease<u8, u16> = WindowLease::idle();
/// win.open_until(500, 1, |_, _| true, |g| { let _ = g.consume(); Ok::<_, (_, ())>(42u16) }).unwrap();
/// assert!(win.close_if_due(500, 1, |lease| { assert_eq!(lease, 42); Ok(()) }));
/// assert!(win.is_idle());
/// ```
#[derive(Debug, PartialEq, Eq)]
pub struct WindowLease<K, L> {
    phase: WindowPhase<K, L>,
}

impl<K, L> Default for WindowLease<K, L> {
    fn default() -> Self {
        Self::idle()
    }
}

impl<K, L> WindowLease<K, L> {
    pub const fn idle() -> Self {
        Self {
            phase: WindowPhase::Idle,
        }
    }

    pub const fn is_idle(&self) -> bool {
        matches!(self.phase, WindowPhase::Idle)
    }

    pub const fn is_open(&self) -> bool {
        matches!(self.phase, WindowPhase::Open { .. })
    }

    pub const fn is_pending_reap(&self) -> bool {
        matches!(self.phase, WindowPhase::PendingReap { .. })
    }

    pub const fn until_ms(&self) -> Option<u64> {
        match self.phase {
            WindowPhase::Open { until_ms, .. } => Some(until_ms),
            _ => None,
        }
    }

    /// Returns `true` iff this window is currently `Open` and `span` fits completely
    /// before its `until_ms` deadline (`span.fits_until(until_ms)`).
    ///
    /// Returns `false` when `Idle`, `PendingReap`, on `u64` overflow, or if
    /// `span.start_ms + span.duration_ms + span.guard_ms > until_ms`.
    #[must_use]
    pub const fn fits_span(&self, span: WindowSpan) -> bool {
        match self.phase {
            WindowPhase::Open { until_ms, .. } => span.fits_until(until_ms),
            WindowPhase::Idle | WindowPhase::PendingReap { .. } => false,
        }
    }

    /// Extend an `Open` window's deadline up to `hard_ceiling_ms` (`new_until_ms.min(hard_ceiling_ms)`).
    ///
    /// - Returns `false` without mutating the window if not `Open`, if the window has already
    ///   reached/passed its current deadline (`now_ms >= cur_until`), if the ceiling-clamped
    ///   target is not strictly later than `cur_until`, or if `send(target, new_key)` rejects
    ///   (leaving the existing `Open` window and its original deadline/key intact).
    /// - Returns `true` and updates `(until_ms, key)` only after `send` accepts.
    pub fn renew_until(
        &mut self,
        now_ms: u64,
        new_until_ms: u64,
        hard_ceiling_ms: u64,
        new_key: K,
        send: impl FnOnce(u64, K) -> bool,
    ) -> bool
    where
        K: Copy,
    {
        let WindowPhase::Open { until_ms, key, .. } = &mut self.phase else {
            return false;
        };
        if now_ms >= *until_ms {
            return false;
        }
        let target = new_until_ms.min(hard_ceiling_ms);
        if target <= *until_ms {
            return false;
        }
        if !send(target, new_key) {
            return false;
        }
        *until_ms = target;
        *key = new_key;
        true
    }

    pub fn lease(&self) -> Option<&L> {
        match &self.phase {
            WindowPhase::Open { lease, .. } | WindowPhase::PendingReap { lease } => lease.as_ref(),
            WindowPhase::Idle => None,
        }
    }

    pub fn lease_mut(&mut self) -> Option<&mut L> {
        match &mut self.phase {
            WindowPhase::Open { lease, .. } | WindowPhase::PendingReap { lease } => lease.as_mut(),
            WindowPhase::Idle => None,
        }
    }

    /// `SleepHold::Idle` only when `Idle`; both `Open` and `PendingReap` hold `WarmSleep` SRAM.
    pub const fn sleep_hold(&self) -> SleepHold {
        match self.phase {
            WindowPhase::Idle => SleepHold::Idle,
            WindowPhase::Open { .. } | WindowPhase::PendingReap { .. } => SleepHold::HoldWarmSram,
        }
    }

    /// Retry reaping a `PendingReap` lease and return the updated [`SleepHold`].
    pub fn poll_reap(&mut self, reap: impl FnOnce(L) -> Result<(), L>) -> SleepHold {
        let WindowPhase::PendingReap { lease } = &mut self.phase else {
            return self.sleep_hold();
        };
        let Some(live) = lease.take_for_reap() else {
            self.phase = WindowPhase::Idle;
            return SleepHold::Idle;
        };
        match reap(live) {
            Ok(()) => self.phase = WindowPhase::Idle,
            Err(retry_lease) => {
                let _ = lease.install_empty(retry_lease);
            }
        }
        self.sleep_hold()
    }

    /// Attempt to close/reap immediately from `Open` or `PendingReap` (returns `true` if now `Idle`).
    pub fn force_close(&mut self, reap: impl FnOnce(L) -> Result<(), L>) -> bool {
        let live = match &mut self.phase {
            WindowPhase::Idle => return true,
            WindowPhase::Open { lease, .. } | WindowPhase::PendingReap { lease } => {
                lease.take_for_reap()
            }
        };
        let Some(live) = live else {
            self.phase = WindowPhase::Idle;
            return true;
        };
        match reap(live) {
            Ok(()) => {
                self.phase = WindowPhase::Idle;
                true
            }
            Err(retry_lease) => {
                self.phase = WindowPhase::PendingReap {
                    lease: LeaseSlot::occupied(retry_lease),
                };
                false
            }
        }
    }

    /// Infallible teardown for `cold_boot()` / `reset()` paths.
    pub fn force_close_infallible(&mut self, reap: impl FnOnce(L)) {
        let live = match &mut self.phase {
            WindowPhase::Idle => return,
            WindowPhase::Open { lease, .. } | WindowPhase::PendingReap { lease } => {
                lease.take_for_reap()
            }
        };
        self.phase = WindowPhase::Idle;
        if let Some(live) = live {
            reap(live);
        }
    }
}

impl<K: Copy + Eq, L> WindowLease<K, L> {
    pub const fn active_key(&self) -> Option<K> {
        match self.phase {
            WindowPhase::Open { key, .. } => Some(key),
            _ => None,
        }
    }

    /// Pre-arm close timer `(until_ms, key)` and only then call `open(guard)`.
    ///
    /// If `open` returns `Err((guard, err))`, `guard` is automatically disarmed via
    /// `disarm_on_rollback()` and the window stays `Idle`.
    pub fn open_until<E>(
        &mut self,
        until_ms: u64,
        key: K,
        push_close_timer: impl FnOnce(u64, K) -> bool,
        open: impl FnOnce(ArmedTimerGuard<K>) -> Result<L, (ArmedTimerGuard<K>, E)>,
    ) -> Result<(), WindowOpenError<E>> {
        if !self.is_idle() {
            return Err(WindowOpenError::Busy);
        }
        let Some(guard) = ArmedTimerGuard::arm_timer(until_ms, key, push_close_timer) else {
            return Err(WindowOpenError::CloseTimerRejected);
        };
        match open(guard) {
            Ok(lease) => {
                self.phase = WindowPhase::Open {
                    until_ms,
                    key,
                    lease: LeaseSlot::occupied(lease),
                };
                Ok(())
            }
            Err((guard, err)) => {
                guard.disarm_on_rollback();
                Err(WindowOpenError::OpenFailed(err))
            }
        }
    }

    /// Ergonomic helper to open a window with an already-constructed `lease` payload and
    /// deadline `(until_ms, key)`, consuming the pre-armed [`ArmedTimerGuard`] automatically.
    ///
    /// On `Busy` or `CloseTimerRejected`, returns `Err((err, lease))` without dropping `lease`
    /// (safe for linear drop-bomb tokens) and without mutating the window.
    pub fn open_until_with(
        &mut self,
        until_ms: u64,
        key: K,
        lease: L,
        push_close_timer: impl FnOnce(u64, K) -> bool,
    ) -> Result<(), (WindowOpenError<core::convert::Infallible>, L)> {
        if !self.is_idle() {
            return Err((WindowOpenError::Busy, lease));
        }
        let Some(guard) = ArmedTimerGuard::arm_timer(until_ms, key, push_close_timer) else {
            return Err((WindowOpenError::CloseTimerRejected, lease));
        };
        let _ = guard.consume();
        self.phase = WindowPhase::Open {
            until_ms,
            key,
            lease: LeaseSlot::occupied(lease),
        };
        Ok(())
    }

    /// Close the window if `Open` with matching `key` and `now_ms >= until_ms`.
    ///
    /// Returns `true` iff the close callback was accepted and `reap` succeeded (`Idle`).
    /// If `reap` returns `Err(lease)`, retains `PendingReap(lease)` for [`Self::poll_reap`]
    /// and returns `false`.
    #[must_use]
    pub fn close_if_due(
        &mut self,
        now_ms: u64,
        key: K,
        reap: impl FnOnce(L) -> Result<(), L>,
    ) -> bool {
        let is_due = matches!(
            self.phase,
            WindowPhase::Open {
                until_ms,
                key: active_key,
                ..
            } if active_key == key && now_ms >= until_ms
        );
        if !is_due {
            return false;
        }
        self.force_close(reap)
    }
}
