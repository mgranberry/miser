//! RAII exclusive ownership leases with `#![forbid(unsafe_code)]`.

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
            match self.state.compare_exchange(
                cur,
                next_state,
                Ordering::AcqRel,
                Ordering::Acquire,
            ) {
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
        let _ = self.state.compare_exchange(
            expected,
            unlocked,
            Ordering::AcqRel,
            Ordering::Acquire,
        );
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
