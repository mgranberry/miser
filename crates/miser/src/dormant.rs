//! Dormant peripheral guards (`OD-192`), rail power gates, and idle-leak auditing.

use core::ops::{Deref, DerefMut};

/// Sleep/wake hook contract implemented by family HAL adapters (`Qspi`, `Spim`, `Saadc`,
/// `Twim`, `Uarte`, `Tsens`).
pub trait PeripheralDormancy<P> {
    fn sleep(&mut self, peripheral: &mut P);
    fn wake(&mut self, peripheral: &mut P);
}

/// Keeps a peripheral asleep at rest and automatically returns it to sleep when
/// [`ActivePeripheral`] drops.
///
/// ```compile_fail
/// use miser::dormant::{DormantPeripheral, PeripheralDormancy};
/// struct MockDev(u8);
/// struct Hook;
/// impl PeripheralDormancy<MockDev> for Hook {
///     fn sleep(&mut self, _: &mut MockDev) {}
///     fn wake(&mut self, _: &mut MockDev) {}
/// }
/// let mut dp = DormantPeripheral::<MockDev, Hook, false>::new(MockDev(0), Hook);
/// let mut active = dp.wake();
/// assert!(!dp.is_sleeping());
/// active.0 = 1;
/// ```
///
/// Compiling twin:
/// ```
/// use miser::dormant::{DormantPeripheral, PeripheralDormancy};
/// struct MockDev(u8);
/// struct Hook;
/// impl PeripheralDormancy<MockDev> for Hook {
///     fn sleep(&mut self, _: &mut MockDev) {}
///     fn wake(&mut self, _: &mut MockDev) {}
/// }
/// let mut dp = DormantPeripheral::<MockDev, Hook, false>::new(MockDev(0), Hook);
/// assert!(dp.is_sleeping());
/// {
///     let mut active = dp.wake();
///     active.0 = 1;
/// }
/// assert!(dp.is_sleeping());
/// ```
pub struct DormantPeripheral<P, H: PeripheralDormancy<P>, const WAKE_ON_DROP: bool = false> {
    inner: Option<(P, H)>,
    sleeping: bool,
}

impl<P, H: PeripheralDormancy<P>, const WAKE_ON_DROP: bool> DormantPeripheral<P, H, WAKE_ON_DROP> {
    pub fn new(mut peripheral: P, mut hook: H) -> Self {
        hook.sleep(&mut peripheral);
        Self {
            inner: Some((peripheral, hook)),
            sleeping: true,
        }
    }

    pub const fn is_sleeping(&self) -> bool {
        self.sleeping
    }

    /// Alias for [`Self::is_sleeping`] matching `od-device` terminology.
    #[inline]
    pub const fn is_dormant(&self) -> bool {
        self.sleeping
    }

    pub fn inner_ref(&self) -> &P {
        match self.inner.as_ref() {
            Some((peripheral, _)) => peripheral,
            None => unreachable!("DormantPeripheral owns inner until drop or into_inner"),
        }
    }

    pub fn wake(&mut self) -> ActivePeripheral<'_, P, H, WAKE_ON_DROP> {
        if let Some((peripheral, hook)) = self.inner.as_mut() {
            if self.sleeping {
                hook.wake(peripheral);
                self.sleeping = false;
            }
        }
        ActivePeripheral { parent: self }
    }

    /// Alias for [`Self::wake`] matching `od-device` terminology.
    #[inline]
    pub fn acquire(&mut self) -> ActivePeripheral<'_, P, H, WAKE_ON_DROP> {
        self.wake()
    }

    pub fn into_inner(mut self) -> (P, H) {
        let Some((mut peripheral, mut hook)) = self.inner.take() else {
            unreachable!("DormantPeripheral owns inner until drop or into_inner");
        };
        if WAKE_ON_DROP && self.sleeping {
            hook.wake(&mut peripheral);
            self.sleeping = false;
        }
        (peripheral, hook)
    }
}

impl<P, H: PeripheralDormancy<P>, const WAKE_ON_DROP: bool> Drop
    for DormantPeripheral<P, H, WAKE_ON_DROP>
{
    fn drop(&mut self) {
        if WAKE_ON_DROP && self.sleeping {
            if let Some((peripheral, hook)) = self.inner.as_mut() {
                hook.wake(peripheral);
                self.sleeping = false;
            }
        }
    }
}

/// Move-only (`!Clone`, `!Copy`) RAII active guard returned by [`DormantPeripheral::wake`].
///
/// ```compile_fail
/// use miser::dormant::{ActivePeripheral, PeripheralDormancy};
/// struct MockDev;
/// struct Hook;
/// impl PeripheralDormancy<MockDev> for Hook {
///     fn sleep(&mut self, _: &mut MockDev) {}
///     fn wake(&mut self, _: &mut MockDev) {}
/// }
/// fn require_clone<T: Clone>(_: T) {}
/// fn dup<'a>(g: ActivePeripheral<'a, MockDev, Hook, false>) {
///     require_clone(g);
/// }
/// ```
///
/// Compiling twin:
/// ```
/// use miser::dormant::{DormantPeripheral, PeripheralDormancy};
/// struct MockDev(u8);
/// struct Hook;
/// impl PeripheralDormancy<MockDev> for Hook {
///     fn sleep(&mut self, _: &mut MockDev) {}
///     fn wake(&mut self, _: &mut MockDev) {}
/// }
/// let mut dp = DormantPeripheral::<MockDev, Hook, false>::new(MockDev(3), Hook);
/// {
///     let mut g = dp.wake();
///     g.0 = 7;
/// }
/// assert_eq!(dp.inner_ref().0, 7);
/// assert!(dp.is_sleeping());
/// ```
#[must_use = "dropping ActivePeripheral immediately returns the peripheral to sleep"]
pub struct ActivePeripheral<'a, P, H: PeripheralDormancy<P>, const WAKE_ON_DROP: bool = false> {
    parent: &'a mut DormantPeripheral<P, H, WAKE_ON_DROP>,
}

impl<P, H: PeripheralDormancy<P>, const WAKE_ON_DROP: bool>
    ActivePeripheral<'_, P, H, WAKE_ON_DROP>
{
    /// Explicitly park (return to sleep) this active peripheral guard.
    #[inline]
    pub fn park(self) {
        drop(self);
    }
}

impl<P, H: PeripheralDormancy<P>, const WAKE_ON_DROP: bool> Deref
    for ActivePeripheral<'_, P, H, WAKE_ON_DROP>
{
    type Target = P;
    fn deref(&self) -> &Self::Target {
        match self.parent.inner.as_ref() {
            Some((peripheral, _)) => peripheral,
            None => unreachable!("ActivePeripheral requires live inner"),
        }
    }
}

impl<P, H: PeripheralDormancy<P>, const WAKE_ON_DROP: bool> DerefMut
    for ActivePeripheral<'_, P, H, WAKE_ON_DROP>
{
    fn deref_mut(&mut self) -> &mut Self::Target {
        match self.parent.inner.as_mut() {
            Some((peripheral, _)) => peripheral,
            None => unreachable!("ActivePeripheral requires live inner"),
        }
    }
}

impl<P, H: PeripheralDormancy<P>, const WAKE_ON_DROP: bool> Drop
    for ActivePeripheral<'_, P, H, WAKE_ON_DROP>
{
    fn drop(&mut self) {
        if let Some((peripheral, hook)) = self.parent.inner.as_mut() {
            if !self.parent.sleeping {
                hook.sleep(peripheral);
                self.parent.sleeping = true;
            }
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RailGateError {
    RefCountOverflow,
    AlreadyReleased,
}

/// Checked reference-counted gate for shared external peripheral rails (`!Clone`, `!Copy`).
#[derive(Debug, PartialEq, Eq)]
pub struct RailPowerGate {
    active_users: u8,
    active_high: bool,
}

impl RailPowerGate {
    pub const fn new(active_high: bool) -> Self {
        Self {
            active_users: 0,
            active_high,
        }
    }

    pub fn acquire(&mut self) -> Result<bool, RailGateError> {
        let Some(next) = self.active_users.checked_add(1) else {
            return Err(RailGateError::RefCountOverflow);
        };
        self.active_users = next;
        Ok(self.pin_level())
    }

    /// Acquire a linear [`RailPowerGuard`] that MUST be explicitly surrendered via
    /// [`RailPowerGuard::park`] (trips a zero-release-cost drop-bomb in tests/debug/Kani
    /// if silently dropped).
    pub fn acquire_guard(&mut self) -> Result<(RailPowerGuard<'_>, bool), RailGateError> {
        let level = self.acquire()?;
        Ok((RailPowerGuard { gate: self }, level))
    }

    pub fn release(&mut self) -> Result<bool, RailGateError> {
        let Some(next) = self.active_users.checked_sub(1) else {
            return Err(RailGateError::AlreadyReleased);
        };
        self.active_users = next;
        Ok(self.pin_level())
    }

    pub const fn active_users(&self) -> u8 {
        self.active_users
    }

    pub const fn is_energized(&self) -> bool {
        self.active_users > 0
    }

    pub const fn pin_level(&self) -> bool {
        if self.active_high {
            self.is_energized()
        } else {
            !self.is_energized()
        }
    }

    pub fn reset(&mut self) {
        self.active_users = 0;
    }
}

/// Move-only (`!Clone`, `!Copy`) linear guard for an energized [`RailPowerGate`].
///
/// Must be explicitly surrendered via [`Self::park`]. In `test`, `debug_assertions`, and
/// `kani` builds, dropping without calling `park()` trips a linear drop-bomb assertion
/// (zero bytes and zero runtime cost in release builds).
///
/// ```compile_fail
/// use miser::dormant::RailPowerGate;
/// fn require_clone<T: Clone>(_: T) {}
/// let mut gate = RailPowerGate::new(true);
/// let (guard, _) = gate.acquire_guard().unwrap();
/// require_clone(guard);
/// ```
///
/// Compiling twin:
/// ```
/// use miser::dormant::RailPowerGate;
/// let mut gate = RailPowerGate::new(true);
/// let (guard, level) = gate.acquire_guard().unwrap();
/// assert!(level);
/// let parked_level = guard.park().unwrap();
/// assert!(!parked_level);
/// assert!(!gate.is_energized());
/// ```
#[must_use = "RailPowerGuard must be explicitly surrendered via park()"]
#[derive(Debug)]
pub struct RailPowerGuard<'a> {
    gate: &'a mut RailPowerGate,
}

impl RailPowerGuard<'_> {
    /// Explicitly release the rail hold and disarm the linear guard.
    pub fn park(self) -> Result<bool, RailGateError> {
        let res = self.gate.release();
        core::mem::forget(self);
        res
    }
}

#[cfg(any(test, debug_assertions, kani))]
impl Drop for RailPowerGuard<'_> {
    fn drop(&mut self) {
        panic!("RailPowerGuard dropped without explicit park()!");
    }
}

/// Bitmask of peripherals or rails still leaking current at sleep entry (`OD-192`).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct IdleLeakFlags(pub u16);

impl IdleLeakFlags {
    pub const NONE: Self = Self(0);
    pub const QSPI: u16 = 1 << 0;
    pub const SPIM: u16 = 1 << 1;
    pub const SAADC: u16 = 1 << 2;
    pub const TWIM: u16 = 1 << 3;
    pub const UARTE: u16 = 1 << 4;
    pub const TSENS: u16 = 1 << 5;
    pub const EXT_FLASH: u16 = 1 << 6;
    pub const RAIL_VEXT: u16 = 1 << 7;
    pub const DISPLAY: u16 = 1 << 8;
    pub const GNSS: u16 = 1 << 9;
    pub const WIFI: u16 = 1 << 10;
    pub const BLE: u16 = 1 << 11;
    pub const THREAD: u16 = 1 << 12;
    pub const ADC_DIVIDER: u16 = 1 << 13;
    pub const GPIO_HIGH_ACC: u16 = 1 << 14;
    pub const POWER_OR_CLOCK: u16 = 1 << 15;

    pub const fn bits(self) -> u16 {
        self.0
    }

    pub const fn is_clean(self) -> bool {
        self.0 == 0
    }

    pub const fn contains(self, flag: u16) -> bool {
        (self.0 & flag) == flag
    }

    pub fn set(&mut self, flag: u16) {
        self.0 |= flag;
    }

    pub fn clear(&mut self, flag: u16) {
        self.0 &= !flag;
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct IdleAuditReport {
    pub leaks: IdleLeakFlags,
    pub raw_detail: u32,
}

impl IdleAuditReport {
    pub const fn is_clean(&self) -> bool {
        self.leaks.is_clean()
    }

    pub const fn with_raw_detail(leaks: IdleLeakFlags, raw_detail: u32) -> Self {
        Self { leaks, raw_detail }
    }
}

pub const fn audit_idle_peripherals(leaks: IdleLeakFlags) -> IdleAuditReport {
    IdleAuditReport {
        leaks,
        raw_detail: 0,
    }
}
