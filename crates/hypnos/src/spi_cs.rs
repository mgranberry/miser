//! Mutual-exclusion [`SharedSpiCsGuard`] and atomic [`ExpanderShadow<B, N>`] for
//! shared SPI + I/O-expander boards (e.g., SenseCAP Indicator TCA9535
//! `EX_LCD_CS` / `EX_LORA_CS`).
//!
//! Enforces three hardware safety invariants:
//! 1. **All-CS-high init invariant:** [`ExpanderShadow::init`] takes ownership
//!    of the expander bus `B`, forces every active-low chip-select bit HIGH,
//!    and writes all `N` ports to hardware before returning `Ok(Self)`.
//! 2. **Mutual exclusion & bus binding:** at most one chip-select bit may be
//!    asserted (LOW) at any instant. `ExpanderShadow::set_pin` rejects CS bits,
//!    and [`SharedSpiCsGuard`] borrows both the expander (with its owned bus `B`)
//!    and SPI bus exclusively so `release()` always operates on the exact same
//!    physical expander.
//! 3. **Fail-closed I2C error fencing:** hardware writes always happen before
//!    shadow commits. On I2C failure during `set_pin`, shadow state is untouched.
//!    On I2C failure during `acquire_cs` (ambiguous hardware state — the write
//!    may have latched LOW on the expander) or [`SharedSpiCsGuard::release`],
//!    the expander latches `BusFault`, blocking all subsequent `acquire_cs` and
//!    `set_pin` calls until [`ExpanderShadow::recover_all_cs_high`] succeeds.

/// Validated I/O expander pin address `(port, bit)` with `bit < 8`.
///
/// ```compile_fail,E0451
/// use hypnos::spi_cs::ExpanderPin;
/// let _forged = ExpanderPin { port: 0, bit: 8 };
/// ```
///
/// Compiling twin:
/// ```
/// use hypnos::spi_cs::ExpanderPin;
/// assert_eq!(ExpanderPin::new(0, 8), None);
/// let pin = ExpanderPin::new(1, 3).unwrap();
/// assert_eq!(pin.port(), 1);
/// assert_eq!(pin.bit(), 3);
/// assert_eq!(pin.mask(), 1u8 << 3);
/// ```
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct ExpanderPin {
    port: u8,
    bit: u8,
}

impl ExpanderPin {
    /// Construct an [`ExpanderPin`] if `bit < 8`.
    #[inline]
    pub const fn new(port: u8, bit: u8) -> Option<Self> {
        if bit < 8 {
            Some(Self { port, bit })
        } else {
            None
        }
    }

    #[inline]
    pub const fn port(self) -> u8 {
        self.port
    }

    #[inline]
    pub const fn bit(self) -> u8 {
        self.bit
    }

    #[inline]
    pub const fn mask(self) -> u8 {
        1u8 << self.bit
    }
}

/// Hardware I2C/SPI register write contract for an `N`-port I/O expander.
pub trait ExpanderBus {
    type Error;

    /// Write an 8-bit output register `value` to `port` (`0..N`).
    fn write_port(&mut self, port: usize, value: u8) -> Result<(), Self::Error>;
}

/// Error returned by [`ExpanderShadow::set_pin`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ExpanderError<E> {
    PortOutOfRange,
    /// CS pins may only be toggled via [`ExpanderShadow::acquire_cs`] / [`SharedSpiCsGuard::release`].
    CsPinRequiresGuard,
    /// A previous CS acquire or release failed over I2C; call [`ExpanderShadow::recover_all_cs_high`] first.
    BusFaulted,
    Bus(E),
}

/// Error returned by [`ExpanderShadow::acquire_cs`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CsError<E> {
    PortOutOfRange,
    /// Pin is not declared in the expander's `cs_mask`.
    NotACsPin,
    /// Another chip-select line is already asserted.
    Busy,
    /// A previous CS acquire or release failed over I2C; call [`ExpanderShadow::recover_all_cs_high`] first.
    BusFaulted,
    Bus(E),
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum CsState {
    Idle,
    Active(ExpanderPin),
    BusFault,
}

/// Atomic shadow register bank owning an `N`-port (8 bits/port) I/O expander
/// bus `B` with hardware-enforced chip-select mutual exclusion.
///
/// ```compile_fail,E0451
/// use hypnos::spi_cs::{ExpanderBus, ExpanderShadow};
/// struct MockI2c([u8; 2]);
/// impl ExpanderBus for MockI2c {
///     type Error = ();
///     fn write_port(&mut self, port: usize, value: u8) -> Result<(), ()> {
///         self.0[port] = value;
///         Ok(())
///     }
/// }
/// let exp = ExpanderShadow::init(MockI2c([0; 2]), [0, 0], [0b11, 0]).unwrap();
/// // Private fields prevent forging or mutating shadow state outside `init`:
/// let _forged = ExpanderShadow {
///     shadow: [0; 2],
///     ..exp
/// };
/// ```
///
/// Compiling twin:
/// ```
/// use hypnos::spi_cs::{ExpanderBus, ExpanderPin, ExpanderShadow};
/// struct MockI2c([u8; 2]);
/// impl ExpanderBus for MockI2c {
///     type Error = ();
///     fn write_port(&mut self, port: usize, value: u8) -> Result<(), ()> {
///         self.0[port] = value;
///         Ok(())
///     }
/// }
/// let ex_lora_cs = ExpanderPin::new(0, 1).unwrap();
/// let ex_lcd_cs = ExpanderPin::new(0, 2).unwrap();
/// let cs_mask = [ex_lora_cs.mask() | ex_lcd_cs.mask(), 0];
/// let shadow = ExpanderShadow::init(MockI2c([0; 2]), [0, 0], cs_mask).unwrap();
/// assert_eq!(shadow.bus().0[0] & cs_mask[0], cs_mask[0]);
/// assert_eq!(shadow.shadow_port(0), Some(cs_mask[0]));
/// ```
#[derive(Debug, PartialEq, Eq)]
pub struct ExpanderShadow<B, const N: usize> {
    bus: B,
    shadow: [u8; N],
    cs_mask: [u8; N],
    cs_state: CsState,
}

impl<B, const N: usize> ExpanderShadow<B, N> {
    /// Read-only access to the owned expander bus.
    #[inline]
    pub const fn bus(&self) -> &B {
        &self.bus
    }

    /// Consume the shadow bank and recover the underlying expander bus `B`.
    #[inline]
    pub fn into_bus(self) -> B {
        self.bus
    }

    #[inline]
    pub const fn shadow_port(&self, port: usize) -> Option<u8> {
        if port < N {
            Some(self.shadow[port])
        } else {
            None
        }
    }

    #[inline]
    pub const fn cs_mask(&self) -> &[u8; N] {
        &self.cs_mask
    }

    #[inline]
    pub const fn active_cs(&self) -> Option<ExpanderPin> {
        match self.cs_state {
            CsState::Active(pin) => Some(pin),
            CsState::Idle | CsState::BusFault => None,
        }
    }

    #[inline]
    pub const fn is_faulted(&self) -> bool {
        matches!(self.cs_state, CsState::BusFault)
    }
}

impl<B: ExpanderBus, const N: usize> ExpanderShadow<B, N> {
    /// Initialize hardware and shadow registers with **all bits in `cs_mask` forced HIGH**
    /// (all active-low chip selects de-asserted).
    ///
    /// Fails closed if any port write fails; never returns an uninitialized shadow.
    pub fn init(mut bus: B, initial_outputs: [u8; N], cs_mask: [u8; N]) -> Result<Self, B::Error> {
        let mut shadow = [0u8; N];
        let mut port = 0usize;
        while port < N {
            let safe_val = initial_outputs[port] | cs_mask[port];
            bus.write_port(port, safe_val)?;
            shadow[port] = safe_val;
            port += 1;
        }
        Ok(Self {
            bus,
            shadow,
            cs_mask,
            cs_state: CsState::Idle,
        })
    }

    /// Drive a non-CS output pin. Rejects any pin in `cs_mask` with
    /// [`ExpanderError::CsPinRequiresGuard`], refuses writes while in
    /// `BusFault`, and commits shadow only after `bus.write_port` returns `Ok(())`.
    pub fn set_pin(&mut self, pin: ExpanderPin, high: bool) -> Result<(), ExpanderError<B::Error>> {
        if matches!(self.cs_state, CsState::BusFault) {
            return Err(ExpanderError::BusFaulted);
        }
        let port = pin.port() as usize;
        if port >= N {
            return Err(ExpanderError::PortOutOfRange);
        }
        let mask = pin.mask();
        if (self.cs_mask[port] & mask) != 0 {
            return Err(ExpanderError::CsPinRequiresGuard);
        }
        let next = if high {
            self.shadow[port] | mask
        } else {
            self.shadow[port] & !mask
        };
        self.bus
            .write_port(port, next)
            .map_err(ExpanderError::Bus)?;
        self.shadow[port] = next;
        Ok(())
    }

    /// Assert an active-low chip-select pin and borrow the shared SPI bus `spi`
    /// exclusively inside a move-only [`SharedSpiCsGuard`].
    ///
    /// If the I2C write fails, hardware state is ambiguous (the expander may
    /// have latched the CS bit LOW before the I2C controller reported an error),
    /// so the shadow latches `BusFault` and blocks all further `acquire_cs` and
    /// `set_pin` calls until [`Self::recover_all_cs_high`] succeeds.
    pub fn acquire_cs<'a, S>(
        &'a mut self,
        spi: &'a mut S,
        pin: ExpanderPin,
    ) -> Result<SharedSpiCsGuard<'a, B, S, N>, CsError<B::Error>> {
        match self.cs_state {
            CsState::Idle => {}
            CsState::Active(_) => return Err(CsError::Busy),
            CsState::BusFault => return Err(CsError::BusFaulted),
        }
        let port = pin.port() as usize;
        if port >= N {
            return Err(CsError::PortOutOfRange);
        }
        let mask = pin.mask();
        if (self.cs_mask[port] & mask) == 0 {
            return Err(CsError::NotACsPin);
        }
        let next = self.shadow[port] & !mask;
        if let Err(err) = self.bus.write_port(port, next) {
            self.cs_state = CsState::BusFault;
            return Err(CsError::Bus(err));
        }
        self.shadow[port] = next;
        self.cs_state = CsState::Active(pin);
        Ok(SharedSpiCsGuard {
            spi,
            expander: self,
            pin,
        })
    }

    /// Recover from a [`CsError::BusFaulted`] (or leaked-CS) condition by forcing
    /// every CS bit HIGH across all `N` ports.
    ///
    /// Each port's shadow is committed only after its `write_port` succeeds;
    /// `cs_state` returns to `Idle` only after **all** `N` ports succeed.
    pub fn recover_all_cs_high(&mut self) -> Result<(), B::Error> {
        let mut port = 0usize;
        while port < N {
            let safe_val = self.shadow[port] | self.cs_mask[port];
            if self.cs_mask[port] != 0 || safe_val != self.shadow[port] {
                self.bus.write_port(port, safe_val)?;
                self.shadow[port] = safe_val;
            }
            port += 1;
        }
        self.cs_state = CsState::Idle;
        Ok(())
    }

    fn release_cs(&mut self, pin: ExpanderPin) -> Result<(), B::Error> {
        let port = pin.port() as usize;
        let next = self.shadow[port] | pin.mask();
        match self.bus.write_port(port, next) {
            Ok(()) => {
                self.shadow[port] = next;
                self.cs_state = CsState::Idle;
                Ok(())
            }
            Err(err) => {
                // Fail closed: keep shadow LOW (matching hardware) and latch BusFault
                // so no second CS line can be asserted until recovery succeeds.
                self.cs_state = CsState::BusFault;
                Err(err)
            }
        }
    }
}

/// Move-only (`!Clone`, `!Copy`) exclusive guard over a shared SPI bus and one
/// asserted active-low expander chip-select line.
///
/// Must be explicitly released via [`Self::release`]; dropping without releasing
/// triggers a linear drop-bomb in test/debug/Kani builds.
///
/// ```compile_fail,E0277
/// use hypnos::spi_cs::SharedSpiCsGuard;
/// fn require_clone<T: Clone>(_: T) {}
/// fn dup<'a>(g: SharedSpiCsGuard<'a, (), (), 2>) {
///     require_clone(g);
/// }
/// ```
///
/// ```compile_fail,E0499
/// use hypnos::spi_cs::{ExpanderBus, ExpanderPin, ExpanderShadow};
/// struct MockI2c([u8; 2]);
/// impl ExpanderBus for MockI2c {
///     type Error = ();
///     fn write_port(&mut self, port: usize, value: u8) -> Result<(), ()> {
///         self.0[port] = value;
///         Ok(())
///     }
/// }
/// let mut spi = 0u32;
/// let cs1 = ExpanderPin::new(0, 1).unwrap();
/// let cs2 = ExpanderPin::new(0, 2).unwrap();
/// let mut exp = ExpanderShadow::init(MockI2c([0; 2]), [0, 0], [cs1.mask() | cs2.mask(), 0]).unwrap();
/// let g1 = exp.acquire_cs(&mut spi, cs1).unwrap();
/// // Cannot acquire a second CS guard while `g1` holds `&mut exp` and `&mut spi`
/// // (g1 is used after the second call so this fails even without debug_assertions):
/// let g2 = exp.acquire_cs(&mut spi, cs2).unwrap();
/// let _ = g1.release();
/// let _ = g2.release();
/// ```
///
/// ```compile_fail,E0061
/// use hypnos::spi_cs::{ExpanderBus, ExpanderPin, ExpanderShadow};
/// struct MockI2c([u8; 2]);
/// impl ExpanderBus for MockI2c {
///     type Error = ();
///     fn write_port(&mut self, port: usize, value: u8) -> Result<(), ()> {
///         self.0[port] = value;
///         Ok(())
///     }
/// }
/// let mut spi = 0u32;
/// let cs1 = ExpanderPin::new(0, 1).unwrap();
/// let mut exp = ExpanderShadow::init(MockI2c([0; 2]), [0, 0], [cs1.mask(), 0]).unwrap();
/// let mut other_bus = MockI2c([0; 2]);
/// let g1 = exp.acquire_cs(&mut spi, cs1).unwrap();
/// // `release()` is bound to `exp`'s owned bus and cannot accept a different physical expander:
/// let _ = g1.release(&mut other_bus);
/// ```
///
/// Compiling twin:
/// ```
/// use hypnos::spi_cs::{ExpanderBus, ExpanderPin, ExpanderShadow};
/// struct MockI2c([u8; 2]);
/// impl ExpanderBus for MockI2c {
///     type Error = ();
///     fn write_port(&mut self, port: usize, value: u8) -> Result<(), ()> {
///         self.0[port] = value;
///         Ok(())
///     }
/// }
/// let mut spi = 0u32;
/// let cs1 = ExpanderPin::new(0, 1).unwrap();
/// let cs2 = ExpanderPin::new(0, 2).unwrap();
/// let mut exp = ExpanderShadow::init(MockI2c([0; 2]), [0, 0], [cs1.mask() | cs2.mask(), 0]).unwrap();
/// {
///     let mut g1 = exp.acquire_cs(&mut spi, cs1).unwrap();
///     *g1.spi_mut() += 1;
///     g1.release().unwrap();
/// }
/// {
///     let mut g2 = exp.acquire_cs(&mut spi, cs2).unwrap();
///     *g2.spi_mut() += 2;
///     g2.release().unwrap();
/// }
/// assert_eq!(spi, 3);
/// ```
#[must_use = "call release() to de-assert the active-low SPI CS line"]
pub struct SharedSpiCsGuard<'a, B, S, const N: usize> {
    spi: &'a mut S,
    expander: &'a mut ExpanderShadow<B, N>,
    pin: ExpanderPin,
}

impl<'a, B, S, const N: usize> SharedSpiCsGuard<'a, B, S, N> {
    #[inline]
    pub const fn pin(&self) -> ExpanderPin {
        self.pin
    }

    #[inline]
    pub const fn spi(&self) -> &S {
        self.spi
    }

    #[inline]
    pub fn spi_mut(&mut self) -> &mut S {
        self.spi
    }

    /// De-assert the chip-select line (drive HIGH) on the exact same physical
    /// expander bus that asserted it, and release the shared SPI bus.
    ///
    /// On I2C failure, shadow stays LOW (matching hardware) and the expander
    /// enters `BusFault`, blocking future CS acquisitions and `set_pin` calls
    /// until [`ExpanderShadow::recover_all_cs_high`] succeeds.
    pub fn release(self) -> Result<(), B::Error>
    where
        B: ExpanderBus,
    {
        let res = self.expander.release_cs(self.pin);
        core::mem::forget(self);
        res
    }
}

#[cfg(any(test, debug_assertions, kani))]
impl<B, S, const N: usize> Drop for SharedSpiCsGuard<'_, B, S, N> {
    fn drop(&mut self) {
        panic!("SharedSpiCsGuard dropped without calling release(); CS line left asserted");
    }
}
