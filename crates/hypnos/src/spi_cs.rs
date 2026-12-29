//! Mutual-exclusion [`SharedSpiCsGuard`] and atomic [`ExpanderShadow<N>`] for
//! shared SPI + I/O-expander boards (e.g., SenseCAP Indicator TCA9535
//! `EX_LCD_CS` / `EX_LORA_CS`).
//!
//! Enforces three hardware safety invariants:
//! 1. **All-CS-high init invariant:** [`ExpanderShadow::init`] forces every
//!    active-low chip-select bit HIGH and writes all `N` ports to hardware
//!    before returning `Ok(Self)`.
//! 2. **Mutual exclusion:** at most one chip-select bit may be asserted (LOW)
//!    at any instant. `ExpanderShadow::set_pin` rejects CS bits, and
//!    [`SharedSpiCsGuard`] borrows both the expander and SPI bus exclusively.
//! 3. **Fail-closed I2C error rollback:** hardware writes always happen before
//!    shadow commits. On I2C failure during acquire or `set_pin`, shadow state
//!    is untouched. On I2C failure during [`SharedSpiCsGuard::release`], shadow
//!    remains LOW (matching hardware) and the expander latches `ReleaseFault`,
//!    blocking all subsequent CS acquisitions until
//!    [`ExpanderShadow::recover_all_cs_high`] succeeds.

/// Validated I/O expander pin address `(port, bit)` with `bit < 8`.
///
/// ```compile_fail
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
    /// A previous CS release failed over I2C; call [`ExpanderShadow::recover_all_cs_high`] first.
    BusFaulted,
    Bus(E),
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum CsState {
    Idle,
    Active(ExpanderPin),
    ReleaseFault(ExpanderPin),
}

/// Atomic shadow register bank for an `N`-port (8 bits/port) I/O expander with
/// hardware-enforced chip-select mutual exclusion.
///
/// ```compile_fail
/// use hypnos::spi_cs::ExpanderShadow;
/// // Cannot bypass `init` (which enforces the all-CS-high hardware write):
/// let _forged = ExpanderShadow::<2> {
///     shadow: [0; 2],
///     cs_mask: [0; 2],
///     cs_state: (),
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
/// let mut i2c = MockI2c([0; 2]);
/// let ex_lora_cs = ExpanderPin::new(0, 1).unwrap();
/// let ex_lcd_cs = ExpanderPin::new(0, 2).unwrap();
/// let cs_mask = [ex_lora_cs.mask() | ex_lcd_cs.mask(), 0];
/// let shadow = ExpanderShadow::init(&mut i2c, [0, 0], cs_mask).unwrap();
/// assert_eq!(i2c.0[0] & cs_mask[0], cs_mask[0]);
/// assert_eq!(shadow.shadow_port(0), Some(cs_mask[0]));
/// ```
#[derive(Debug, PartialEq, Eq)]
pub struct ExpanderShadow<const N: usize> {
    shadow: [u8; N],
    cs_mask: [u8; N],
    cs_state: CsState,
}

impl<const N: usize> ExpanderShadow<N> {
    /// Initialize hardware and shadow registers with **all bits in `cs_mask` forced HIGH**
    /// (all active-low chip selects de-asserted).
    ///
    /// Fails closed if any port write fails; never returns an uninitialized shadow.
    pub fn init<B: ExpanderBus>(
        bus: &mut B,
        initial_outputs: [u8; N],
        cs_mask: [u8; N],
    ) -> Result<Self, B::Error> {
        let mut shadow = [0u8; N];
        let mut port = 0usize;
        while port < N {
            let safe_val = initial_outputs[port] | cs_mask[port];
            bus.write_port(port, safe_val)?;
            shadow[port] = safe_val;
            port += 1;
        }
        Ok(Self {
            shadow,
            cs_mask,
            cs_state: CsState::Idle,
        })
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
            CsState::Idle | CsState::ReleaseFault(_) => None,
        }
    }

    #[inline]
    pub const fn is_faulted(&self) -> bool {
        matches!(self.cs_state, CsState::ReleaseFault(_))
    }

    /// Drive a non-CS output pin. Rejects any pin in `cs_mask` with
    /// [`ExpanderError::CsPinRequiresGuard`], and commits shadow only after
    /// `bus.write_port` returns `Ok(())`.
    pub fn set_pin<B: ExpanderBus>(
        &mut self,
        bus: &mut B,
        pin: ExpanderPin,
        high: bool,
    ) -> Result<(), ExpanderError<B::Error>> {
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
        bus.write_port(port, next).map_err(ExpanderError::Bus)?;
        self.shadow[port] = next;
        Ok(())
    }

    /// Assert an active-low chip-select pin and borrow the shared SPI bus `spi`
    /// exclusively inside a move-only [`SharedSpiCsGuard`].
    ///
    /// Commits shadow and active CS state only after `bus.write_port` succeeds.
    pub fn acquire_cs<'a, B: ExpanderBus, S>(
        &'a mut self,
        bus: &mut B,
        spi: &'a mut S,
        pin: ExpanderPin,
    ) -> Result<SharedSpiCsGuard<'a, S, N>, CsError<B::Error>> {
        match self.cs_state {
            CsState::Idle => {}
            CsState::Active(_) => return Err(CsError::Busy),
            CsState::ReleaseFault(_) => return Err(CsError::BusFaulted),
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
        bus.write_port(port, next).map_err(CsError::Bus)?;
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
    pub fn recover_all_cs_high<B: ExpanderBus>(&mut self, bus: &mut B) -> Result<(), B::Error> {
        let mut port = 0usize;
        while port < N {
            let safe_val = self.shadow[port] | self.cs_mask[port];
            if self.cs_mask[port] != 0 || safe_val != self.shadow[port] {
                bus.write_port(port, safe_val)?;
                self.shadow[port] = safe_val;
            }
            port += 1;
        }
        self.cs_state = CsState::Idle;
        Ok(())
    }

    fn release_cs<B: ExpanderBus>(
        &mut self,
        bus: &mut B,
        pin: ExpanderPin,
    ) -> Result<(), B::Error> {
        let port = pin.port() as usize;
        let next = self.shadow[port] | pin.mask();
        match bus.write_port(port, next) {
            Ok(()) => {
                self.shadow[port] = next;
                self.cs_state = CsState::Idle;
                Ok(())
            }
            Err(err) => {
                // Fail closed: keep shadow LOW (matching hardware) and latch fault
                // so no second CS line can be asserted until recovery succeeds.
                self.cs_state = CsState::ReleaseFault(pin);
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
/// ```compile_fail
/// use hypnos::spi_cs::SharedSpiCsGuard;
/// fn require_clone<T: Clone>(_: T) {}
/// fn dup<'a>(g: SharedSpiCsGuard<'a, (), 2>) {
///     require_clone(g);
/// }
/// ```
///
/// ```compile_fail
/// use hypnos::spi_cs::{ExpanderBus, ExpanderPin, ExpanderShadow};
/// struct MockI2c([u8; 2]);
/// impl ExpanderBus for MockI2c {
///     type Error = ();
///     fn write_port(&mut self, port: usize, value: u8) -> Result<(), ()> {
///         self.0[port] = value;
///         Ok(())
///     }
/// }
/// let mut i2c = MockI2c([0; 2]);
/// let mut spi = ();
/// let cs1 = ExpanderPin::new(0, 1).unwrap();
/// let cs2 = ExpanderPin::new(0, 2).unwrap();
/// let mut exp = ExpanderShadow::init(&mut i2c, [0, 0], [cs1.mask() | cs2.mask(), 0]).unwrap();
/// let _g1 = exp.acquire_cs(&mut i2c, &mut spi, cs1).unwrap();
/// // Cannot acquire a second CS guard while `_g1` holds `&mut exp` and `&mut spi`:
/// let _g2 = exp.acquire_cs(&mut i2c, &mut spi, cs2).unwrap();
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
/// let mut i2c = MockI2c([0; 2]);
/// let mut spi = 0u32;
/// let cs1 = ExpanderPin::new(0, 1).unwrap();
/// let cs2 = ExpanderPin::new(0, 2).unwrap();
/// let mut exp = ExpanderShadow::init(&mut i2c, [0, 0], [cs1.mask() | cs2.mask(), 0]).unwrap();
/// {
///     let mut g1 = exp.acquire_cs(&mut i2c, &mut spi, cs1).unwrap();
///     *g1.spi_mut() += 1;
///     g1.release(&mut i2c).unwrap();
/// }
/// {
///     let mut g2 = exp.acquire_cs(&mut i2c, &mut spi, cs2).unwrap();
///     *g2.spi_mut() += 2;
///     g2.release(&mut i2c).unwrap();
/// }
/// assert_eq!(spi, 3);
/// ```
#[must_use = "call release(bus) to de-assert the active-low SPI CS line"]
pub struct SharedSpiCsGuard<'a, S, const N: usize> {
    spi: &'a mut S,
    expander: &'a mut ExpanderShadow<N>,
    pin: ExpanderPin,
}

impl<'a, S, const N: usize> SharedSpiCsGuard<'a, S, N> {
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

    /// De-assert the chip-select line (drive HIGH) and release the shared SPI bus.
    ///
    /// On I2C failure, shadow stays LOW (matching hardware) and the expander
    /// enters `ReleaseFault`, blocking future CS acquisitions until
    /// [`ExpanderShadow::recover_all_cs_high`] succeeds.
    pub fn release<B: ExpanderBus>(self, bus: &mut B) -> Result<(), B::Error> {
        let res = self.expander.release_cs(bus, self.pin);
        core::mem::forget(self);
        res
    }
}

#[cfg(any(test, debug_assertions, kani))]
impl<S, const N: usize> Drop for SharedSpiCsGuard<'_, S, N> {
    fn drop(&mut self) {
        panic!("SharedSpiCsGuard dropped without calling release(bus); CS line left asserted");
    }
}
