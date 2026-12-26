//! O(1) GPIO pin uniqueness reservation set (`PIN_UNUSED = 0xFF`).

/// Sentinel value marking an unconnected / unconfigured GPIO pin.
pub const PIN_UNUSED: u8 = 0xFF;

/// Zero-cost validated GPIO pin number (`0..=254`, never [`PIN_UNUSED`]).
///
/// ```compile_fail
/// use miser::pins::PinNumber;
/// let _forged = PinNumber(0xFF);
/// ```
///
/// ```compile_fail
/// use miser::pins::{PinNumber, PinReservationSet};
/// use miser::storage::SectorIdx;
/// let mut set = PinReservationSet::<4>::new();
/// let _ = set.contains_pin(SectorIdx::SECTOR_A);
/// ```
///
/// Compiling twin:
/// ```
/// use miser::pins::{PinNumber, PinReservationSet, PIN_UNUSED};
/// assert_eq!(PinNumber::new(PIN_UNUSED), None);
/// let p = PinNumber::new(12).unwrap();
/// let mut set = PinReservationSet::<4>::new();
/// set.reserve_pin(Some(p)).unwrap();
/// assert!(set.contains_pin(p));
/// ```
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
#[repr(transparent)]
pub struct PinNumber(u8);

impl PinNumber {
    /// Construct a validated [`PinNumber`], returning `None` for [`PIN_UNUSED`] (`0xFF`).
    #[inline]
    pub const fn new(raw: u8) -> Option<Self> {
        if raw == PIN_UNUSED {
            None
        } else {
            Some(Self(raw))
        }
    }

    /// Raw 8-bit GPIO pin index (`0..=254`).
    #[inline]
    pub const fn raw(self) -> u8 {
        self.0
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PinError {
    DuplicatePin(u8),
    ReservationTableFull,
}

/// Bounded set enforcing GPIO pin uniqueness while ignoring [`PIN_UNUSED`] in O(1) scalar time.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct PinReservationSet<const N: usize> {
    lo: u128,
    hi: u128,
    len: usize,
}

impl<const N: usize> Default for PinReservationSet<N> {
    fn default() -> Self {
        Self::new()
    }
}

impl<const N: usize> PinReservationSet<N> {
    pub const fn new() -> Self {
        Self {
            lo: 0,
            hi: 0,
            len: 0,
        }
    }

    pub const fn count(&self) -> usize {
        self.len
    }

    pub const fn contains(&self, pin: u8) -> bool {
        match PinNumber::new(pin) {
            Some(p) => self.contains_pin(p),
            None => false,
        }
    }

    /// Returns `true` if `pin` is already reserved in this set.
    #[inline]
    pub const fn contains_pin(&self, pin: PinNumber) -> bool {
        let raw = pin.raw();
        if raw < 128 {
            ((self.lo >> raw) & 1) != 0
        } else {
            ((self.hi >> (raw - 128)) & 1) != 0
        }
    }

    /// Reserves a typed `Option<PinNumber>` (`None` is treated as [`PIN_UNUSED`]).
    pub fn reserve_pin(&mut self, pin: Option<PinNumber>) -> Result<(), PinError> {
        let Some(p) = pin else {
            return Ok(());
        };
        if self.contains_pin(p) {
            return Err(PinError::DuplicatePin(p.raw()));
        }
        if self.len >= N {
            return Err(PinError::ReservationTableFull);
        }
        let raw = p.raw();
        if raw < 128 {
            self.lo |= 1u128 << raw;
        } else {
            self.hi |= 1u128 << (raw - 128);
        }
        self.len += 1;
        Ok(())
    }

    /// Reserves `pin`. [`PIN_UNUSED`] is always accepted without consuming a slot.
    pub fn reserve(&mut self, pin: u8) -> Result<(), PinError> {
        self.reserve_pin(PinNumber::new(pin))
    }

    pub fn clear(&mut self) {
        self.lo = 0;
        self.hi = 0;
        self.len = 0;
    }
}
