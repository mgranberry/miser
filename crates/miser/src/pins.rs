//! O(1) GPIO pin uniqueness reservation set (`PIN_UNUSED = 0xFF`).

/// Sentinel value marking an unconnected / unconfigured GPIO pin.
pub const PIN_UNUSED: u8 = 0xFF;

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
        if pin == PIN_UNUSED {
            return false;
        }
        if pin < 128 {
            ((self.lo >> pin) & 1) != 0
        } else {
            ((self.hi >> (pin - 128)) & 1) != 0
        }
    }

    /// Reserves `pin`. [`PIN_UNUSED`] is always accepted without consuming a slot.
    pub fn reserve(&mut self, pin: u8) -> Result<(), PinError> {
        if pin == PIN_UNUSED {
            return Ok(());
        }
        if self.contains(pin) {
            return Err(PinError::DuplicatePin(pin));
        }
        if self.len >= N {
            return Err(PinError::ReservationTableFull);
        }
        if pin < 128 {
            self.lo |= 1u128 << pin;
        } else {
            self.hi |= 1u128 << (pin - 128);
        }
        self.len += 1;
        Ok(())
    }

    pub fn clear(&mut self) {
        self.lo = 0;
        self.hi = 0;
        self.len = 0;
    }
}
