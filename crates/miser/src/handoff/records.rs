use super::bank::Checkpoint;
use super::{Error, Recovery, SleepObligation};
use crate::clocks::RtcClockRetention;
use crate::retention::{RetentionError, RtcAllocator, RtcSlotHandle, RtcStorable, RtcWordBank};
use crate::rtc_margin::RtcMarginEstimator;

/// Borrowed payload of a validated slot. Read large records directly into
/// their final owner, without returning a large temporary from the decoder.
pub struct Record<'a, T: RtcStorable> {
    slot: RtcSlotHandle<T>,
    bank: &'a dyn RtcWordBank,
}

impl<T: RtcStorable> Record<'_, T> {
    pub fn word(&self, index: usize) -> Option<u32> {
        (index < T::PAYLOAD_WORDS).then(|| self.slot.payload(self.bank, index))
    }

    pub fn decode(&self) -> Result<T, RetentionError> {
        T::decode_from_words(|i| self.slot.payload(self.bank, i))
    }

    fn validate(&self) -> Result<(), RetentionError> {
        self.slot.check_frame(self.bank)?;
        T::validate_words(|i| self.slot.payload(self.bank, i))
    }
}

impl<T: RtcStorable> Recovery<'_, T> {
    /// Convenience for small records whose restore policy is independent of time.
    pub fn decode(self) -> Result<Option<T>, RetentionError> {
        match self {
            Self::Lost => Ok(None),
            Self::Retained { record, .. } => record.decode().map(Some),
        }
    }
}

impl SleepObligation for RtcClockRetention {
    type Record = Self;
    fn checkpoint(&self) -> Result<&Self, Error> {
        Ok(self)
    }
    fn recover(&mut self, state: Recovery<'_, Self>) -> Result<(), Error> {
        // Boot probing owns the current plan. Never import calibration across plans.
        self.last_rc_period_q19 = match state.decode()? {
            Some(record) if record.plan == self.plan => record.last_rc_period_q19,
            _ => None,
        };
        Ok(())
    }
    fn allow_shutdown(&self) -> Result<(), Error> {
        Ok(())
    }
}

impl SleepObligation for RtcMarginEstimator {
    type Record = Self;
    fn checkpoint(&self) -> Result<&Self, Error> {
        Ok(self)
    }
    fn recover(&mut self, state: Recovery<'_, Self>) -> Result<(), Error> {
        match state.decode()? {
            Some(record) if record.policy() == self.policy() => *self = record,
            _ => self.reset(),
        }
        Ok(())
    }
    fn allow_shutdown(&self) -> Result<(), Error> {
        Ok(())
    }
}

pub struct Cursor {
    arena: RtcAllocator,
    tags: [u32; 8],
    generation: u32,
}

impl Cursor {
    pub(super) fn new(words: usize, generation: u32) -> Result<Self, Error> {
        let mut arena = RtcAllocator::new(words);
        arena.reserve(super::bank::PREFIX)?;
        Ok(Self {
            arena,
            tags: [0; 8],
            generation,
        })
    }

    pub(super) fn words(&self) -> usize {
        self.arena.used_words()
    }

    fn next<T: RtcStorable>(&mut self) -> Result<(usize, RtcSlotHandle<T>), Error> {
        let tag = usize::from(T::TAG.raw());
        let bit = 1 << (tag % 32);
        if self.tags[tag / 32] & bit != 0 {
            return Err(RetentionError::InvalidTag.into());
        }
        self.tags[tag / 32] |= bit;
        let stamp = self.arena.reserve(1)?;
        Ok((usize::from(stamp), self.arena.carve::<T>()?))
    }

    fn save<T: RtcStorable>(
        &mut self,
        bank: &mut dyn RtcWordBank,
        record: &T,
    ) -> Result<(), Error> {
        let (stamp, slot) = self.next::<T>()?;
        slot.stash(bank, record)?;
        bank.write_word(stamp, self.generation);
        bank.commit_fence();
        let stored = Record { slot, bank };
        stored.validate()?;
        for i in 0..T::PAYLOAD_WORDS {
            if stored.word(i) != Some(record.payload_word(i)) {
                return Err(RetentionError::InvalidPayload.into());
            }
        }
        self.check_stamp(bank, stamp)
    }

    fn check_stamp(&self, bank: &dyn RtcWordBank, stamp: usize) -> Result<(), Error> {
        if bank.read_word(stamp) != self.generation {
            return Err(RetentionError::EmptyOrTorn.into());
        }
        Ok(())
    }

    fn load<'a, T: RtcStorable>(
        &mut self,
        bank: &'a dyn RtcWordBank,
    ) -> Result<Record<'a, T>, Error> {
        let (stamp, slot) = self.next::<T>()?;
        self.check_stamp(bank, stamp)?;
        Ok(Record { slot, bank })
    }
}

/// Fixed mandatory schema. The same tuple drives every pass, including loss and shutdown.
pub trait Obligations: Visit {}
pub trait Visit {
    fn layout(c: &mut Cursor) -> Result<(), Error>;
    fn save(&self, c: &mut Cursor, bank: &mut dyn RtcWordBank) -> Result<(), Error>;
    fn validate(c: &mut Cursor, bank: &dyn RtcWordBank) -> Result<(), Error>;
    fn apply(&mut self, bank: &dyn RtcWordBank, checkpoint: Checkpoint) -> Result<(), Error>;
    fn lost(&mut self) -> Result<(), Error>;
    fn shutdown(&self) -> Result<(), Error>;
}

// Expand the same sequence for each arity without allocation or a dynamic registry.
macro_rules! tuple {
    ($($t:ident $i:tt),+) => {
        impl<$($t: SleepObligation),+> Obligations for ($($t,)+) {}
        impl<$($t: SleepObligation),+> Visit for ($($t,)+) {
            fn layout(c: &mut Cursor) -> Result<(), Error> {
                $(let _ = c.next::<$t::Record>()?;)+ Ok(())
            }
            fn save(&self, c: &mut Cursor, bank: &mut dyn RtcWordBank) -> Result<(), Error> {
                $(c.save(bank, self.$i.checkpoint()?)?;)+ Ok(())
            }
            fn validate(c: &mut Cursor, bank: &dyn RtcWordBank) -> Result<(), Error> {
                $(c.load::<$t::Record>(bank)?.validate()?;)+ Ok(())
            }
            fn apply(&mut self, bank: &dyn RtcWordBank, checkpoint: Checkpoint) -> Result<(), Error> {
                let mut c = Cursor::new(bank.len_words(), checkpoint.generation)?;
                let elapsed = checkpoint.elapsed.as_ref();
                $(self.$i.recover(Recovery::Retained { record: c.load(bank)?, elapsed })?;)+ Ok(())
            }
            fn lost(&mut self) -> Result<(), Error> {
                $(self.$i.recover(Recovery::Lost)?;)+ Ok(())
            }
            fn shutdown(&self) -> Result<(), Error> {
                $(self.$i.allow_shutdown()?;)+ Ok(())
            }
        }
    };
}
// Generate each prefix once, keeping indices in one place.
macro_rules! schemas {
    ([$($used:tt)*] $next:ident $i:tt $($rest:tt)*) => {
        tuple!($($used)* $next $i);
        schemas!([$($used)* $next $i,] $($rest)*);
    };
    ([$($used:tt)*]) => {};
}

schemas!([] A 0 B 1 C 2 D 3 E 4 F 5 G 6 H 7 I 8 J 9 K 10 L 11 M 12 N 13 O 14 P 15);
