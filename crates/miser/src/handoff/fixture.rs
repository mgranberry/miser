use super::*;
use crate::retention::RtcBlockTag;

#[derive(Default)]
pub(super) struct Word<const TAG: u8>(pub u32);

impl<const TAG: u8> RtcStorable for Word<TAG> {
    const TAG: RtcBlockTag = RtcBlockTag(TAG);
    const VERSION: u8 = 1;
    const PAYLOAD_WORDS: usize = 1;
    fn payload_word(&self, _: usize) -> u32 {
        self.0
    }
    fn decode_from_words(read: impl Fn(usize) -> u32) -> Result<Self, RetentionError> {
        Ok(Self(read(0)))
    }
}

#[derive(Default)]
pub(super) struct Owner<const TAG: u8> {
    pub value: Word<TAG>,
    pub elapsed: Option<u64>,
    pub busy: bool,
    pub blocked: bool,
}
impl<const TAG: u8> SleepObligation for Owner<TAG> {
    type Record = Word<TAG>;
    fn checkpoint(&self) -> Result<&Self::Record, Error> {
        if self.busy {
            return Err(Error::Busy);
        }
        Ok(&self.value)
    }
    fn recover(&mut self, state: Recovery<'_, Self::Record>) -> Result<(), Error> {
        if self.blocked {
            return Err(Error::RecoveryBlocked);
        }
        match state {
            Recovery::Lost => {
                self.value.0 = u32::MAX;
                self.elapsed = None;
            }
            Recovery::Retained { record, elapsed } => {
                self.value = record.decode()?;
                self.elapsed = elapsed.map(Elapsed::millis);
            }
        }
        Ok(())
    }
}
pub(super) type Pair = (Owner<16>, Owner<17>);
pub(super) const START: Clock = Clock::Sample { epoch: 7, ms: 101 };
