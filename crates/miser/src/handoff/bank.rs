use super::records::Cursor;
use super::{Boot, Clock, Elapsed, Error, Obligations};
use crate::retention::{RetentionError, RtcWordBank};
use crate::tlv::crc16_ccitt_false_update;

// Dedicated RTC bank, format HOF1. Word zero is the sole publication point.
const HEADER: usize = 0;
const MAGIC: u32 = u32::from_le_bytes(*b"HOF1");
const GENERATION: usize = 1;
const WORDS: usize = 2;
const HAS_CLOCK: usize = 3;
const EPOCH: usize = 4;
const LOW: usize = 5;
const HIGH: usize = 6;
const CHECK: usize = 7;
pub(super) const PREFIX: usize = CHECK + 1;

fn digest(bank: &dyn RtcWordBank, words: usize) -> u32 {
    let mut crc = 0xffff;
    for i in GENERATION..words {
        if i != CHECK {
            crc = crc16_ccitt_false_update(crc, &bank.read_word(i).to_le_bytes());
        }
    }
    u32::from(crc)
}

fn store(bank: &mut dyn RtcWordBank, index: usize, value: u32) -> Result<(), Error> {
    bank.write_word(index, value);
    bank.commit_fence();
    if bank.read_word(index) != value {
        return Err(RetentionError::EmptyOrTorn.into());
    }
    Ok(())
}

pub(super) fn stage<S: Obligations>(
    set: &S,
    bank: &mut dyn RtcWordBank,
    clock: Clock,
) -> Result<(), Error> {
    let mut layout = Cursor::new(bank.len_words(), 0)?;
    S::layout(&mut layout)?;
    let words = layout.words();
    let len = u32::try_from(words).map_err(|_| RetentionError::BankTooSmall)?;
    let generation = bank.read_word(GENERATION).wrapping_add(1);
    let (present, epoch, ms) = match clock {
        Clock::Unknown => (0, 0, 0),
        Clock::Sample { epoch, ms } => (1, epoch, ms),
    };
    store(bank, HEADER, 0)?;
    store(bank, GENERATION, generation)?;
    store(bank, WORDS, len)?;
    store(bank, HAS_CLOCK, present)?;
    store(bank, EPOCH, epoch)?;
    store(bank, LOW, ms as u32)?;
    store(bank, HIGH, (ms >> 32) as u32)?;
    set.save(&mut Cursor::new(words, generation)?, bank)?;
    let crc = digest(bank, words);
    store(bank, CHECK, crc)
}

pub(super) fn publish(bank: &mut dyn RtcWordBank) -> Result<(), Error> {
    store(bank, HEADER, MAGIC)
}

fn validate<S: Obligations>(bank: &dyn RtcWordBank) -> Result<(u32, Clock), Error> {
    let mut layout = Cursor::new(bank.len_words(), 0)?;
    S::layout(&mut layout)?;
    let words = layout.words();
    if bank.read_word(WORDS) as usize != words || bank.read_word(CHECK) != digest(bank, words) {
        return Err(RetentionError::ChecksumMismatch.into());
    }
    let generation = bank.read_word(GENERATION);
    S::validate(&mut Cursor::new(words, generation)?, bank)?;
    let saved = match bank.read_word(HAS_CLOCK) {
        0 => Clock::Unknown,
        1 => Clock::Sample {
            epoch: bank.read_word(EPOCH),
            ms: u64::from(bank.read_word(LOW)) | (u64::from(bank.read_word(HIGH)) << 32),
        },
        _ => return Err(RetentionError::InvalidPayload.into()),
    };
    Ok((generation, saved))
}

pub struct Checkpoint {
    pub(super) generation: u32,
    pub(super) elapsed: Option<Elapsed>,
}

/// Consume even malformed checkpoints before the first callback. Failure to
/// invalidate is a hard boot error because a later reset could replay the bank.
pub(super) fn take<S: Obligations>(
    bank: &mut dyn RtcWordBank,
    cause: Boot,
) -> Result<Option<Checkpoint>, Error> {
    if bank.len_words() == 0 {
        return Ok(None);
    }
    let header = bank.read_word(HEADER);
    store(bank, HEADER, 0)?;
    let Boot::DeepSleep(wake) = cause else {
        return Ok(None);
    };
    if header != MAGIC {
        return Ok(None);
    }
    let Ok((generation, saved)) = validate::<S>(bank) else {
        return Ok(None);
    };
    Ok(Some(Checkpoint {
        generation,
        elapsed: Elapsed::between(saved, wake),
    }))
}
