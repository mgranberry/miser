//! Fence-separated torn-write-safe RTC retention slot framing and [`RtcMarginRetention`].

use crate::rtc_margin::{RtcMarginEstimator, RtcPolicy, RTC_MARGIN_PAYLOAD_WORDS};

/// Shared 16-bit magic prefix (`"MR"` = `0x4D52`) placed in bits `16..=31` of every
/// RTC retention slot header word.
pub const RTC_RETENTION_MAGIC: u16 = 0x4D52;

pub const RTC_MARGIN_RETENTION_WORDS: usize =
    RtcRetentionSlot::<RTC_MARGIN_PAYLOAD_WORDS>::TOTAL_WORDS;
const MARGIN_RETENTION_VERSION: u8 = 2;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum RtcBlockTag {
    ClockPlan = 1,
    MarginHistogram = 2,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RetentionError {
    EmptyOrTorn,
    TagOrVersionMismatch,
    ChecksumMismatch,
    InvalidPayload,
}

#[inline]
pub const fn encode_header_with_magic(magic: u16, tag: RtcBlockTag, version: u8) -> u32 {
    ((magic as u32) << 16) | ((tag as u32) << 8) | (version as u32)
}

#[inline]
pub const fn encode_header(tag: RtcBlockTag, version: u8) -> u32 {
    encode_header_with_magic(RTC_RETENTION_MAGIC, tag, version)
}

#[inline]
pub const fn checksum_slot<const N: usize>(header: u32, payload: &[u32; N]) -> u32 {
    let mut acc: u32 = 0xA55A_3C96 ^ header;
    let mut i = 0usize;
    while i < N {
        acc = acc.rotate_left(5) ^ payload[i];
        i += 1;
    }
    acc
}

/// Hardware-agnostic raw word bank in retained SRAM across sleep cycles.
pub trait RtcWordStorage<const TOTAL: usize> {
    fn read_words(&self) -> [u32; TOTAL];
    fn write_word(&mut self, index: usize, value: u32);

    #[inline]
    fn commit_fence(&mut self) {
        core::sync::atomic::compiler_fence(core::sync::atomic::Ordering::SeqCst);
    }
}

impl<const TOTAL: usize> RtcWordStorage<TOTAL> for [u32; TOTAL] {
    #[inline]
    fn read_words(&self) -> [u32; TOTAL] {
        *self
    }

    #[inline]
    fn write_word(&mut self, index: usize, value: u32) {
        self[index] = value;
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RtcRetentionSlot<const N: usize, const MAGIC: u16 = RTC_RETENTION_MAGIC>;

impl<const N: usize, const MAGIC: u16> RtcRetentionSlot<N, MAGIC> {
    pub const TOTAL_WORDS: usize = N + 2;

    pub const fn encode_to_slice(
        tag: RtcBlockTag,
        version: u8,
        payload: &[u32; N],
        out: &mut [u32],
    ) -> bool {
        if out.len() != Self::TOTAL_WORDS {
            return false;
        }
        let header = encode_header_with_magic(MAGIC, tag, version);
        let csum = checksum_slot(header, payload);
        out[0] = header;
        let mut i = 0usize;
        while i < N {
            out[1 + i] = payload[i];
            i += 1;
        }
        out[1 + N] = csum;
        true
    }

    /// Ordered 4-phase torn-write-safe commit (`invalidate -> payload -> checksum -> commit`).
    pub fn write_committed<W, F>(
        tag: RtcBlockTag,
        version: u8,
        payload: &[u32; N],
        mut write_word: W,
        mut fence: F,
    ) where
        W: FnMut(usize, u32),
        F: FnMut(),
    {
        let header = encode_header_with_magic(MAGIC, tag, version);
        let csum = checksum_slot(header, payload);

        write_word(0, 0);
        fence();

        let mut i = 0usize;
        while i < N {
            write_word(1 + i, payload[i]);
            i += 1;
        }

        write_word(1 + N, csum);
        fence();

        write_word(0, header);
        fence();
    }

    pub fn save_to<const TOTAL: usize, S: RtcWordStorage<TOTAL>>(
        storage: &mut S,
        tag: RtcBlockTag,
        version: u8,
        payload: &[u32; N],
    ) -> bool {
        if TOTAL != Self::TOTAL_WORDS {
            return false;
        }
        let header = encode_header_with_magic(MAGIC, tag, version);
        let csum = checksum_slot(header, payload);

        storage.write_word(0, 0);
        storage.commit_fence();

        let mut i = 0usize;
        while i < N {
            storage.write_word(1 + i, payload[i]);
            i += 1;
        }
        storage.write_word(1 + N, csum);
        storage.commit_fence();

        storage.write_word(0, header);
        storage.commit_fence();
        true
    }

    pub fn load_from<const TOTAL: usize, S: RtcWordStorage<TOTAL>>(
        storage: &S,
        expected_tag: RtcBlockTag,
        expected_version: u8,
    ) -> Result<[u32; N], RetentionError> {
        let words = storage.read_words();
        Self::validate(&words, expected_tag, expected_version)
    }

    pub const fn validate(
        words: &[u32],
        expected_tag: RtcBlockTag,
        expected_version: u8,
    ) -> Result<[u32; N], RetentionError> {
        if words.len() != Self::TOTAL_WORDS {
            return Err(RetentionError::EmptyOrTorn);
        }
        let header = words[0];
        if (header >> 16) as u16 != MAGIC {
            return Err(RetentionError::EmptyOrTorn);
        }
        if header != encode_header_with_magic(MAGIC, expected_tag, expected_version) {
            return Err(RetentionError::TagOrVersionMismatch);
        }
        let mut payload = [0u32; N];
        let mut i = 0usize;
        while i < N {
            payload[i] = words[1 + i];
            i += 1;
        }
        if words[1 + N] != checksum_slot(header, &payload) {
            return Err(RetentionError::ChecksumMismatch);
        }
        Ok(payload)
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct RtcMarginRetention;

impl RtcMarginRetention {
    pub fn save_to<S: RtcWordStorage<RTC_MARGIN_RETENTION_WORDS>>(
        storage: &mut S,
        estimator: &RtcMarginEstimator,
    ) -> bool {
        let payload = estimator.encode_retention_payload();
        RtcRetentionSlot::<RTC_MARGIN_PAYLOAD_WORDS>::save_to(
            storage,
            RtcBlockTag::MarginHistogram,
            MARGIN_RETENTION_VERSION,
            &payload,
        )
    }

    pub fn load_from<S: RtcWordStorage<RTC_MARGIN_RETENTION_WORDS>>(
        storage: &S,
        expected_policy: RtcPolicy,
    ) -> Result<RtcMarginEstimator, RetentionError> {
        let payload = RtcRetentionSlot::<RTC_MARGIN_PAYLOAD_WORDS>::load_from(
            storage,
            RtcBlockTag::MarginHistogram,
            MARGIN_RETENTION_VERSION,
        )?;
        RtcMarginEstimator::decode_retention_payload(&payload, expected_policy)
            .ok_or(RetentionError::InvalidPayload)
    }
}
