//! Fence-separated torn-write-safe RTC retention framing, zero-stack-scratch streaming
//! [`RtcStorable`] trait, index-addressed [`RtcWordBank`], move-only [`RtcSlotHandle`]
//! arena allocator, and [`RtcMarginRetention`].

use core::marker::PhantomData;

use crate::rtc_margin::{RtcMarginEstimator, RtcPolicy, RTC_MARGIN_PAYLOAD_WORDS};

/// Shared 16-bit magic prefix (`"MR"` = `0x4D52`) placed in bits `16..=31` of every
/// RTC retention slot header word.
pub const RTC_RETENTION_MAGIC: u16 = 0x4D52;

pub const RTC_MARGIN_RETENTION_WORDS: usize =
    RtcRetentionSlot::<RTC_MARGIN_PAYLOAD_WORDS>::TOTAL_WORDS;
const MARGIN_RETENTION_VERSION: u8 = 2;

/// Open 8-bit RTC retention block tag (`0` invalid; `0x01..=0x0F` reserved by `miser`;
/// `0x10..=0xFF` available for downstream client domains).
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
#[repr(transparent)]
pub struct RtcBlockTag(pub u8);

impl RtcBlockTag {
    /// Reserved `miser` tag for sleep-clock retention (`0x01`).
    pub const CLOCK_PLAN: Self = Self(0x01);
    /// Reserved `miser` tag for RC drift histogram retention (`0x02`).
    pub const MARGIN_HISTOGRAM: Self = Self(0x02);
    /// Reserved `miser` tag for retained periodic slot schedules (`0x03`).
    pub const SLOT_SCHEDULE: Self = Self(0x03);
    /// First tag value reserved for downstream client domains (`0x10..=0xFF`).
    pub const CLIENT_DOMAIN_MIN: u8 = 0x10;

    /// Construct a validated non-zero [`RtcBlockTag`], returning `None` for `0`.
    #[inline]
    pub const fn new(raw: u8) -> Option<Self> {
        if raw == 0 {
            None
        } else {
            Some(Self(raw))
        }
    }

    /// Raw 8-bit wire tag value.
    #[inline]
    pub const fn raw(self) -> u8 {
        self.0
    }

    /// Returns `true` when the tag is non-zero (`1..=255`).
    #[inline]
    pub const fn is_valid(self) -> bool {
        self.0 != 0
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RetentionError {
    EmptyOrTorn,
    TagOrVersionMismatch,
    ChecksumMismatch,
    InvalidPayload,
    InvalidTag,
    BankTooSmall,
}

#[inline]
pub const fn encode_header_with_magic(magic: u16, tag: RtcBlockTag, version: u8) -> u32 {
    ((magic as u32) << 16) | ((tag.0 as u32) << 8) | (version as u32)
}

#[inline]
pub const fn encode_header(tag: RtcBlockTag, version: u8) -> u32 {
    encode_header_with_magic(RTC_RETENTION_MAGIC, tag, version)
}

/// Initial accumulator value for the rotate-XOR slot checksum.
#[inline]
pub const fn checksum_init(header: u32) -> u32 {
    0xA55A_3C96 ^ header
}

/// Fold one payload word into the streaming rotate-XOR slot checksum.
#[inline]
pub const fn checksum_step(acc: u32, word: u32) -> u32 {
    acc.rotate_left(5) ^ word
}

#[inline]
pub const fn checksum_slot<const N: usize>(header: u32, payload: &[u32; N]) -> u32 {
    let mut acc = checksum_init(header);
    let mut i = 0usize;
    while i < N {
        acc = checksum_step(acc, payload[i]);
        i += 1;
    }
    acc
}

/// Zero-stack-scratch streaming contract for types stashed in retained RTC RAM.
///
/// Implementations emit payload words one `u32` at a time via [`Self::payload_word`] and
/// decode directly from `read_word` via [`Self::decode_from_words`], avoiding large
/// `[u32; N]` arrays on Embassy async future stacks.
pub trait RtcStorable: Sized {
    /// Non-zero block tag (`0x01..=0x0F` reserved by `miser`; `0x10..=0xFF` client domains).
    const TAG: RtcBlockTag;
    /// Format version byte encoded into the slot header.
    const VERSION: u8;
    /// Exact number of `u32` payload words (slot footprint is `PAYLOAD_WORDS + 2` words).
    const PAYLOAD_WORDS: usize;

    /// Return payload word `idx` (`0..Self::PAYLOAD_WORDS`) without allocating stack scratch.
    fn payload_word(&self, idx: usize) -> u32;

    /// Decode `Self` by streaming payload words `0..Self::PAYLOAD_WORDS` via `read_word`.
    fn decode_from_words(read_word: impl Fn(usize) -> u32) -> Result<Self, RetentionError>;

    /// Check semantic validity without retaining a decoded value. Large records
    /// should share a streaming validator with their decoder to avoid stack copies.
    fn validate_words(read_word: impl Fn(usize) -> u32) -> Result<(), RetentionError> {
        Self::decode_from_words(read_word).map(drop)
    }
}

/// Index-addressed retained word bank (e.g., `[u32; K]`, `&mut [u32]`, `EspRtcFastWords<K>`).
pub trait RtcWordBank {
    /// Total number of `u32` words available in this bank.
    fn len_words(&self) -> usize;
    /// Read word at `index` (`0..self.len_words()`).
    fn read_word(&self, index: usize) -> u32;
    /// Write `value` to `index` (`0..self.len_words()`).
    fn write_word(&mut self, index: usize, value: u32);

    /// Compiler/hardware fence separating the 4 phases of torn-write-safe commits.
    #[inline]
    fn commit_fence(&mut self) {
        core::sync::atomic::compiler_fence(core::sync::atomic::Ordering::SeqCst);
    }
}

impl<const K: usize> RtcWordBank for [u32; K] {
    #[inline]
    fn len_words(&self) -> usize {
        K
    }

    #[inline]
    fn read_word(&self, index: usize) -> u32 {
        self[index]
    }

    #[inline]
    fn write_word(&mut self, index: usize, value: u32) {
        self[index] = value;
    }
}

impl RtcWordBank for [u32] {
    #[inline]
    fn len_words(&self) -> usize {
        self.len()
    }

    #[inline]
    fn read_word(&self, index: usize) -> u32 {
        self[index]
    }

    #[inline]
    fn write_word(&mut self, index: usize, value: u32) {
        self[index] = value;
    }
}

impl<B: RtcWordBank + ?Sized> RtcWordBank for &mut B {
    #[inline]
    fn len_words(&self) -> usize {
        (**self).len_words()
    }

    #[inline]
    fn read_word(&self, index: usize) -> u32 {
        (**self).read_word(index)
    }

    #[inline]
    fn write_word(&mut self, index: usize, value: u32) {
        (**self).write_word(index, value);
    }

    #[inline]
    fn commit_fence(&mut self) {
        (**self).commit_fence();
    }
}

/// Monotonic arena allocator that partitions a retained [`RtcWordBank`] into
/// non-overlapping, typed, move-only [`RtcSlotHandle`] capabilities.
#[derive(Debug)]
pub struct RtcAllocator<const MAGIC: u16 = RTC_RETENTION_MAGIC> {
    capacity_words: usize,
    next_word: usize,
}

impl RtcAllocator<RTC_RETENTION_MAGIC> {
    /// Create an allocator using the default [`RTC_RETENTION_MAGIC`] over `capacity_words` words.
    #[inline]
    pub const fn new(capacity_words: usize) -> Self {
        Self::new_with_magic(capacity_words)
    }

    /// Create an allocator using the default [`RTC_RETENTION_MAGIC`] sized to `bank.len_words()`.
    #[inline]
    pub fn for_bank<B: RtcWordBank + ?Sized>(bank: &B) -> Self {
        Self::for_bank_with_magic(bank)
    }
}

impl<const MAGIC: u16> RtcAllocator<MAGIC> {
    /// Create an allocator with explicit `MAGIC` over a bank of `capacity_words` 32-bit words.
    #[inline]
    pub const fn new_with_magic(capacity_words: usize) -> Self {
        Self {
            capacity_words,
            next_word: 0,
        }
    }

    /// Create an allocator with explicit `MAGIC` sized to `bank.len_words()`.
    #[inline]
    pub fn for_bank_with_magic<B: RtcWordBank + ?Sized>(bank: &B) -> Self {
        Self::new_with_magic(bank.len_words())
    }

    /// Number of `u32` words carved so far.
    #[inline]
    pub const fn used_words(&self) -> usize {
        self.next_word
    }

    /// Number of `u32` words remaining in this arena.
    #[inline]
    pub const fn remaining_words(&self) -> usize {
        self.capacity_words.saturating_sub(self.next_word)
    }

    /// Carve a unique, non-overlapping slot for `T` (`T::PAYLOAD_WORDS + 2` words).
    ///
    /// Fails closed without mutating the allocator cursor if `T::TAG` is `0` (`InvalidTag`)
    /// or if the arena lacks capacity or exceeds `u16::MAX` base words (`BankTooSmall`).
    pub fn carve<T: RtcStorable>(&mut self) -> Result<RtcSlotHandle<T, MAGIC>, RetentionError> {
        if !T::TAG.is_valid() {
            return Err(RetentionError::InvalidTag);
        }
        let Some(total_words) = T::PAYLOAD_WORDS.checked_add(2) else {
            return Err(RetentionError::BankTooSmall);
        };
        Ok(RtcSlotHandle {
            base_word: self.reserve(total_words)?,
            _ty: PhantomData,
        })
    }

    pub(crate) fn reserve(&mut self, total_words: usize) -> Result<u16, RetentionError> {
        let Some(end) = self.next_word.checked_add(total_words) else {
            return Err(RetentionError::BankTooSmall);
        };
        if end > self.capacity_words || self.next_word > u16::MAX as usize {
            return Err(RetentionError::BankTooSmall);
        }
        let base_word = self.next_word as u16;
        self.next_word = end;
        Ok(base_word)
    }
}

/// Move-only `#[must_use]` capability handle for a carved, non-overlapping RTC retention slot.
///
/// Intentionally does not implement `Clone` or `Copy` so only one subsystem owns writes to
/// its `[base_word .. base_word + T::PAYLOAD_WORDS + 2)` slice of the shared [`RtcWordBank`].
///
/// ```compile_fail
/// use miser::retention::{RtcAllocator, RtcBlockTag, RtcSlotHandle, RtcStorable, RetentionError};
/// struct Demo(u32);
/// impl RtcStorable for Demo {
///     const TAG: RtcBlockTag = RtcBlockTag(0x10);
///     const VERSION: u8 = 1;
///     const PAYLOAD_WORDS: usize = 1;
///     fn payload_word(&self, _idx: usize) -> u32 { self.0 }
///     fn decode_from_words(read_word: impl Fn(usize) -> u32) -> Result<Self, RetentionError> {
///         Ok(Self(read_word(0)))
///     }
/// }
/// fn require_clone<T: Clone>(_: T) {}
/// let mut alloc = RtcAllocator::new(8);
/// let handle: RtcSlotHandle<Demo> = alloc.carve().unwrap();
/// require_clone(handle);
/// ```
///
/// Compiling twin:
/// ```
/// use miser::retention::{RtcAllocator, RtcBlockTag, RtcSlotHandle, RtcStorable, RetentionError};
/// #[derive(Debug, PartialEq, Eq)]
/// struct Demo(u32);
/// impl RtcStorable for Demo {
///     const TAG: RtcBlockTag = RtcBlockTag(0x10);
///     const VERSION: u8 = 1;
///     const PAYLOAD_WORDS: usize = 1;
///     fn payload_word(&self, _idx: usize) -> u32 { self.0 }
///     fn decode_from_words(read_word: impl Fn(usize) -> u32) -> Result<Self, RetentionError> {
///         Ok(Self(read_word(0)))
///     }
/// }
/// let mut bank = [0u32; 8];
/// let mut alloc = RtcAllocator::for_bank(&bank);
/// let handle: RtcSlotHandle<Demo> = alloc.carve().unwrap();
/// handle.stash(&mut bank, &Demo(0x1234_5678)).unwrap();
/// assert_eq!(handle.restore(&bank), Ok(Demo(0x1234_5678)));
/// ```
#[must_use = "RtcSlotHandle is a unique capability for a carved RTC retention slot"]
#[derive(Debug)]
pub struct RtcSlotHandle<T: RtcStorable, const MAGIC: u16 = RTC_RETENTION_MAGIC> {
    base_word: u16,
    _ty: PhantomData<T>,
}

impl<T: RtcStorable, const MAGIC: u16> RtcSlotHandle<T, MAGIC> {
    /// Total `u32` words occupied by this slot (`header + PAYLOAD_WORDS + checksum`).
    pub const TOTAL_WORDS: usize = T::PAYLOAD_WORDS + 2;

    /// Starting word offset inside the [`RtcWordBank`].
    #[inline]
    pub const fn base_word(&self) -> u16 {
        self.base_word
    }

    /// Total number of `u32` words occupied by this slot.
    #[inline]
    pub const fn word_len(&self) -> usize {
        Self::TOTAL_WORDS
    }

    /// Begin a two-phase linear RTC staging transaction (`hdr=0 -> fence`).
    ///
    /// The returned [`RtcStagingTx`] MUST be explicitly finalized via [`RtcStagingTx::commit`]
    /// or [`RtcStagingTx::abort`] (dropping mid-stage trips a zero-release-cost drop-bomb in
    /// tests/debug/Kani).
    pub fn begin_stash<'a, B: RtcWordBank + ?Sized>(
        &self,
        bank: &'a mut B,
    ) -> Result<RtcStagingTx<'a, T, B, MAGIC>, RetentionError> {
        if !T::TAG.is_valid() {
            return Err(RetentionError::InvalidTag);
        }
        let base = usize::from(self.base_word);
        let Some(end) = base.checked_add(Self::TOTAL_WORDS) else {
            return Err(RetentionError::BankTooSmall);
        };
        if end > bank.len_words() {
            return Err(RetentionError::BankTooSmall);
        }

        // Phase 1: invalidate header before overwriting payload.
        bank.write_word(base, 0);
        bank.commit_fence();

        let header = encode_header_with_magic(MAGIC, T::TAG, T::VERSION);
        Ok(RtcStagingTx {
            bank,
            base,
            header,
            checksum: checksum_init(header),
            payload_written: false,
            _ty: PhantomData,
        })
    }

    /// Commit `value` into `bank` using the 4-phase torn-write-safe protocol
    /// (`hdr=0 -> fence -> payload[0..N] -> csum -> fence -> hdr -> fence`) with
    /// zero stack scratch.
    pub fn stash<B: RtcWordBank + ?Sized>(
        &self,
        bank: &mut B,
        value: &T,
    ) -> Result<(), RetentionError> {
        let mut tx = self.begin_stash(bank)?;
        tx.write_payload(value);
        tx.commit()
    }

    /// Validate header magic/tag/version and streaming rotate-XOR checksum, then decode `T`
    /// directly from `bank` with zero stack scratch.
    pub fn restore<B: RtcWordBank + ?Sized>(&self, bank: &B) -> Result<T, RetentionError> {
        self.check_frame(bank)?;
        T::decode_from_words(|i| self.payload(bank, i))
    }

    pub(crate) fn payload<B: RtcWordBank + ?Sized>(&self, bank: &B, i: usize) -> u32 {
        assert!(i < T::PAYLOAD_WORDS);
        bank.read_word(usize::from(self.base_word) + 1 + i)
    }

    pub(crate) fn check_frame<B: RtcWordBank + ?Sized>(
        &self,
        bank: &B,
    ) -> Result<(), RetentionError> {
        if !T::TAG.is_valid() {
            return Err(RetentionError::InvalidTag);
        }
        let base = usize::from(self.base_word);
        let Some(end) = base.checked_add(Self::TOTAL_WORDS) else {
            return Err(RetentionError::BankTooSmall);
        };
        if end > bank.len_words() {
            return Err(RetentionError::BankTooSmall);
        }

        let header = bank.read_word(base);
        if (header >> 16) as u16 != MAGIC {
            return Err(RetentionError::EmptyOrTorn);
        }
        if header != encode_header_with_magic(MAGIC, T::TAG, T::VERSION) {
            return Err(RetentionError::TagOrVersionMismatch);
        }

        let mut acc = checksum_init(header);
        let mut i = 0usize;
        while i < T::PAYLOAD_WORDS {
            acc = checksum_step(acc, bank.read_word(base + 1 + i));
            i += 1;
        }
        if bank.read_word(base + 1 + T::PAYLOAD_WORDS) != acc {
            return Err(RetentionError::ChecksumMismatch);
        }

        Ok(())
    }

    /// Invalidate this slot's header word (`0`) and fence.
    pub fn invalidate<B: RtcWordBank + ?Sized>(&self, bank: &mut B) -> Result<(), RetentionError> {
        let base = usize::from(self.base_word);
        let Some(end) = base.checked_add(Self::TOTAL_WORDS) else {
            return Err(RetentionError::BankTooSmall);
        };
        if end > bank.len_words() {
            return Err(RetentionError::BankTooSmall);
        }
        bank.write_word(base, 0);
        bank.commit_fence();
        Ok(())
    }
}

/// Move-only (`!Clone`, `!Copy`) linear staging transaction minted by
/// [`RtcSlotHandle::begin_stash`].
///
/// Must be explicitly finalized via [`Self::commit`] or [`Self::abort`]. Dropping without
/// finalizing trips a zero-release-cost drop-bomb in `test`, `debug_assertions`, and `kani`.
///
/// ```compile_fail
/// use miser::retention::{RtcAllocator, RtcBlockTag, RtcSlotHandle, RtcStorable, RetentionError};
/// struct Demo(u32);
/// impl RtcStorable for Demo {
///     const TAG: RtcBlockTag = RtcBlockTag(0x10);
///     const VERSION: u8 = 1;
///     const PAYLOAD_WORDS: usize = 1;
///     fn payload_word(&self, _idx: usize) -> u32 { self.0 }
///     fn decode_from_words(read_word: impl Fn(usize) -> u32) -> Result<Self, RetentionError> {
///         Ok(Self(read_word(0)))
///     }
/// }
/// fn require_clone<T: Clone>(_: T) {}
/// let mut bank = [0u32; 8];
/// let mut alloc = RtcAllocator::for_bank(&bank);
/// let handle: RtcSlotHandle<Demo> = alloc.carve().unwrap();
/// let tx = handle.begin_stash(&mut bank).unwrap();
/// require_clone(tx);
/// ```
///
/// Compiling twin:
/// ```
/// use miser::retention::{RtcAllocator, RtcBlockTag, RtcSlotHandle, RtcStorable, RetentionError};
/// #[derive(Debug, PartialEq, Eq)]
/// struct Demo(u32);
/// impl RtcStorable for Demo {
///     const TAG: RtcBlockTag = RtcBlockTag(0x10);
///     const VERSION: u8 = 1;
///     const PAYLOAD_WORDS: usize = 1;
///     fn payload_word(&self, _idx: usize) -> u32 { self.0 }
///     fn decode_from_words(read_word: impl Fn(usize) -> u32) -> Result<Self, RetentionError> {
///         Ok(Self(read_word(0)))
///     }
/// }
/// let mut bank = [0u32; 8];
/// let mut alloc = RtcAllocator::for_bank(&bank);
/// let handle: RtcSlotHandle<Demo> = alloc.carve().unwrap();
/// let mut tx = handle.begin_stash(&mut bank).unwrap();
/// tx.write_payload(&Demo(0xABCD_1234));
/// tx.commit().unwrap();
/// assert_eq!(handle.restore(&bank), Ok(Demo(0xABCD_1234)));
/// ```
#[must_use = "RtcStagingTx must be explicitly finalized via commit() or abort()"]
pub struct RtcStagingTx<
    'a,
    T: RtcStorable,
    B: RtcWordBank + ?Sized,
    const MAGIC: u16 = RTC_RETENTION_MAGIC,
> {
    bank: &'a mut B,
    base: usize,
    header: u32,
    checksum: u32,
    payload_written: bool,
    _ty: PhantomData<T>,
}

impl<T: RtcStorable, B: RtcWordBank + ?Sized, const MAGIC: u16> RtcStagingTx<'_, T, B, MAGIC> {
    /// Phase 2: stream payload words into the bank and fold the rotate-XOR checksum.
    pub fn write_payload(&mut self, value: &T) {
        let mut acc = checksum_init(self.header);
        let mut i = 0usize;
        while i < T::PAYLOAD_WORDS {
            let w = value.payload_word(i);
            acc = checksum_step(acc, w);
            self.bank.write_word(self.base + 1 + i, w);
            i += 1;
        }
        self.checksum = acc;
        self.payload_written = true;
    }

    /// Phases 3 & 4: write checksum, fence, commit header word, fence, and disarm.
    ///
    /// Fails closed with [`RetentionError::EmptyOrTorn`] (keeping header invalidated) if
    /// [`Self::write_payload`] was not called before `commit()`.
    pub fn commit(self) -> Result<(), RetentionError> {
        let res = if !self.payload_written {
            self.bank.write_word(self.base, 0);
            self.bank.commit_fence();
            Err(RetentionError::EmptyOrTorn)
        } else {
            self.bank
                .write_word(self.base + 1 + T::PAYLOAD_WORDS, self.checksum);
            self.bank.commit_fence();
            self.bank.write_word(self.base, self.header);
            self.bank.commit_fence();
            Ok(())
        };
        core::mem::forget(self);
        res
    }

    /// Explicitly abort the staged write, leaving header invalidated (`0`), and disarm.
    pub fn abort(self) {
        self.bank.write_word(self.base, 0);
        self.bank.commit_fence();
        core::mem::forget(self);
    }
}

#[cfg(any(test, debug_assertions, kani))]
impl<T: RtcStorable, B: RtcWordBank + ?Sized, const MAGIC: u16> Drop
    for RtcStagingTx<'_, T, B, MAGIC>
{
    fn drop(&mut self) {
        panic!("RtcStagingTx dropped without explicit commit() or abort()!");
    }
}

impl RtcStorable for RtcMarginEstimator {
    const TAG: RtcBlockTag = RtcBlockTag::MARGIN_HISTOGRAM;
    const VERSION: u8 = MARGIN_RETENTION_VERSION;
    const PAYLOAD_WORDS: usize = RTC_MARGIN_PAYLOAD_WORDS;

    #[inline]
    fn payload_word(&self, idx: usize) -> u32 {
        self.retention_payload_word(idx)
    }

    fn decode_from_words(read_word: impl Fn(usize) -> u32) -> Result<Self, RetentionError> {
        Self::decode_retention_words(read_word).ok_or(RetentionError::InvalidPayload)
    }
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
        if !tag.is_valid() || out.len() != Self::TOTAL_WORDS {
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
        if !tag.is_valid() {
            return;
        }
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
        if !tag.is_valid() || TOTAL != Self::TOTAL_WORDS {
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
        if !expected_tag.is_valid() {
            return Err(RetentionError::InvalidTag);
        }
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
            RtcBlockTag::MARGIN_HISTOGRAM,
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
            RtcBlockTag::MARGIN_HISTOGRAM,
            MARGIN_RETENTION_VERSION,
        )?;
        RtcMarginEstimator::decode_retention_payload(&payload, expected_policy)
            .ok_or(RetentionError::InvalidPayload)
    }
}
