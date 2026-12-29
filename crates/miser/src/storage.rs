//! Rollback-safe 3-sector NOR flash configuration store and 4-byte word-stride boot-loop log.

use crate::battery::{is_battery_safe_for_flash_write, BatteryChemistry};
use crate::tlv::{crc16_ccitt_false, crc16_ccitt_false_update};

pub const SECTOR_SIZE: usize = 4_096;
pub const STORE_SECTORS: usize = 3;
pub const SLOT_HEADER_LEN: usize = 16;
pub const BOOT_LOG_ENTRIES: usize = 1_023;
pub const BOOT_LOOP_THRESHOLD: u16 = 3;
pub const BOOT_LOOP_DEFAULTS_THRESHOLD: u16 = 6;

pub const CONFIG_SLOT_MAGIC: [u8; 4] = *b"MHCF";
pub const BOOT_LOG_MAGIC: [u8; 4] = *b"MHB1";

pub const BOOT_ENTRY_ERASED: u32 = 0xFFFF_FFFF;
pub const BOOT_ENTRY_STARTED: u32 = 0xFFFF_FFFE;
pub const BOOT_ENTRY_HEALTHY: u32 = 0xFFFF_FFFC;

/// Zero-cost validated NOR flash sector index (`0..STORE_SECTORS`).
///
/// ```compile_fail
/// use miser::storage::SectorIdx;
/// let _forged = SectorIdx(9);
/// ```
///
/// Compiling twin:
/// ```
/// use miser::storage::{FailedSectors, SectorIdx};
/// assert_eq!(SectorIdx::new(3), None);
/// let mut failed = FailedSectors::SLOT_A;
/// assert!(failed.contains_sector(SectorIdx::SECTOR_A));
/// failed.clear_sector(SectorIdx::SECTOR_A);
/// assert!(!failed.contains_sector(SectorIdx::SECTOR_A));
/// ```
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
#[repr(transparent)]
pub struct SectorIdx(u8);

impl SectorIdx {
    pub const SECTOR_A: Self = Self(0);
    pub const SECTOR_B: Self = Self(1);
    pub const SECTOR_BOOT_LOG: Self = Self(2);

    /// Construct a validated [`SectorIdx`], returning `None` if `raw >= STORE_SECTORS`.
    #[inline]
    pub const fn new(raw: u8) -> Option<Self> {
        if (raw as usize) < STORE_SECTORS {
            Some(Self(raw))
        } else {
            None
        }
    }

    #[inline]
    pub const fn raw(self) -> u8 {
        self.0
    }

    #[inline]
    pub const fn as_usize(self) -> usize {
        self.0 as usize
    }
}

/// Zero-cost validated non-zero `"MHCF"` slot generation (`1..=u32::MAX`).
///
/// ```compile_fail
/// use miser::storage::SlotGeneration;
/// let _forged = SlotGeneration(0);
/// ```
///
/// Compiling twin:
/// ```
/// use miser::storage::SlotGeneration;
/// assert_eq!(SlotGeneration::new(0), None);
/// let g = SlotGeneration::new(1).unwrap();
/// assert_eq!(g.checked_next(), SlotGeneration::new(2));
/// ```
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
#[repr(transparent)]
pub struct SlotGeneration(u32);

impl SlotGeneration {
    /// Construct a validated [`SlotGeneration`], returning `None` for `0`.
    #[inline]
    pub const fn new(raw: u32) -> Option<Self> {
        if raw == 0 {
            None
        } else {
            Some(Self(raw))
        }
    }

    #[inline]
    pub const fn raw(self) -> u32 {
        self.0
    }

    #[inline]
    pub const fn checked_next(self) -> Option<Self> {
        match self.0.checked_add(1) {
            Some(next) => Some(Self(next)),
            None => None,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum StorageError {
    OutOfBounds,
    Unaligned,
    IllegalBitRise,
    PayloadTooLarge,
    InvalidHeader,
    CrcMismatch,
    LowBattery,
    UnconfirmedBoot,
    AlreadyCommittedThisBoot,
    SequenceExhausted,
    VerifyFailed,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct WordProgram;

impl WordProgram {
    pub const fn can_program(existing: u32, next: u32) -> bool {
        (next & !existing) == 0
    }

    pub fn apply(existing: u32, next: u32) -> Result<u32, StorageError> {
        if !Self::can_program(existing, next) {
            return Err(StorageError::IllegalBitRise);
        }
        Ok(existing & next)
    }
}

pub trait NorFlashRegion {
    fn sector_count(&self) -> usize;
    fn read(&self, sector: usize, offset: usize, out: &mut [u8]) -> Result<(), StorageError>;
    fn erase_sector(&mut self, sector: usize) -> Result<(), StorageError>;
    fn program_word(&mut self, sector: usize, offset: usize, word: u32)
        -> Result<(), StorageError>;
    fn program_bytes(
        &mut self,
        sector: usize,
        offset: usize,
        data: &[u8],
    ) -> Result<(), StorageError>;
}

pub struct InMemoryNorFlash<const SECTORS: usize> {
    data: [[u8; SECTOR_SIZE]; SECTORS],
}

impl<const SECTORS: usize> Default for InMemoryNorFlash<SECTORS> {
    fn default() -> Self {
        Self::new()
    }
}

impl<const SECTORS: usize> InMemoryNorFlash<SECTORS> {
    pub const fn new() -> Self {
        Self {
            data: [[0xFFu8; SECTOR_SIZE]; SECTORS],
        }
    }
}

impl<const SECTORS: usize> NorFlashRegion for InMemoryNorFlash<SECTORS> {
    fn sector_count(&self) -> usize {
        SECTORS
    }

    fn read(&self, sector: usize, offset: usize, out: &mut [u8]) -> Result<(), StorageError> {
        if sector >= SECTORS || offset.saturating_add(out.len()) > SECTOR_SIZE {
            return Err(StorageError::OutOfBounds);
        }
        out.copy_from_slice(&self.data[sector][offset..offset + out.len()]);
        Ok(())
    }

    fn erase_sector(&mut self, sector: usize) -> Result<(), StorageError> {
        if sector >= SECTORS {
            return Err(StorageError::OutOfBounds);
        }
        let mut i = 0usize;
        while i < SECTOR_SIZE {
            self.data[sector][i] = 0xFF;
            i += 1;
        }
        Ok(())
    }

    fn program_word(
        &mut self,
        sector: usize,
        offset: usize,
        word: u32,
    ) -> Result<(), StorageError> {
        if sector >= SECTORS || offset.saturating_add(4) > SECTOR_SIZE {
            return Err(StorageError::OutOfBounds);
        }
        if !offset.is_multiple_of(4) {
            return Err(StorageError::Unaligned);
        }
        let cur_bytes = [
            self.data[sector][offset],
            self.data[sector][offset + 1],
            self.data[sector][offset + 2],
            self.data[sector][offset + 3],
        ];
        let existing = u32::from_le_bytes(cur_bytes);
        let merged = WordProgram::apply(existing, word)?;
        self.data[sector][offset..offset + 4].copy_from_slice(&merged.to_le_bytes());
        Ok(())
    }

    fn program_bytes(
        &mut self,
        sector: usize,
        offset: usize,
        data: &[u8],
    ) -> Result<(), StorageError> {
        if sector >= SECTORS || offset.saturating_add(data.len()) > SECTOR_SIZE {
            return Err(StorageError::OutOfBounds);
        }
        let mut i = 0usize;
        while i < data.len() {
            if (data[i] & !self.data[sector][offset + i]) != 0 {
                return Err(StorageError::IllegalBitRise);
            }
            i += 1;
        }
        let mut j = 0usize;
        while j < data.len() {
            self.data[sector][offset + j] &= data[j];
            j += 1;
        }
        Ok(())
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct SlotHeader {
    pub magic: [u8; 4],
    pub seq: u32,
    pub payload_len: u16,
    pub flags: u16,
    pub crc16: u16,
    pub reserved: u16,
}

impl SlotHeader {
    pub const fn encode(&self) -> [u8; SLOT_HEADER_LEN] {
        let s = self.seq.to_le_bytes();
        let pl = self.payload_len.to_le_bytes();
        let fl = self.flags.to_le_bytes();
        let c = self.crc16.to_le_bytes();
        let r = self.reserved.to_le_bytes();
        [
            self.magic[0],
            self.magic[1],
            self.magic[2],
            self.magic[3],
            s[0],
            s[1],
            s[2],
            s[3],
            pl[0],
            pl[1],
            fl[0],
            fl[1],
            c[0],
            c[1],
            r[0],
            r[1],
        ]
    }

    pub fn decode(raw: &[u8; SLOT_HEADER_LEN]) -> Result<Self, StorageError> {
        let magic = [raw[0], raw[1], raw[2], raw[3]];
        if magic != CONFIG_SLOT_MAGIC {
            return Err(StorageError::InvalidHeader);
        }
        let seq = u32::from_le_bytes([raw[4], raw[5], raw[6], raw[7]]);
        if seq == 0 {
            return Err(StorageError::InvalidHeader);
        }
        let payload_len = u16::from_le_bytes([raw[8], raw[9]]);
        if payload_len as usize > SECTOR_SIZE - SLOT_HEADER_LEN {
            return Err(StorageError::PayloadTooLarge);
        }
        let flags = u16::from_le_bytes([raw[10], raw[11]]);
        let crc16 = u16::from_le_bytes([raw[12], raw[13]]);
        let reserved = u16::from_le_bytes([raw[14], raw[15]]);
        if flags != 0 || reserved != 0 {
            return Err(StorageError::InvalidHeader);
        }
        Ok(Self {
            magic,
            seq,
            payload_len,
            flags,
            crc16,
            reserved,
        })
    }
}

pub const fn step_boot_streak(streak: u16, word: u32) -> Option<u16> {
    if word == BOOT_ENTRY_ERASED {
        None
    } else if word == BOOT_ENTRY_HEALTHY {
        Some(0)
    } else {
        Some(streak.saturating_add(1))
    }
}

pub fn compute_boot_streak_words(words: &[u32]) -> u16 {
    let mut streak: u16 = 0;
    let mut i = 0usize;
    while i < words.len() {
        match step_boot_streak(streak, words[i]) {
            None => break,
            Some(next) => streak = next,
        }
        i += 1;
    }
    streak
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct BootLog {
    sector: usize,
    next_slot: u16,
    streak: u16,
}

impl BootLog {
    pub fn open<F: NorFlashRegion>(flash: &mut F, sector: usize) -> Result<Self, StorageError> {
        let mut hdr = [0u8; 4];
        flash.read(sector, 0, &mut hdr)?;
        if hdr != BOOT_LOG_MAGIC {
            flash.erase_sector(sector)?;
            flash.program_word(sector, 0, u32::from_le_bytes(BOOT_LOG_MAGIC))?;
            return Ok(Self {
                sector,
                next_slot: 0,
                streak: 0,
            });
        }

        let mut used: u16 = 0;
        let mut streak: u16 = 0;
        let mut buf = [0u8; 4];
        let mut i = 0usize;
        while i < BOOT_LOG_ENTRIES {
            flash.read(sector, 4 + i * 4, &mut buf)?;
            let w = u32::from_le_bytes(buf);
            match step_boot_streak(streak, w) {
                None => break,
                Some(next) => {
                    streak = next;
                    used = (i + 1) as u16;
                }
            }
            i += 1;
        }

        Ok(Self {
            sector,
            next_slot: used,
            streak,
        })
    }

    pub const fn next_slot(&self) -> usize {
        self.next_slot as usize
    }

    pub const fn unhealthy_streak(&self) -> u16 {
        self.streak
    }

    pub const fn is_boot_healthy(&self) -> bool {
        self.streak == 0
    }

    #[cfg(kani)]
    pub(crate) const fn with_state_for_proof(sector: usize, next_slot: usize, streak: u16) -> Self {
        Self {
            sector,
            next_slot: next_slot as u16,
            streak,
        }
    }

    pub fn record_boot_start<F: NorFlashRegion>(
        &mut self,
        flash: &mut F,
    ) -> Result<u16, StorageError> {
        if (self.next_slot as usize) >= BOOT_LOG_ENTRIES {
            let carry = self.streak.min(BOOT_LOOP_DEFAULTS_THRESHOLD);
            flash.erase_sector(self.sector)?;
            flash.program_word(self.sector, 0, u32::from_le_bytes(BOOT_LOG_MAGIC))?;
            let mut k = 0usize;
            while k < carry as usize {
                flash.program_word(self.sector, 4 + k * 4, BOOT_ENTRY_STARTED)?;
                k += 1;
            }
            self.next_slot = carry;
            self.streak = carry;
        }
        let slot_idx = self.next_slot as usize;
        flash.program_word(self.sector, 4 + slot_idx * 4, BOOT_ENTRY_STARTED)?;
        self.next_slot += 1;
        self.streak = self.streak.saturating_add(1);
        Ok(self.streak)
    }

    pub fn mark_boot_healthy<F: NorFlashRegion>(
        &mut self,
        flash: &mut F,
    ) -> Result<(), StorageError> {
        if self.next_slot == 0 {
            return Ok(());
        }
        let idx = (self.next_slot - 1) as usize;
        flash.program_word(self.sector, 4 + idx * 4, BOOT_ENTRY_HEALTHY)?;
        self.streak = 0;
        Ok(())
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct FailedSectors(u8);

impl FailedSectors {
    pub const NONE: Self = Self(0);
    pub const SLOT_A: Self = Self(1 << PersistentConfigStore::SECTOR_A);
    pub const SLOT_B: Self = Self(1 << PersistentConfigStore::SECTOR_B);
    pub const BOTH: Self =
        Self((1 << PersistentConfigStore::SECTOR_A) | (1 << PersistentConfigStore::SECTOR_B));

    pub const fn is_empty(self) -> bool {
        self.0 == 0
    }

    pub const fn contains(self, sector: usize) -> bool {
        sector < 8 && (self.0 & (1u8 << sector)) != 0
    }

    pub fn clear(&mut self, sector: usize) {
        if sector < 8 {
            self.0 &= !(1u8 << sector);
        }
    }

    #[inline]
    pub const fn contains_sector(self, sector: SectorIdx) -> bool {
        self.contains(sector.as_usize())
    }

    #[inline]
    pub fn clear_sector(&mut self, sector: SectorIdx) {
        self.clear(sector.as_usize());
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct SlotSummary {
    pub seq: u32,
    pub len: usize,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ConfigLoadChoice {
    Primary { sector: usize, seq: u32, len: usize },
    Rollback { sector: usize, seq: u32, len: usize },
    CompiledDefaults,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct SlotSelection {
    pub choice: ConfigLoadChoice,
    pub failed_sectors: FailedSectors,
}

const fn present_failed_sectors(
    slot_a: Option<SlotSummary>,
    slot_b: Option<SlotSummary>,
) -> FailedSectors {
    match (slot_a, slot_b) {
        (Some(_), Some(_)) => FailedSectors::BOTH,
        (Some(_), None) => FailedSectors::SLOT_A,
        (None, Some(_)) => FailedSectors::SLOT_B,
        (None, None) => FailedSectors::NONE,
    }
}

const fn select_rollback_slot(
    slot_a: Option<SlotSummary>,
    slot_b: Option<SlotSummary>,
) -> SlotSelection {
    let (Some(a), Some(b)) = (slot_a, slot_b) else {
        return SlotSelection {
            choice: ConfigLoadChoice::CompiledDefaults,
            failed_sectors: present_failed_sectors(slot_a, slot_b),
        };
    };
    if a.seq > b.seq {
        SlotSelection {
            choice: ConfigLoadChoice::Rollback {
                sector: PersistentConfigStore::SECTOR_B,
                seq: b.seq,
                len: b.len,
            },
            failed_sectors: FailedSectors::SLOT_A,
        }
    } else {
        SlotSelection {
            choice: ConfigLoadChoice::Rollback {
                sector: PersistentConfigStore::SECTOR_A,
                seq: a.seq,
                len: a.len,
            },
            failed_sectors: FailedSectors::SLOT_B,
        }
    }
}

const fn select_primary_choice(
    slot_a: Option<SlotSummary>,
    slot_b: Option<SlotSummary>,
) -> ConfigLoadChoice {
    match (slot_a, slot_b) {
        (Some(a), Some(b)) if a.seq > b.seq => ConfigLoadChoice::Primary {
            sector: PersistentConfigStore::SECTOR_A,
            seq: a.seq,
            len: a.len,
        },
        (Some(_), Some(b)) => ConfigLoadChoice::Primary {
            sector: PersistentConfigStore::SECTOR_B,
            seq: b.seq,
            len: b.len,
        },
        (Some(a), None) => ConfigLoadChoice::Primary {
            sector: PersistentConfigStore::SECTOR_A,
            seq: a.seq,
            len: a.len,
        },
        (None, Some(b)) => ConfigLoadChoice::Primary {
            sector: PersistentConfigStore::SECTOR_B,
            seq: b.seq,
            len: b.len,
        },
        (None, None) => ConfigLoadChoice::CompiledDefaults,
    }
}

pub const fn select_active_slot(
    slot_a: Option<SlotSummary>,
    slot_b: Option<SlotSummary>,
    streak: u16,
) -> SlotSelection {
    if let (Some(a), Some(b)) = (slot_a, slot_b) {
        if a.seq == b.seq {
            return SlotSelection {
                choice: ConfigLoadChoice::CompiledDefaults,
                failed_sectors: FailedSectors::BOTH,
            };
        }
    }
    if streak >= BOOT_LOOP_DEFAULTS_THRESHOLD {
        return SlotSelection {
            choice: ConfigLoadChoice::CompiledDefaults,
            failed_sectors: present_failed_sectors(slot_a, slot_b),
        };
    }
    if streak >= BOOT_LOOP_THRESHOLD {
        return select_rollback_slot(slot_a, slot_b);
    }
    SlotSelection {
        choice: select_primary_choice(slot_a, slot_b),
        failed_sectors: FailedSectors::NONE,
    }
}

pub const fn plan_slot_commit(
    slot_a: Option<SlotSummary>,
    slot_b: Option<SlotSummary>,
    boot_healthy: bool,
    committed_this_boot: bool,
    battery_safe: bool,
) -> Result<(usize, u32), StorageError> {
    if !boot_healthy {
        return Err(StorageError::UnconfirmedBoot);
    }
    if committed_this_boot {
        return Err(StorageError::AlreadyCommittedThisBoot);
    }
    if !battery_safe {
        return Err(StorageError::LowBattery);
    }
    let (target_sector, max_seq) = match (slot_a, slot_b) {
        (Some(a), Some(b)) => {
            if a.seq == b.seq {
                return Err(StorageError::InvalidHeader);
            } else if a.seq > b.seq {
                (PersistentConfigStore::SECTOR_B, a.seq)
            } else {
                (PersistentConfigStore::SECTOR_A, b.seq)
            }
        }
        (Some(a), None) => (PersistentConfigStore::SECTOR_B, a.seq),
        (None, Some(b)) => (PersistentConfigStore::SECTOR_A, b.seq),
        (None, None) => (PersistentConfigStore::SECTOR_A, 0),
    };
    match max_seq.checked_add(1) {
        Some(next_seq) => Ok((target_sector, next_seq)),
        None => Err(StorageError::SequenceExhausted),
    }
}

/// Move-only (`!Clone`, `!Copy`) linear two-phase `"MHCF"` flash-write transaction guard.
///
/// Minted by [`PersistentConfigStore::begin_commit`] after erasing the inactive target
/// sector. Exclusively borrows (`&'a mut`) both its originating [`PersistentConfigStore`]
/// and `flash` for the transaction's entire lifetime so concurrent transactions and
/// flash-substitution mistakes are rejected at compile time. Callers MUST explicitly
/// finalize via [`Self::commit_after_payload`] or [`Self::abort_and_quarantine`]. Dropping
/// mid-write trips a zero-release-cost drop-bomb in `test`, `debug_assertions`, and `kani`
/// builds.
///
/// ```compile_fail
/// use miser::battery::BatteryChemistry;
/// use miser::storage::{InMemoryNorFlash, PersistentConfigStore};
/// fn require_clone<T: Clone>(_: T) {}
/// let mut flash = InMemoryNorFlash::<3>::new();
/// let mut store = PersistentConfigStore::open(&mut flash).unwrap();
/// store.record_boot_start(&mut flash).unwrap();
/// store.mark_boot_healthy(&mut flash).unwrap();
/// let tx = store.begin_commit(&mut flash, BatteryChemistry::LiIon, 3900, b"abc").unwrap();
/// require_clone(tx);
/// ```
///
/// Concurrent transactions on the same store are rejected at compile time:
/// ```compile_fail
/// use miser::battery::BatteryChemistry;
/// use miser::storage::{InMemoryNorFlash, PersistentConfigStore};
/// let mut flash_a = InMemoryNorFlash::<3>::new();
/// let mut flash_b = InMemoryNorFlash::<3>::new();
/// let mut store = PersistentConfigStore::open(&mut flash_a).unwrap();
/// store.record_boot_start(&mut flash_a).unwrap();
/// store.mark_boot_healthy(&mut flash_a).unwrap();
/// let tx1 = store.begin_commit(&mut flash_a, BatteryChemistry::LiIon, 3900, b"abc").unwrap();
/// let tx2 = store.begin_commit(&mut flash_b, BatteryChemistry::LiIon, 3900, b"def").unwrap();
/// let _ = (tx1, tx2);
/// ```
///
/// Reusing the same flash in a second transaction (or substituting flash) is rejected at compile time:
/// ```compile_fail
/// use miser::battery::BatteryChemistry;
/// use miser::storage::{InMemoryNorFlash, PersistentConfigStore};
/// let mut flash = InMemoryNorFlash::<3>::new();
/// let mut store_a = PersistentConfigStore::open(&mut flash).unwrap();
/// let mut store_b = PersistentConfigStore::open(&mut flash).unwrap();
/// store_a.record_boot_start(&mut flash).unwrap();
/// store_a.mark_boot_healthy(&mut flash).unwrap();
/// let tx1 = store_a.begin_commit(&mut flash, BatteryChemistry::LiIon, 3900, b"abc").unwrap();
/// let tx2 = store_b.begin_commit(&mut flash, BatteryChemistry::LiIon, 3900, b"def").unwrap();
/// let _ = (tx1, tx2);
/// ```
///
/// Compiling twin:
/// ```
/// use miser::battery::BatteryChemistry;
/// use miser::storage::{InMemoryNorFlash, PersistentConfigStore, SectorIdx, SlotGeneration};
/// let mut flash = InMemoryNorFlash::<3>::new();
/// let mut store = PersistentConfigStore::open(&mut flash).unwrap();
/// store.record_boot_start(&mut flash).unwrap();
/// store.mark_boot_healthy(&mut flash).unwrap();
/// let payload = b"cfg-v1";
/// let mut verify = [0u8; 16];
/// let mut tx = store.begin_commit(&mut flash, BatteryChemistry::LiIon, 3900, payload).unwrap();
/// tx.write_payload(payload).unwrap();
/// let (sector, gen) = tx.commit_after_payload(payload, &mut verify).unwrap();
/// assert_eq!(sector, SectorIdx::SECTOR_A);
/// assert_eq!(gen, SlotGeneration::new(1).unwrap());
/// ```
#[must_use = "FlashWriteTx must be finalized via commit_after_payload() or abort_and_quarantine()"]
#[derive(Debug)]
pub struct FlashWriteTx<'a, F: NorFlashRegion> {
    store: &'a mut PersistentConfigStore,
    flash: &'a mut F,
    target_sector: SectorIdx,
    next_seq: SlotGeneration,
    payload_len: u16,
    crc16: u16,
    payload_written: bool,
    bomb: FlashWriteTxDropBomb,
}

#[derive(Debug)]
struct FlashWriteTxDropBomb;

#[cfg(any(test, debug_assertions, kani))]
impl Drop for FlashWriteTxDropBomb {
    fn drop(&mut self) {
        panic!(
            "FlashWriteTx dropped without explicit commit_after_payload() or abort_and_quarantine()!"
        );
    }
}

impl<'a, F: NorFlashRegion> FlashWriteTx<'a, F> {
    #[inline]
    pub const fn target_sector(&self) -> SectorIdx {
        self.target_sector
    }

    #[inline]
    pub const fn next_generation(&self) -> SlotGeneration {
        self.next_seq
    }

    #[inline]
    pub const fn is_payload_written(&self) -> bool {
        self.payload_written
    }

    /// Program the payload bytes into the erased target sector (before the `"MHCF"` header).
    pub fn write_payload(&mut self, payload: &[u8]) -> Result<(), StorageError> {
        if payload.len() != self.payload_len as usize {
            return Err(StorageError::PayloadTooLarge);
        }
        self.flash
            .program_bytes(self.target_sector.as_usize(), SLOT_HEADER_LEN, payload)?;
        self.crc16 = crc16_ccitt_false(payload);
        self.payload_written = true;
        Ok(())
    }

    /// Program the `"MHCF"` header after payload programming, verify readback, mark
    /// `committed_this_boot`, and disarm. On any failure, quarantines (erases) the target
    /// sector before returning the error.
    pub fn commit_after_payload(
        self,
        expected_payload: &[u8],
        verify_buf: &mut [u8],
    ) -> Result<(SectorIdx, SlotGeneration), StorageError> {
        let Self {
            store,
            flash,
            target_sector,
            next_seq,
            payload_len,
            crc16,
            payload_written,
            bomb,
        } = self;

        let sector = target_sector.as_usize();
        if !payload_written
            || expected_payload.len() != payload_len as usize
            || expected_payload.len() > verify_buf.len()
        {
            let _ = flash.erase_sector(sector);
            core::mem::forget(bomb);
            return Err(StorageError::VerifyFailed);
        }
        let hdr = SlotHeader {
            magic: CONFIG_SLOT_MAGIC,
            seq: next_seq.raw(),
            payload_len,
            flags: 0,
            crc16,
            reserved: 0,
        };
        if let Err(err) = flash.program_bytes(sector, 0, &hdr.encode()) {
            let _ = flash.erase_sector(sector);
            core::mem::forget(bomb);
            return Err(err);
        }
        if store.probe_slot(flash, sector)
            != Some(SlotSummary {
                seq: next_seq.raw(),
                len: expected_payload.len(),
            })
        {
            let _ = flash.erase_sector(sector);
            core::mem::forget(bomb);
            return Err(StorageError::VerifyFailed);
        }
        if flash
            .read(
                sector,
                SLOT_HEADER_LEN,
                &mut verify_buf[..expected_payload.len()],
            )
            .is_err()
            || &verify_buf[..expected_payload.len()] != expected_payload
        {
            let _ = flash.erase_sector(sector);
            core::mem::forget(bomb);
            return Err(StorageError::VerifyFailed);
        }
        store.committed_this_boot = true;
        core::mem::forget(bomb);
        Ok((target_sector, next_seq))
    }

    /// Explicitly abort the transaction, erase/quarantine the target sector, and disarm.
    pub fn abort_and_quarantine(self) -> Result<(), StorageError> {
        let Self {
            flash,
            target_sector,
            bomb,
            ..
        } = self;
        let res = flash.erase_sector(target_sector.as_usize());
        core::mem::forget(bomb);
        res
    }
}

#[derive(Debug)]
pub struct PersistentConfigStore {
    boot_log: BootLog,
    failed_sectors: FailedSectors,
    committed_this_boot: bool,
}

impl PersistentConfigStore {
    pub const SECTOR_A: usize = 0;
    pub const SECTOR_B: usize = 1;
    pub const SECTOR_BOOT_LOG: usize = 2;

    pub fn open<F: NorFlashRegion>(flash: &mut F) -> Result<Self, StorageError> {
        if flash.sector_count() < STORE_SECTORS {
            return Err(StorageError::OutOfBounds);
        }
        let boot_log = BootLog::open(flash, Self::SECTOR_BOOT_LOG)?;
        Ok(Self {
            boot_log,
            failed_sectors: FailedSectors::NONE,
            committed_this_boot: false,
        })
    }

    pub const fn boot_streak(&self) -> u16 {
        self.boot_log.unhealthy_streak()
    }

    pub const fn failed_sectors(&self) -> FailedSectors {
        self.failed_sectors
    }

    pub const fn is_boot_healthy(&self) -> bool {
        self.boot_log.is_boot_healthy() && self.failed_sectors.is_empty()
    }

    pub const fn committed_this_boot(&self) -> bool {
        self.committed_this_boot
    }

    pub fn record_boot_start<F: NorFlashRegion>(
        &mut self,
        flash: &mut F,
    ) -> Result<u16, StorageError> {
        self.boot_log.record_boot_start(flash)
    }

    pub fn mark_boot_healthy<F: NorFlashRegion>(
        &mut self,
        flash: &mut F,
    ) -> Result<(), StorageError> {
        for bad_sector in [Self::SECTOR_A, Self::SECTOR_B] {
            if self.failed_sectors.contains(bad_sector) {
                flash.erase_sector(bad_sector)?;
                self.failed_sectors.clear(bad_sector);
            }
        }
        self.boot_log.mark_boot_healthy(flash)
    }

    fn probe_slot<F: NorFlashRegion>(&self, flash: &F, sector: usize) -> Option<SlotSummary> {
        let mut hdr_raw = [0u8; SLOT_HEADER_LEN];
        if flash.read(sector, 0, &mut hdr_raw).is_err() {
            return None;
        }
        let hdr = SlotHeader::decode(&hdr_raw).ok()?;
        let len = hdr.payload_len as usize;
        if len > SECTOR_SIZE - SLOT_HEADER_LEN {
            return None;
        }
        let mut crc: u16 = 0xFFFF;
        let mut offset = 0usize;
        let mut chunk = [0u8; 64];
        while offset < len {
            let take = (len - offset).min(chunk.len());
            if flash
                .read(sector, SLOT_HEADER_LEN + offset, &mut chunk[..take])
                .is_err()
            {
                return None;
            }
            crc = crc16_ccitt_false_update(crc, &chunk[..take]);
            offset += take;
        }
        if crc != hdr.crc16 {
            return None;
        }
        Some(SlotSummary { seq: hdr.seq, len })
    }

    pub fn load_active<F: NorFlashRegion>(
        &mut self,
        flash: &F,
        out: &mut [u8],
    ) -> ConfigLoadChoice {
        let a = self.probe_slot(flash, Self::SECTOR_A);
        let b = self.probe_slot(flash, Self::SECTOR_B);
        let selection = select_active_slot(a, b, self.boot_log.unhealthy_streak());
        self.failed_sectors = selection.failed_sectors;

        match selection.choice {
            ConfigLoadChoice::Primary { sector, len, .. }
            | ConfigLoadChoice::Rollback { sector, len, .. } => {
                if len <= out.len() && flash.read(sector, SLOT_HEADER_LEN, &mut out[..len]).is_ok()
                {
                    selection.choice
                } else {
                    out.fill(0);
                    ConfigLoadChoice::CompiledDefaults
                }
            }
            ConfigLoadChoice::CompiledDefaults => {
                out.fill(0);
                ConfigLoadChoice::CompiledDefaults
            }
        }
    }

    /// Begin a linear two-phase `"MHCF"` commit transaction on the inactive sector.
    ///
    /// Erases the target sector and returns a [`FlashWriteTx`] exclusively bound to `self`
    /// and `flash` that MUST be finalized via [`FlashWriteTx::commit_after_payload`] or
    /// [`FlashWriteTx::abort_and_quarantine`].
    pub fn begin_commit<'a, F: NorFlashRegion>(
        &'a mut self,
        flash: &'a mut F,
        chemistry: BatteryChemistry,
        battery_mv: u16,
        payload: &[u8],
    ) -> Result<FlashWriteTx<'a, F>, StorageError> {
        let a = self.probe_slot(flash, Self::SECTOR_A);
        let b = self.probe_slot(flash, Self::SECTOR_B);
        let (target_raw, next_seq_raw) = plan_slot_commit(
            a,
            b,
            self.is_boot_healthy(),
            self.committed_this_boot,
            is_battery_safe_for_flash_write(chemistry, battery_mv),
        )?;
        if payload.len() > SECTOR_SIZE - SLOT_HEADER_LEN {
            return Err(StorageError::PayloadTooLarge);
        }
        let Some(target_sector) = SectorIdx::new(target_raw as u8) else {
            return Err(StorageError::OutOfBounds);
        };
        let Some(next_seq) = SlotGeneration::new(next_seq_raw) else {
            return Err(StorageError::SequenceExhausted);
        };
        flash.erase_sector(target_sector.as_usize())?;
        Ok(FlashWriteTx {
            store: self,
            flash,
            target_sector,
            next_seq,
            payload_len: payload.len() as u16,
            crc16: 0,
            payload_written: false,
            bomb: FlashWriteTxDropBomb,
        })
    }

    pub fn commit_config<F: NorFlashRegion>(
        &mut self,
        flash: &mut F,
        chemistry: BatteryChemistry,
        battery_mv: u16,
        payload: &[u8],
        verify_buf: &mut [u8],
    ) -> Result<(usize, u32), StorageError> {
        let a = self.probe_slot(flash, Self::SECTOR_A);
        let b = self.probe_slot(flash, Self::SECTOR_B);
        let (target_sector, next_seq) = plan_slot_commit(
            a,
            b,
            self.is_boot_healthy(),
            self.committed_this_boot,
            is_battery_safe_for_flash_write(chemistry, battery_mv),
        )?;
        if payload.len() > SECTOR_SIZE - SLOT_HEADER_LEN || payload.len() > verify_buf.len() {
            return Err(StorageError::PayloadTooLarge);
        }
        let hdr = SlotHeader {
            magic: CONFIG_SLOT_MAGIC,
            seq: next_seq,
            payload_len: payload.len() as u16,
            flags: 0,
            crc16: crc16_ccitt_false(payload),
            reserved: 0,
        };
        flash.erase_sector(target_sector)?;
        flash.program_bytes(target_sector, SLOT_HEADER_LEN, payload)?;
        flash.program_bytes(target_sector, 0, &hdr.encode())?;
        if self.probe_slot(flash, target_sector)
            != Some(SlotSummary {
                seq: next_seq,
                len: payload.len(),
            })
        {
            return Err(StorageError::VerifyFailed);
        }
        if flash
            .read(
                target_sector,
                SLOT_HEADER_LEN,
                &mut verify_buf[..payload.len()],
            )
            .is_err()
            || &verify_buf[..payload.len()] != payload
        {
            return Err(StorageError::VerifyFailed);
        }
        self.committed_this_boot = true;
        Ok((target_sector, next_seq))
    }
}
