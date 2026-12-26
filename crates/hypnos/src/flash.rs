//! `embedded-storage` and `embedded-storage-async` NOR flash adapters and async
//! 3-sector `"MHCF"` / `"MHB1"` config persistence reusing [`miser::storage`] policy.

use core::cell::RefCell;

use embedded_storage::nor_flash::{
    NorFlash as SyncNorFlash, NorFlashError, NorFlashErrorKind, ReadNorFlash as SyncReadNorFlash,
};
use embedded_storage_async::nor_flash::{
    NorFlash as AsyncNorFlash, ReadNorFlash as AsyncReadNorFlash,
};
use miser::battery::{is_battery_safe_for_flash_write, BatteryChemistry};
use miser::storage::{
    plan_slot_commit, select_active_slot, step_boot_streak, ConfigLoadChoice, FailedSectors,
    NorFlashRegion, SectorIdx, SlotGeneration, SlotHeader, SlotSummary, StorageError,
    BOOT_ENTRY_HEALTHY, BOOT_ENTRY_STARTED, BOOT_LOG_ENTRIES, BOOT_LOG_MAGIC, CONFIG_SLOT_MAGIC,
    SECTOR_SIZE, SLOT_HEADER_LEN, STORE_SECTORS,
};
use miser::tlv::{crc16_ccitt_false, crc16_ccitt_false_update};

const REGION_BYTES: u32 = (STORE_SECTORS * SECTOR_SIZE) as u32;
const WORD_ALIGN: usize = 4;

fn map_nor_err<E: NorFlashError>(err: E) -> StorageError {
    match err.kind() {
        NorFlashErrorKind::OutOfBounds => StorageError::OutOfBounds,
        NorFlashErrorKind::NotAligned => StorageError::Unaligned,
        _ => StorageError::VerifyFailed,
    }
}

pub(crate) const fn valid_geometry(erase_size: usize, write_size: usize) -> bool {
    erase_size == SECTOR_SIZE
        && write_size > 0
        && write_size <= WORD_ALIGN
        && WORD_ALIGN.is_multiple_of(write_size)
}

pub(crate) const fn checked_offset_addr(
    base_offset: u32,
    sector: usize,
    offset: usize,
    len: usize,
) -> Result<u32, StorageError> {
    if sector >= STORE_SECTORS {
        return Err(StorageError::OutOfBounds);
    }
    let Some(end) = offset.checked_add(len) else {
        return Err(StorageError::OutOfBounds);
    };
    if end > SECTOR_SIZE {
        return Err(StorageError::OutOfBounds);
    }
    let rel = (sector * SECTOR_SIZE + offset) as u32;
    match base_offset.checked_add(rel) {
        Some(addr) => Ok(addr),
        None => Err(StorageError::OutOfBounds),
    }
}

/// Next 4-byte-aligned write chunk (either a `0xFF`-padded partial boundary word in `scratch`,
/// or the full contiguous 4-byte-aligned middle slice in `data`).
pub(crate) struct AlignedChunk<'a> {
    pub(crate) address: u32,
    pub(crate) bytes: &'a [u8],
    pub(crate) consumed: usize,
}

impl<'a> AlignedChunk<'a> {
    pub(crate) fn next(
        address: u32,
        data: &'a [u8],
        scratch: &'a mut [u8; WORD_ALIGN],
    ) -> Option<Self> {
        if data.is_empty() {
            return None;
        }
        let skip = (address as usize) % WORD_ALIGN;
        if skip == 0 && data.len() >= WORD_ALIGN {
            let consumed = data.len() - (data.len() % WORD_ALIGN);
            return Some(Self {
                address,
                bytes: &data[..consumed],
                consumed,
            });
        }
        let consumed = data.len().min(WORD_ALIGN - skip);
        scratch.fill(0xFF);
        scratch[skip..skip + consumed].copy_from_slice(&data[..consumed]);
        Some(Self {
            address: address - skip as u32,
            bytes: scratch,
            consumed,
        })
    }
}

/// Checked 3-sector adapter bridging `embedded_storage::nor_flash::NorFlash` to
/// [`miser::storage::NorFlashRegion`].
///
/// Wraps `F` in [`RefCell`] so [`NorFlashRegion::read`] (`&self`) can invoke
/// `embedded_storage::nor_flash::ReadNorFlash::read` (`&mut self`) directly, making
/// [`miser::storage::PersistentConfigStore`] usable end-to-end without `unsafe`.
pub struct SyncNorFlashAdapter<F> {
    flash: RefCell<F>,
    base_offset: u32,
}

impl<F: SyncReadNorFlash + SyncNorFlash> SyncNorFlashAdapter<F> {
    pub fn new(flash: F, base_offset: u32) -> Result<Self, StorageError> {
        if !valid_geometry(F::ERASE_SIZE, F::WRITE_SIZE)
            || !base_offset.is_multiple_of(SECTOR_SIZE as u32)
        {
            return Err(StorageError::Unaligned);
        }
        let end = base_offset
            .checked_add(REGION_BYTES)
            .ok_or(StorageError::OutOfBounds)?;
        if end as usize > flash.capacity() {
            return Err(StorageError::OutOfBounds);
        }
        Ok(Self {
            flash: RefCell::new(flash),
            base_offset,
        })
    }

    pub fn into_inner(self) -> F {
        self.flash.into_inner()
    }

    fn checked_addr(&self, sector: usize, offset: usize, len: usize) -> Result<u32, StorageError> {
        checked_offset_addr(self.base_offset, sector, offset, len)
    }

    /// Mutable read convenience method (zero `RefCell` borrow check).
    pub fn read_mut(
        &mut self,
        sector: usize,
        offset: usize,
        out: &mut [u8],
    ) -> Result<(), StorageError> {
        let addr = self.checked_addr(sector, offset, out.len())?;
        self.flash.get_mut().read(addr, out).map_err(map_nor_err)
    }
}

impl<F: SyncReadNorFlash + SyncNorFlash> NorFlashRegion for SyncNorFlashAdapter<F> {
    fn sector_count(&self) -> usize {
        STORE_SECTORS
    }

    fn read(&self, sector: usize, offset: usize, out: &mut [u8]) -> Result<(), StorageError> {
        let addr = self.checked_addr(sector, offset, out.len())?;
        let mut flash = self
            .flash
            .try_borrow_mut()
            .map_err(|_| StorageError::VerifyFailed)?;
        flash.read(addr, out).map_err(map_nor_err)
    }

    fn erase_sector(&mut self, sector: usize) -> Result<(), StorageError> {
        let start = self.checked_addr(sector, 0, SECTOR_SIZE)?;
        self.flash
            .get_mut()
            .erase(start, start + SECTOR_SIZE as u32)
            .map_err(map_nor_err)
    }

    fn program_word(
        &mut self,
        sector: usize,
        offset: usize,
        word: u32,
    ) -> Result<(), StorageError> {
        if !offset.is_multiple_of(WORD_ALIGN) {
            return Err(StorageError::Unaligned);
        }
        let addr = self.checked_addr(sector, offset, WORD_ALIGN)?;
        self.flash
            .get_mut()
            .write(addr, &word.to_le_bytes())
            .map_err(map_nor_err)
    }

    fn program_bytes(
        &mut self,
        sector: usize,
        offset: usize,
        data: &[u8],
    ) -> Result<(), StorageError> {
        let mut addr = self.checked_addr(sector, offset, data.len())?;
        let mut remaining = data;
        let mut scratch = [0xFFu8; WORD_ALIGN];
        let flash = self.flash.get_mut();
        while let Some(chunk) = AlignedChunk::next(addr, remaining, &mut scratch) {
            flash
                .write(chunk.address, chunk.bytes)
                .map_err(map_nor_err)?;
            addr += chunk.consumed as u32;
            remaining = &remaining[chunk.consumed..];
        }
        Ok(())
    }
}

/// Async 3-sector NOR flash region mirroring [`miser::storage::NorFlashRegion`].
#[allow(async_fn_in_trait)]
pub trait AsyncNorFlashRegion {
    fn sector_count(&self) -> usize;
    fn read(&mut self, sector: usize, offset: usize, out: &mut [u8]) -> Result<(), StorageError>;
    async fn erase_sector(&mut self, sector: usize) -> Result<(), StorageError>;
    async fn program_word(
        &mut self,
        sector: usize,
        offset: usize,
        word: u32,
    ) -> Result<(), StorageError>;
    async fn program_bytes(
        &mut self,
        sector: usize,
        offset: usize,
        data: &[u8],
    ) -> Result<(), StorageError>;
}

/// Checked 3-sector adapter bridging `embedded_storage_async::nor_flash::NorFlash`
/// and synchronous `embedded_storage::nor_flash::ReadNorFlash` to [`AsyncNorFlashRegion`].
pub struct AsyncNorFlashAdapter<F> {
    flash: F,
    base_offset: u32,
}

impl<F: SyncReadNorFlash + AsyncNorFlash> AsyncNorFlashAdapter<F> {
    pub fn new(flash: F, base_offset: u32) -> Result<Self, StorageError> {
        if !valid_geometry(F::ERASE_SIZE, F::WRITE_SIZE)
            || !base_offset.is_multiple_of(SECTOR_SIZE as u32)
        {
            return Err(StorageError::Unaligned);
        }
        let end = base_offset
            .checked_add(REGION_BYTES)
            .ok_or(StorageError::OutOfBounds)?;
        if end as usize > AsyncReadNorFlash::capacity(&flash) {
            return Err(StorageError::OutOfBounds);
        }
        Ok(Self { flash, base_offset })
    }

    pub fn into_inner(self) -> F {
        self.flash
    }

    fn checked_addr(&self, sector: usize, offset: usize, len: usize) -> Result<u32, StorageError> {
        checked_offset_addr(self.base_offset, sector, offset, len)
    }
}

impl<F: SyncReadNorFlash + AsyncNorFlash> AsyncNorFlashRegion for AsyncNorFlashAdapter<F> {
    fn sector_count(&self) -> usize {
        STORE_SECTORS
    }

    fn read(&mut self, sector: usize, offset: usize, out: &mut [u8]) -> Result<(), StorageError> {
        let addr = self.checked_addr(sector, offset, out.len())?;
        SyncReadNorFlash::read(&mut self.flash, addr, out).map_err(map_nor_err)
    }

    async fn erase_sector(&mut self, sector: usize) -> Result<(), StorageError> {
        let start = self.checked_addr(sector, 0, SECTOR_SIZE)?;
        AsyncNorFlash::erase(&mut self.flash, start, start + SECTOR_SIZE as u32)
            .await
            .map_err(map_nor_err)
    }

    async fn program_word(
        &mut self,
        sector: usize,
        offset: usize,
        word: u32,
    ) -> Result<(), StorageError> {
        if !offset.is_multiple_of(WORD_ALIGN) {
            return Err(StorageError::Unaligned);
        }
        let addr = self.checked_addr(sector, offset, WORD_ALIGN)?;
        AsyncNorFlash::write(&mut self.flash, addr, &word.to_le_bytes())
            .await
            .map_err(map_nor_err)
    }

    async fn program_bytes(
        &mut self,
        sector: usize,
        offset: usize,
        data: &[u8],
    ) -> Result<(), StorageError> {
        let mut addr = self.checked_addr(sector, offset, data.len())?;
        let mut remaining = data;
        let mut scratch = [0xFFu8; WORD_ALIGN];
        while let Some(chunk) = AlignedChunk::next(addr, remaining, &mut scratch) {
            AsyncNorFlash::write(&mut self.flash, chunk.address, chunk.bytes)
                .await
                .map_err(map_nor_err)?;
            addr += chunk.consumed as u32;
            remaining = &remaining[chunk.consumed..];
        }
        Ok(())
    }
}

/// Async 3-sector `"MHCF"` A/B configuration store reusing [`miser::storage`]
/// slot selection, boot-streak rollback, and payload-before-header commit rules.
#[derive(Debug)]
pub struct AsyncPersistentConfigStore {
    slot_a: usize,
    slot_b: usize,
    boot_sector: usize,
    next_slot: usize,
    streak: u16,
    failed_sectors: FailedSectors,
    committed_this_boot: bool,
}

impl AsyncPersistentConfigStore {
    pub const SECTOR_A: usize = 0;
    pub const SECTOR_B: usize = 1;
    pub const SECTOR_BOOT_LOG: usize = 2;

    pub async fn open<F: AsyncNorFlashRegion>(flash: &mut F) -> Result<Self, StorageError> {
        if flash.sector_count() < STORE_SECTORS {
            return Err(StorageError::OutOfBounds);
        }
        let mut hdr = [0u8; 4];
        flash.read(Self::SECTOR_BOOT_LOG, 0, &mut hdr)?;
        let (next_slot, streak) = if hdr != BOOT_LOG_MAGIC {
            flash.erase_sector(Self::SECTOR_BOOT_LOG).await?;
            flash
                .program_word(Self::SECTOR_BOOT_LOG, 0, u32::from_le_bytes(BOOT_LOG_MAGIC))
                .await?;
            (0usize, 0u16)
        } else {
            let mut used = 0usize;
            let mut cur_streak = 0u16;
            let mut buf = [0u8; 4];
            let mut i = 0usize;
            while i < BOOT_LOG_ENTRIES {
                flash.read(Self::SECTOR_BOOT_LOG, 4 + i * 4, &mut buf)?;
                let w = u32::from_le_bytes(buf);
                match step_boot_streak(cur_streak, w) {
                    None => break,
                    Some(next) => {
                        cur_streak = next;
                        used = i + 1;
                    }
                }
                i += 1;
            }
            (used, cur_streak)
        };
        Ok(Self {
            slot_a: Self::SECTOR_A,
            slot_b: Self::SECTOR_B,
            boot_sector: Self::SECTOR_BOOT_LOG,
            next_slot,
            streak,
            failed_sectors: FailedSectors::NONE,
            committed_this_boot: false,
        })
    }

    pub const fn boot_streak(&self) -> u16 {
        self.streak
    }

    pub const fn failed_sectors(&self) -> FailedSectors {
        self.failed_sectors
    }

    pub const fn is_boot_healthy(&self) -> bool {
        self.streak == 0 && self.failed_sectors.is_empty()
    }

    pub const fn committed_this_boot(&self) -> bool {
        self.committed_this_boot
    }

    pub async fn record_boot_start<F: AsyncNorFlashRegion>(
        &mut self,
        flash: &mut F,
    ) -> Result<u16, StorageError> {
        if self.next_slot >= BOOT_LOG_ENTRIES {
            let carry = self
                .streak
                .min(miser::storage::BOOT_LOOP_DEFAULTS_THRESHOLD);
            flash.erase_sector(self.boot_sector).await?;
            flash
                .program_word(self.boot_sector, 0, u32::from_le_bytes(BOOT_LOG_MAGIC))
                .await?;
            let mut k = 0usize;
            while k < carry as usize {
                flash
                    .program_word(self.boot_sector, 4 + k * 4, BOOT_ENTRY_STARTED)
                    .await?;
                k += 1;
            }
            self.next_slot = carry as usize;
            self.streak = carry;
        }
        flash
            .program_word(self.boot_sector, 4 + self.next_slot * 4, BOOT_ENTRY_STARTED)
            .await?;
        self.next_slot += 1;
        self.streak = self.streak.saturating_add(1);
        Ok(self.streak)
    }

    pub async fn mark_boot_healthy<F: AsyncNorFlashRegion>(
        &mut self,
        flash: &mut F,
    ) -> Result<(), StorageError> {
        for bad_sector in [self.slot_a, self.slot_b] {
            if self.failed_sectors.contains(bad_sector) {
                flash.erase_sector(bad_sector).await?;
                self.failed_sectors.clear(bad_sector);
            }
        }
        if self.next_slot == 0 {
            return Ok(());
        }
        let idx = self.next_slot - 1;
        flash
            .program_word(self.boot_sector, 4 + idx * 4, BOOT_ENTRY_HEALTHY)
            .await?;
        self.streak = 0;
        Ok(())
    }

    fn probe_slot<F: AsyncNorFlashRegion>(
        &self,
        flash: &mut F,
        sector: usize,
    ) -> Option<SlotSummary> {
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

    pub async fn load_active<F: AsyncNorFlashRegion>(
        &mut self,
        flash: &mut F,
        out: &mut [u8],
    ) -> ConfigLoadChoice {
        let a = self.probe_slot(flash, self.slot_a);
        let b = self.probe_slot(flash, self.slot_b);
        let selection = select_active_slot(a, b, self.streak);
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

    pub async fn commit_config<F: AsyncNorFlashRegion>(
        &mut self,
        flash: &mut F,
        chemistry: BatteryChemistry,
        battery_mv: u16,
        payload: &[u8],
        verify_buf: &mut [u8],
    ) -> Result<(usize, u32), StorageError> {
        let a = self.probe_slot(flash, self.slot_a);
        let b = self.probe_slot(flash, self.slot_b);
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

        flash.erase_sector(target_sector).await?;
        flash
            .program_bytes(target_sector, SLOT_HEADER_LEN, payload)
            .await?;
        flash.program_bytes(target_sector, 0, &hdr.encode()).await?;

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

    /// Typed wrapper over [`Self::commit_config`] returning `(SectorIdx, SlotGeneration)`.
    pub async fn commit_config_typed<F: AsyncNorFlashRegion>(
        &mut self,
        flash: &mut F,
        chemistry: BatteryChemistry,
        battery_mv: u16,
        payload: &[u8],
        verify_buf: &mut [u8],
    ) -> Result<(SectorIdx, SlotGeneration), StorageError> {
        let (sec, seq) = self
            .commit_config(flash, chemistry, battery_mv, payload, verify_buf)
            .await?;
        let Some(sector) = SectorIdx::new(sec as u8) else {
            return Err(StorageError::OutOfBounds);
        };
        let Some(gen) = SlotGeneration::new(seq) else {
            return Err(StorageError::SequenceExhausted);
        };
        Ok((sector, gen))
    }

    /// Begin a linear two-phase async `"MHCF"` commit transaction on the inactive sector.
    ///
    /// Erases the target sector and returns an [`AsyncFlashWriteTx`] exclusively bound to
    /// `self` and `flash` that MUST be finalized via [`AsyncFlashWriteTx::commit_after_payload`]
    /// or [`AsyncFlashWriteTx::abort_and_quarantine`].
    pub async fn begin_commit<'a, F: AsyncNorFlashRegion>(
        &'a mut self,
        flash: &'a mut F,
        chemistry: BatteryChemistry,
        battery_mv: u16,
        payload: &[u8],
    ) -> Result<AsyncFlashWriteTx<'a, F>, StorageError> {
        let a = self.probe_slot(flash, self.slot_a);
        let b = self.probe_slot(flash, self.slot_b);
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
        flash.erase_sector(target_sector.as_usize()).await?;
        Ok(AsyncFlashWriteTx {
            store: self,
            flash,
            target_sector,
            next_seq,
            payload_len: payload.len() as u16,
            crc16: 0,
            payload_written: false,
            bomb: AsyncFlashWriteTxDropBomb,
        })
    }
}

/// Move-only (`!Clone`, `!Copy`) linear two-phase async `"MHCF"` flash-write transaction guard.
///
/// Minted by [`AsyncPersistentConfigStore::begin_commit`]. Exclusively borrows (`&'a mut`)
/// both its originating [`AsyncPersistentConfigStore`] and `flash` for the transaction's
/// entire lifetime, and keeps its linear drop-bomb armed across every `.await` suspension
/// point until commit or quarantine finishes.
///
/// ```compile_fail
/// use hypnos::flash::{AsyncFlashWriteTx, AsyncNorFlashRegion};
/// fn require_clone<T: Clone>(_: T) {}
/// fn check<F: AsyncNorFlashRegion>(tx: AsyncFlashWriteTx<'_, F>) {
///     require_clone(tx);
/// }
/// ```
///
/// Concurrent transactions on the same store are rejected at compile time:
/// ```compile_fail
/// use hypnos::flash::{AsyncNorFlashRegion, AsyncPersistentConfigStore};
/// use miser::battery::BatteryChemistry;
/// async fn check<F: AsyncNorFlashRegion>(
///     store: &mut AsyncPersistentConfigStore,
///     flash_a: &mut F,
///     flash_b: &mut F,
/// ) {
///     let tx1 = store.begin_commit(flash_a, BatteryChemistry::LiIon, 3900, b"abc").await.unwrap();
///     let tx2 = store.begin_commit(flash_b, BatteryChemistry::LiIon, 3900, b"def").await.unwrap();
///     let _ = (tx1, tx2);
/// }
/// ```
///
/// Reusing the same flash in a second transaction is rejected at compile time:
/// ```compile_fail
/// use hypnos::flash::{AsyncNorFlashRegion, AsyncPersistentConfigStore};
/// use miser::battery::BatteryChemistry;
/// async fn check<F: AsyncNorFlashRegion>(
///     store_a: &mut AsyncPersistentConfigStore,
///     store_b: &mut AsyncPersistentConfigStore,
///     flash: &mut F,
/// ) {
///     let tx1 = store_a.begin_commit(flash, BatteryChemistry::LiIon, 3900, b"abc").await.unwrap();
///     let tx2 = store_b.begin_commit(flash, BatteryChemistry::LiIon, 3900, b"def").await.unwrap();
///     let _ = (tx1, tx2);
/// }
/// ```
///
/// Compiling twin:
/// ```
/// use hypnos::flash::{AsyncFlashWriteTx, AsyncNorFlashRegion};
/// fn accept_linear<F: AsyncNorFlashRegion>(tx: AsyncFlashWriteTx<'_, F>) {
///     let _sector = tx.target_sector();
///     let _gen = tx.next_generation();
///     core::mem::forget(tx);
/// }
/// fn check<F: AsyncNorFlashRegion>() {
///     let _ = accept_linear::<F> as fn(AsyncFlashWriteTx<'_, F>);
/// }
/// ```
#[must_use = "AsyncFlashWriteTx must be finalized via commit_after_payload() or abort_and_quarantine()"]
#[derive(Debug)]
pub struct AsyncFlashWriteTx<'a, F: AsyncNorFlashRegion> {
    store: &'a mut AsyncPersistentConfigStore,
    flash: &'a mut F,
    target_sector: SectorIdx,
    next_seq: SlotGeneration,
    payload_len: u16,
    crc16: u16,
    payload_written: bool,
    bomb: AsyncFlashWriteTxDropBomb,
}

#[derive(Debug)]
struct AsyncFlashWriteTxDropBomb;

#[cfg(any(test, debug_assertions, kani))]
impl Drop for AsyncFlashWriteTxDropBomb {
    fn drop(&mut self) {
        panic!(
            "AsyncFlashWriteTx dropped without explicit commit_after_payload() or abort_and_quarantine()!"
        );
    }
}

impl<'a, F: AsyncNorFlashRegion> AsyncFlashWriteTx<'a, F> {
    #[inline]
    pub const fn target_sector(&self) -> SectorIdx {
        self.target_sector
    }

    #[inline]
    pub const fn next_generation(&self) -> SlotGeneration {
        self.next_seq
    }

    pub async fn write_payload(&mut self, payload: &[u8]) -> Result<(), StorageError> {
        if payload.len() != self.payload_len as usize {
            return Err(StorageError::PayloadTooLarge);
        }
        self.flash
            .program_bytes(self.target_sector.as_usize(), SLOT_HEADER_LEN, payload)
            .await?;
        self.crc16 = crc16_ccitt_false(payload);
        self.payload_written = true;
        Ok(())
    }

    pub async fn commit_after_payload(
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
            let _ = flash.erase_sector(sector).await;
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
        if let Err(err) = flash.program_bytes(sector, 0, &hdr.encode()).await {
            let _ = flash.erase_sector(sector).await;
            core::mem::forget(bomb);
            return Err(err);
        }
        if store.probe_slot(flash, sector)
            != Some(SlotSummary {
                seq: next_seq.raw(),
                len: expected_payload.len(),
            })
        {
            let _ = flash.erase_sector(sector).await;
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
            let _ = flash.erase_sector(sector).await;
            core::mem::forget(bomb);
            return Err(StorageError::VerifyFailed);
        }
        store.committed_this_boot = true;
        core::mem::forget(bomb);
        Ok((target_sector, next_seq))
    }

    pub async fn abort_and_quarantine(self) -> Result<(), StorageError> {
        let Self {
            flash,
            target_sector,
            bomb,
            ..
        } = self;
        let res = flash.erase_sector(target_sector.as_usize()).await;
        core::mem::forget(bomb);
        res
    }
}
