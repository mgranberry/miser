use crate::battery::{is_battery_safe_for_flash_write, BatteryChemistry, BatterySamplerPolicy};
use crate::storage::{
    plan_slot_commit, select_active_slot, step_boot_streak, BootLog, ConfigLoadChoice,
    FailedSectors, NorFlashRegion, PersistentConfigStore, SlotHeader, SlotSummary, StorageError,
    WordProgram, BOOT_ENTRY_ERASED, BOOT_ENTRY_HEALTHY, BOOT_LOG_ENTRIES,
    BOOT_LOOP_DEFAULTS_THRESHOLD, BOOT_LOOP_THRESHOLD, SECTOR_SIZE, SLOT_HEADER_LEN, STORE_SECTORS,
};
use crate::tlv::{TlvError, TlvReader, TlvWriter};

fn check_tlv_preflight<const LEN: usize, const CAP: usize>() {
    let tag: u8 = kani::any();
    let val: [u8; LEN] = kani::any();
    let init_byte: u8 = kani::any();
    let mut out = [init_byte; CAP];
    let wr = {
        let mut writer = TlvWriter::new(&mut out);
        let res = writer.write_tlv(tag, &val);
        if 2 + LEN <= CAP {
            assert!(res.is_ok() && writer.len() == 2 + LEN);
        } else {
            assert!(res == Err(TlvError::BufferTooSmall) && writer.len() == 0);
        }
        res
    };
    if wr.is_ok() {
        let mut reader = TlvReader::new(&out[..2 + LEN]);
        match reader.next_tlv() {
            Ok(Some((rt, rv))) => assert!(rt == tag && rv == val),
            _ => panic!("written TLV must decode"),
        }
    } else if CAP > 0 {
        // Failed preflight must leave destination buffer untouched!
        let w: usize = kani::any();
        kani::assume(w < CAP);
        assert!(out[w] == init_byte);
    }
}

struct TornNorMock<const CAP: usize> {
    slots: [[u8; CAP]; 2],
    boot_magic: u32,
    boot_tail_start: usize,
    boot_words: [u32; 8],
    tear_countdown: Option<usize>,
}

impl<const CAP: usize> TornNorMock<CAP> {
    const fn new() -> Self {
        Self {
            slots: [[0xFFu8; CAP]; 2],
            boot_magic: BOOT_ENTRY_ERASED,
            boot_tail_start: 0,
            boot_words: [BOOT_ENTRY_ERASED; 8],
            tear_countdown: None,
        }
    }

    fn consume_step(&mut self) -> bool {
        match self.tear_countdown {
            None => true,
            Some(0) => false,
            Some(n) => {
                self.tear_countdown = Some(n - 1);
                true
            }
        }
    }
}

impl<const CAP: usize> NorFlashRegion for TornNorMock<CAP> {
    fn sector_count(&self) -> usize {
        STORE_SECTORS
    }

    fn read(&self, sector: usize, offset: usize, out: &mut [u8]) -> Result<(), StorageError> {
        if sector >= STORE_SECTORS || offset.saturating_add(out.len()) > SECTOR_SIZE {
            return Err(StorageError::OutOfBounds);
        }
        if sector < 2 {
            let mut i = 0usize;
            while i < out.len() {
                let pos = offset + i;
                out[i] = if pos < CAP {
                    self.slots[sector][pos]
                } else {
                    0xFF
                };
                i += 1;
            }
            return Ok(());
        }
        if offset == 0 && out.len() == 4 {
            out.copy_from_slice(&self.boot_magic.to_le_bytes());
            return Ok(());
        }
        if offset >= 4 && out.len() == 4 && (offset - 4).is_multiple_of(4) {
            let idx = (offset - 4) / 4;
            let w = if idx < self.boot_tail_start {
                BOOT_ENTRY_HEALTHY
            } else if idx - self.boot_tail_start < self.boot_words.len() {
                self.boot_words[idx - self.boot_tail_start]
            } else {
                BOOT_ENTRY_ERASED
            };
            out.copy_from_slice(&w.to_le_bytes());
            return Ok(());
        }
        Err(StorageError::Unaligned)
    }

    fn erase_sector(&mut self, sector: usize) -> Result<(), StorageError> {
        if sector >= STORE_SECTORS {
            return Err(StorageError::OutOfBounds);
        }
        if !self.consume_step() {
            return Err(StorageError::VerifyFailed);
        }
        if sector < 2 {
            self.slots[sector] = [0xFFu8; CAP];
        } else {
            self.boot_magic = BOOT_ENTRY_ERASED;
            self.boot_tail_start = 0;
            self.boot_words = [BOOT_ENTRY_ERASED; 8];
        }
        Ok(())
    }

    fn program_word(
        &mut self,
        sector: usize,
        offset: usize,
        word: u32,
    ) -> Result<(), StorageError> {
        if sector != 2 || !offset.is_multiple_of(4) || offset.saturating_add(4) > SECTOR_SIZE {
            return Err(StorageError::Unaligned);
        }
        if !self.consume_step() {
            return Err(StorageError::VerifyFailed);
        }
        if offset == 0 {
            self.boot_magic = WordProgram::apply(self.boot_magic, word)?;
            return Ok(());
        }
        let idx = (offset - 4) / 4;
        if idx >= self.boot_tail_start && idx - self.boot_tail_start < self.boot_words.len() {
            let rel = idx - self.boot_tail_start;
            self.boot_words[rel] = WordProgram::apply(self.boot_words[rel], word)?;
            return Ok(());
        }
        Err(StorageError::OutOfBounds)
    }

    fn program_bytes(
        &mut self,
        sector: usize,
        offset: usize,
        data: &[u8],
    ) -> Result<(), StorageError> {
        if sector >= 2 || offset.saturating_add(data.len()) > CAP {
            return Err(StorageError::OutOfBounds);
        }
        let mut i = 0usize;
        while i < data.len() {
            if !self.consume_step() {
                return Err(StorageError::VerifyFailed);
            }
            if (data[i] & !self.slots[sector][offset + i]) != 0 {
                return Err(StorageError::IllegalBitRise);
            }
            self.slots[sector][offset + i] &= data[i];
            i += 1;
        }
        Ok(())
    }
}

/// Proof #3: `BatterySamplerPolicy` active-load + post-TX holdoff across `u16::MAX -> 0`
/// wraparound, 4-sample ring rotation (killing frozen-index bugs!), and EMA bounds.
#[kani::proof]
fn proof_battery_sampler_rotation_holdoff_and_ema_bounds() {
    let holdoff: u32 = kani::any();
    let interval: u32 = kani::any();
    let shift: u8 = kani::any();
    let seq0: u16 = kani::any();
    kani::assume(holdoff > 0 && holdoff <= 5_000 && interval > 0 && interval <= 5_000);

    let mut pol = BatterySamplerPolicy::new(holdoff, interval, shift);
    assert!(pol.ema_alpha_shift() >= 1 && pol.ema_alpha_shift() <= 4);

    // Active load blocks sampling; completion across u16 wraparound arms holdoff.
    pol.sync_load_state(true, seq0, 1_000);
    assert!(!pol.can_sample(1_000) && pol.record_sample(1_000, 3_800).is_none());
    pol.sync_load_state(false, seq0.wrapping_add(1), 1_200);
    assert!(!pol.can_sample(1_200 + u64::from(holdoff) - 1));

    // Feed 5 samples: 3 initial high readings followed by 2 low readings; ring MUST rotate
    // so median3 drops to the new low value on sample 5!
    let hi: u16 = kani::any();
    let lo: u16 = kani::any();
    kani::assume(lo < hi && hi <= 5_000);
    let mut t = 1_200 + u64::from(holdoff);
    assert!(pol.record_sample(t, hi) == Some(hi));
    t += u64::from(interval);
    assert!(pol.record_sample(t, hi) == Some(hi));
    t += u64::from(interval);
    assert!(pol.record_sample(t, hi) == Some(hi));
    t += u64::from(interval);
    let e4 = pol.record_sample(t, lo).expect("sample 4 accepted");
    assert!(e4 == hi); // median(lo, hi, hi) == hi (single low spike still filtered!)
    t += u64::from(interval);
    let e5 = pol.record_sample(t, lo).expect("sample 5 accepted");
    // Now 2 of 3 window slots hold `lo`, so median MUST drop to `lo` and match exact rounded EMA!
    let alp = pol.ema_alpha_shift() as u32;
    let expected_e5 =
        (((hi as u32) * ((1u32 << alp) - 1) + (lo as u32) + (1u32 << (alp - 1))) >> alp) as u16;
    assert!(e5 == expected_e5 && e5 >= lo && e5 <= hi);
    if hi - lo > (1u16 << (alp - 1)) {
        assert!(e5 < hi);
    }

    let mv: u16 = kani::any();
    assert!(is_battery_safe_for_flash_write(BatteryChemistry::LiIon, mv) == (mv >= 3_300));
    kani::cover!(seq0 == u16::MAX, "u16 load_seq wraparound");
    kani::cover!(hi - lo > 8 && e5 < hi, "ring rotation pulls EMA down");
}

/// Proof #7: TLV cursor preflight atomicity & NOR `"MHCF"`/`"MHB1"` boot-loop rollback.
#[kani::proof]
fn proof_tlv_preflight_and_nor_storage_rollback() {
    check_tlv_preflight::<4, 6>(); // exact capacity
    check_tlv_preflight::<4, 5>(); // 1 byte short -> non-mutation
    check_tlv_preflight::<0, 2>(); // zero-length payload

    let existing: u32 = kani::any();
    let next: u32 = kani::any();
    assert!(WordProgram::can_program(existing, next) == ((next & !existing) == 0));

    let streak0: u16 = kani::any();
    let word: u32 = kani::any();
    match step_boot_streak(streak0, word) {
        None => assert!(word == BOOT_ENTRY_ERASED),
        Some(0) => assert!(word == BOOT_ENTRY_HEALTHY),
        Some(s) => assert!(s == streak0.saturating_add(1)),
    }

    let seq_a: u32 = kani::any();
    let seq_b: u32 = kani::any();
    let streak: u16 = kani::any();
    kani::assume(seq_a > 0 && seq_b > 0);
    let sa = Some(SlotSummary {
        seq: seq_a,
        len: 16,
    });
    let sb = Some(SlotSummary {
        seq: seq_b,
        len: 16,
    });
    let sel = select_active_slot(sa, sb, streak);
    if seq_a == seq_b || streak >= BOOT_LOOP_DEFAULTS_THRESHOLD {
        assert!(
            sel.choice == ConfigLoadChoice::CompiledDefaults
                && sel.failed_sectors == FailedSectors::BOTH
        );
    } else if streak >= BOOT_LOOP_THRESHOLD {
        let older = if seq_a > seq_b {
            PersistentConfigStore::SECTOR_B
        } else {
            PersistentConfigStore::SECTOR_A
        };
        match sel.choice {
            ConfigLoadChoice::Rollback { sector, .. } => assert!(sector == older),
            _ => panic!("must rollback"),
        }
    }
    let commit = plan_slot_commit(sa, sb, true, false, true);
    if seq_a == seq_b {
        assert!(commit == Err(StorageError::InvalidHeader));
    } else if seq_a.max(seq_b) == u32::MAX {
        assert!(commit == Err(StorageError::SequenceExhausted));
    } else {
        assert!(commit.is_ok());
    }
    kani::cover!(
        streak >= BOOT_LOOP_THRESHOLD && streak < BOOT_LOOP_DEFAULTS_THRESHOLD && seq_a != seq_b,
        "rollback selected"
    );
    kani::cover!(
        seq_a.max(seq_b) == u32::MAX && seq_a != seq_b,
        "sequence exhausted"
    );
}

/// Proof #12: Universal `SlotHeader` torn-prefix rejection (even when `crc16 == 0xFFFF`!),
/// payload-before-header `PersistentConfigStore` recovery, and `BootLog` full-sector rollover.
#[kani::proof]
#[kani::unwind(18)]
fn proof_persistent_config_store_real_torn_commits_and_boot_log_rollover() {
    // 1. Universal torn 16-byte header prefix proof (zero CRC bit-blasting):
    // For ANY valid SlotHeader (any non-zero seq, any valid payload_len, ANY crc16 including 0xFFFF!),
    // programming only `cut` bytes (`0 <= cut < 16`) onto erased `0xFF` NOR flash MUST fail closed
    // in `SlotHeader::decode` because the trailing `reserved == 0` bytes (`14..16`) remain incomplete!
    let seq: u32 = kani::any();
    let payload_len: u16 = kani::any();
    let crc16: u16 = kani::any();
    kani::assume(seq > 0 && (payload_len as usize) <= SECTOR_SIZE - SLOT_HEADER_LEN);
    let valid_hdr = SlotHeader {
        magic: *b"MHCF",
        seq,
        payload_len,
        flags: 0,
        crc16,
        reserved: 0,
    };
    let encoded = valid_hdr.encode();
    assert!(SlotHeader::decode(&encoded) == Ok(valid_hdr));

    let cut: usize = kani::any();
    kani::assume(cut < SLOT_HEADER_LEN);
    let mut torn_hdr = [0xFFu8; SLOT_HEADER_LEN];
    let mut h = 0usize;
    while h < cut {
        torn_hdr[h] &= encoded[h];
        h += 1;
    }
    assert!(SlotHeader::decode(&torn_hdr).is_err());

    // Arbitrary 16-byte raw header acceptance requires seq > 0, flags == 0, reserved == 0.
    let raw_hdr: [u8; SLOT_HEADER_LEN] = kani::any();
    if let Ok(decoded) = SlotHeader::decode(&raw_hdr) {
        assert!(decoded.seq > 0 && decoded.flags == 0 && decoded.reserved == 0);
    }

    // 2. Concrete payload-before-header torn commit on `PersistentConfigStore`:
    // tearing after `erase_sector` + full payload write (before header commit) preserves Sector A!
    const V1: [u8; 4] = [0xA5, 0x5A, 0x3C, 0xC3];
    const V2: [u8; 4] = [0x12, 0x34, 0x56, 0x78];
    let mut flash = TornNorMock::<32>::new();
    let mut store = match PersistentConfigStore::open(&mut flash) {
        Ok(s) => s,
        Err(_) => panic!("initial open must succeed"),
    };
    assert!(store.record_boot_start(&mut flash) == Ok(1));
    assert!(store.mark_boot_healthy(&mut flash).is_ok());
    let mut verify = [0u8; 8];
    assert!(
        store.commit_config(&mut flash, BatteryChemistry::LiIon, 3_900, &V1, &mut verify)
            == Ok((PersistentConfigStore::SECTOR_A, 1))
    );

    // Tear second commit after erase (step 0) + 4 payload bytes (steps 1..=4), before header (step 5):
    let mut boot2 = match PersistentConfigStore::open(&mut flash) {
        Ok(s) => s,
        Err(_) => panic!("boot2 open must succeed"),
    };
    assert!(boot2.record_boot_start(&mut flash) == Ok(1));
    assert!(boot2.mark_boot_healthy(&mut flash).is_ok());
    flash.tear_countdown = Some(5);
    assert!(boot2
        .commit_config(&mut flash, BatteryChemistry::LiIon, 3_900, &V2, &mut verify)
        .is_err());
    assert!(!boot2.committed_this_boot());

    flash.tear_countdown = None;
    let mut boot3 = match PersistentConfigStore::open(&mut flash) {
        Ok(s) => s,
        Err(_) => panic!("boot3 open must succeed"),
    };
    let mut loaded = [0u8; 4];
    assert!(
        boot3.load_active(&flash, &mut loaded)
            == ConfigLoadChoice::Primary {
                sector: PersistentConfigStore::SECTOR_A,
                seq: 1,
                len: 4,
            }
    );
    assert!(loaded == V1);

    // 3. BootLog full-sector rollover at `next_slot == BOOT_LOG_ENTRIES` preserves capped streak.
    let prior_unhealthy: u16 = kani::any();
    kani::assume(prior_unhealthy <= 10);
    let mut roll_flash = TornNorMock::<32>::new();
    let mut log = BootLog::with_state_for_proof(2, BOOT_LOG_ENTRIES, prior_unhealthy);

    let carry = prior_unhealthy.min(BOOT_LOOP_DEFAULTS_THRESHOLD);
    assert!(log.record_boot_start(&mut roll_flash) == Ok(carry + 1));
    assert!(log.next_slot() == (carry as usize) + 1);
    let reopened = match BootLog::open(&mut roll_flash, 2) {
        Ok(l) => l,
        Err(_) => panic!("reopened rolled-over boot log must succeed"),
    };
    assert!(
        reopened.unhealthy_streak() == carry + 1 && reopened.next_slot() == (carry as usize) + 1
    );

    kani::cover!(
        crc16 == 0xFFFF && cut == 14,
        "torn after crc16==0xFFFF but before reserved==0 trailer"
    );
    kani::cover!(
        prior_unhealthy > BOOT_LOOP_DEFAULTS_THRESHOLD,
        "boot-log rollover caps carry at 6"
    );
}

/// Proof #18: Linear `FlashWriteTx` two-phase commit/abort, `RailPowerGuard`, `SleepLockToken`,
/// and zero-cost `PinNumber` / `SectorIdx` / `SlotGeneration` domain newtype boundaries.
#[kani::proof]
#[kani::unwind(18)]
fn proof_linear_obligations_and_domain_newtypes() {
    use crate::dormant::RailPowerGate;
    use crate::pins::{PinNumber, PIN_UNUSED};
    use crate::sleep_lock::SleepLock;
    use crate::storage::{SectorIdx, SlotGeneration};

    let raw_pin: u8 = kani::any();
    match PinNumber::new(raw_pin) {
        None => assert!(raw_pin == PIN_UNUSED),
        Some(p) => assert!(p.raw() == raw_pin && raw_pin != PIN_UNUSED),
    }

    let raw_sec: u8 = kani::any();
    match SectorIdx::new(raw_sec) {
        None => assert!((raw_sec as usize) >= STORE_SECTORS),
        Some(s) => assert!(s.raw() == raw_sec && s.as_usize() < STORE_SECTORS),
    }

    let raw_gen: u32 = kani::any();
    match SlotGeneration::new(raw_gen) {
        None => assert!(raw_gen == 0),
        Some(g) => {
            assert!(g.raw() == raw_gen && raw_gen > 0);
            match g.checked_next() {
                None => assert!(raw_gen == u32::MAX),
                Some(n) => assert!(n.raw() == raw_gen + 1),
            }
        }
    }

    // Linear RailPowerGuard explicit park disarms drop-bomb and restores idle state.
    let active_high: bool = kani::any();
    let mut rail = RailPowerGate::new(active_high);
    let (guard, on_level) = match rail.acquire_guard() {
        Ok(v) => v,
        Err(_) => panic!("fresh rail acquire must succeed"),
    };
    assert!(on_level == active_high);
    let off_level = match guard.park() {
        Ok(v) => v,
        Err(_) => panic!("park must succeed"),
    };
    assert!(off_level == !active_high && !rail.is_energized());

    // Linear SleepLockToken explicit release disarms drop-bomb and restores can_deep_sleep.
    let lock = SleepLock::new();
    let use_light: bool = kani::any();
    let tok = if use_light {
        match lock.acquire_linear_no_light_sleep() {
            Ok(t) => t,
            Err(_) => panic!("acquire_linear_no_light_sleep must succeed"),
        }
    } else {
        match lock.acquire_linear_no_deep_sleep() {
            Ok(t) => t,
            Err(_) => panic!("acquire_linear_no_deep_sleep must succeed"),
        }
    };
    assert!(!lock.can_deep_sleep());
    tok.release();
    assert!(lock.can_deep_sleep());

    // Linear FlashWriteTx: symbolic commit vs abort_and_quarantine both disarm cleanly.
    let do_commit: bool = kani::any();
    let mut flash = TornNorMock::<32>::new();
    let mut store = match PersistentConfigStore::open(&mut flash) {
        Ok(s) => s,
        Err(_) => panic!("open must succeed"),
    };
    assert!(store.record_boot_start(&mut flash) == Ok(1));
    assert!(store.mark_boot_healthy(&mut flash).is_ok());
    const PAYLOAD: [u8; 4] = [0x11, 0x22, 0x33, 0x44];
    let mut tx = match store.begin_commit(&mut flash, BatteryChemistry::LiIon, 3_900, &PAYLOAD) {
        Ok(t) => t,
        Err(_) => panic!("begin_commit must succeed"),
    };
    if do_commit {
        assert!(tx.write_payload(&PAYLOAD).is_ok());
        let mut verify = [0u8; 4];
        let res = tx.commit_after_payload(&PAYLOAD, &mut verify);
        let expected_gen = match SlotGeneration::new(1) {
            Some(g) => g,
            None => panic!("1 is non-zero"),
        };
        assert!(res == Ok((SectorIdx::SECTOR_A, expected_gen)));
        assert!(store.committed_this_boot());
    } else {
        assert!(tx.abort_and_quarantine().is_ok());
        assert!(!store.committed_this_boot());
    }

    // Linear RtcStagingTx: symbolic commit vs abort both disarm cleanly.
    {
        use crate::retention::{
            RetentionError, RtcAllocator, RtcBlockTag, RtcSlotHandle, RtcStorable,
        };
        #[derive(PartialEq, Eq)]
        struct OneWord(u32);
        impl RtcStorable for OneWord {
            const TAG: RtcBlockTag = RtcBlockTag(0x30);
            const VERSION: u8 = 1;
            const PAYLOAD_WORDS: usize = 1;
            fn payload_word(&self, _idx: usize) -> u32 {
                self.0
            }
            fn decode_from_words(read_word: impl Fn(usize) -> u32) -> Result<Self, RetentionError> {
                Ok(Self(read_word(0)))
            }
        }
        let val: u32 = kani::any();
        let mut bank = [0u32; 4];
        let mut alloc = RtcAllocator::for_bank(&bank);
        let handle: RtcSlotHandle<OneWord> = match alloc.carve() {
            Ok(h) => h,
            Err(_) => panic!("carve must succeed"),
        };
        let mut rtc_tx = match handle.begin_stash(&mut bank) {
            Ok(t) => t,
            Err(_) => panic!("begin_stash must succeed"),
        };
        if do_commit {
            rtc_tx.write_payload(&OneWord(val));
            assert!(rtc_tx.commit().is_ok());
            assert!(handle.restore(&bank) == Ok(OneWord(val)));
        } else {
            rtc_tx.abort();
            assert!(handle.restore(&bank) == Err(RetentionError::EmptyOrTorn));
        }
    }

    kani::cover!(do_commit, "FlashWriteTx and RtcStagingTx committed cleanly");
    kani::cover!(!do_commit, "FlashWriteTx and RtcStagingTx aborted cleanly");
    kani::cover!(
        raw_pin == PIN_UNUSED,
        "PIN_UNUSED rejected by PinNumber::new"
    );
}
