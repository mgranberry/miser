use crate::clocks::{
    clamp_sleep_clock_ppm, plan_sleep_clocks, BoardClocks, LowFreqClockDiscovery, SleepClockState,
    XtalProbeOutcome, MAX_SLEEP_CLOCK_PPM, MIN_SLEEP_CLOCK_PPM, RTC_CLOCK_RETENTION_WORDS,
};
use crate::retention::{RetentionError, RtcBlockTag, RtcRetentionSlot};

/// Proof #6: Real torn-write prefix rejection (`cut in 1..=(N+2)` over an already-valid block!),
/// 128-bit single-bit-flip rejection, and strict `SleepClockState` flag validation.
#[kani::proof]
fn proof_rtc_retention_real_torn_writes_bitflips_and_clock_flags() {
    // 1. Real torn-write proof over an already-valid block in RAM: cutting write_committed at
    // ANY intermediate step `cut in 1..=(N+2)` MUST fail closed with `EmptyOrTorn`!
    const N: usize = 2;
    let old_payload: [u32; N] = [kani::any(), kani::any()];
    let new_payload: [u32; N] = [kani::any(), kani::any()];
    let mut ram = [0u32; N + 2];
    assert!(RtcRetentionSlot::<N>::encode_to_slice(
        RtcBlockTag::CLOCK_PLAN,
        1,
        &old_payload,
        &mut ram
    ));
    assert!(RtcRetentionSlot::<N>::validate(&ram, RtcBlockTag::CLOCK_PLAN, 1) == Ok(old_payload));

    let cut: usize = (kani::any::<usize>() % (N + 2)) + 1; // 1..=4 (all intermediate steps before final commit #5)
    let mut step = 0usize;
    RtcRetentionSlot::<N>::write_committed(
        RtcBlockTag::CLOCK_PLAN,
        1,
        &new_payload,
        |idx, val| {
            if step < cut {
                ram[idx] = val;
            }
            step += 1;
        },
        || {},
    );
    assert!(step == N + 3);
    assert!(
        RtcRetentionSlot::<N>::validate(&ram, RtcBlockTag::CLOCK_PLAN, 1)
            == Err(RetentionError::EmptyOrTorn)
    );

    // 2. SleepClockState roundtrip, strict flag validation, & 128-bit single-bit-flip rejection.
    let raw_ppm: u16 = kani::any();
    let clamped = clamp_sleep_clock_ppm(raw_ppm);
    assert!(clamped >= MIN_SLEEP_CLOCK_PPM && clamped <= MAX_SLEEP_CLOCK_PPM);

    let has_xtal: bool = kani::any();
    let probe_sel: u8 = kani::any();
    let probe = match probe_sel % 3 {
        0 => XtalProbeOutcome::Skipped,
        1 => XtalProbeOutcome::Oscillating,
        _ => XtalProbeOutcome::TimedOut,
    };
    let clocks = BoardClocks {
        lfclk: if has_xtal {
            LowFreqClockDiscovery::ProbeExternalXtal32k {
                xtal_accuracy_ppm: raw_ppm,
                rc_accuracy_ppm: MAX_SLEEP_CLOCK_PPM,
            }
        } else {
            LowFreqClockDiscovery::InternalRcOnly {
                accuracy_ppm: raw_ppm,
            }
        },
        hf_xtal_ble_lp_fallback: kani::any(),
    };
    let plan = plan_sleep_clocks(clocks, probe);
    let mut state = SleepClockState::from_plan(plan);
    let period_q19: u32 = kani::any();
    let _ = state.record_rc_cal(period_q19);

    let mut words = [0u32; RTC_CLOCK_RETENTION_WORDS];
    assert!(state.save_to_storage(&mut words));
    let restored = SleepClockState::load_from_storage(&words);
    assert!(restored.is_ok());

    let bit_idx: usize = kani::any();
    kani::assume(bit_idx < 128);
    let mut flipped = words;
    flipped[bit_idx / 32] ^= 1u32 << (bit_idx % 32);
    assert!(RtcRetentionSlot::<2>::validate(&flipped, RtcBlockTag::CLOCK_PLAN, 1).is_err());

    // Arbitrary raw payload words that violate clock invariants (e.g. unknown bit or EXT_XTAL + period != 0)
    // are rejected with InvalidPayload even when checksum is valid!
    let mut bad_words = [0u32; RTC_CLOCK_RETENTION_WORDS];
    assert!(RtcRetentionSlot::<2>::encode_to_slice(
        RtcBlockTag::CLOCK_PLAN,
        1,
        &[(1u32 << 19) | (1u32 << 17) | 30, 99],
        &mut bad_words,
    ));
    assert!(SleepClockState::restore_retention(&bad_words) == Err(RetentionError::InvalidPayload));

    kani::cover!(cut == 1, "torn immediately after header invalidate");
    kani::cover!(cut == N + 2, "torn immediately before header commit");
}

/// Proof #15 (HYP-01): `RtcAllocator` non-overlap, capacity bounds, zero-tag rejection,
/// streaming `RtcSlotHandle::stash`/`restore` bijection, and 4-phase torn-write rejection.
#[kani::proof]
fn proof_rtc_allocator_non_overlap_bounds_and_torn_write() {
    use crate::retention::{RtcAllocator, RtcStorable, RtcWordBank};

    struct InvalidTagBlock;
    impl RtcStorable for InvalidTagBlock {
        const TAG: RtcBlockTag = RtcBlockTag(0);
        const VERSION: u8 = 1;
        const PAYLOAD_WORDS: usize = 1;
        fn payload_word(&self, _idx: usize) -> u32 {
            0
        }
        fn decode_from_words(_read_word: impl Fn(usize) -> u32) -> Result<Self, RetentionError> {
            Ok(Self)
        }
    }

    #[derive(Clone, Copy, PartialEq, Eq)]
    struct PairBlock(u32, u32);
    impl RtcStorable for PairBlock {
        const TAG: RtcBlockTag = RtcBlockTag(0x10);
        const VERSION: u8 = 1;
        const PAYLOAD_WORDS: usize = 2;
        fn payload_word(&self, idx: usize) -> u32 {
            if idx == 0 {
                self.0
            } else {
                self.1
            }
        }
        fn decode_from_words(read_word: impl Fn(usize) -> u32) -> Result<Self, RetentionError> {
            Ok(Self(read_word(0), read_word(1)))
        }
    }

    #[derive(Clone, Copy, PartialEq, Eq)]
    struct SingleBlock(u32);
    impl RtcStorable for SingleBlock {
        const TAG: RtcBlockTag = RtcBlockTag(0x11);
        const VERSION: u8 = 2;
        const PAYLOAD_WORDS: usize = 1;
        fn payload_word(&self, _idx: usize) -> u32 {
            self.0
        }
        fn decode_from_words(read_word: impl Fn(usize) -> u32) -> Result<Self, RetentionError> {
            Ok(Self(read_word(0)))
        }
    }

    // 1. Tag 0 fails closed without advancing cursor.
    let mut alloc = RtcAllocator::new(7);
    assert!(alloc.carve::<InvalidTagBlock>().is_err());
    assert!(alloc.used_words() == 0 && alloc.remaining_words() == 7);

    // 2. Carve two non-overlapping slots (4w + 3w = 7w exact capacity); 3rd fails closed.
    let Ok(h1) = alloc.carve::<PairBlock>() else {
        panic!("first carve must succeed");
    };
    let Ok(h2) = alloc.carve::<SingleBlock>() else {
        panic!("second carve must succeed");
    };
    assert!(usize::from(h1.base_word()) + h1.word_len() <= usize::from(h2.base_word()));
    assert!(alloc.used_words() == 7 && alloc.remaining_words() == 0);
    assert!(alloc.carve::<SingleBlock>().is_err());
    assert!(alloc.used_words() == 7);

    // 3. Stashing into h1 does not disturb h2, and vice versa.
    let mut bank = [0u32; 7];
    let p1 = PairBlock(kani::any(), kani::any());
    let s1 = SingleBlock(kani::any());
    assert!(h1.stash(&mut bank, &p1).is_ok());
    assert!(h2.stash(&mut bank, &s1).is_ok());
    assert!(h1.restore(&bank) == Ok(p1));
    assert!(h2.restore(&bank) == Ok(s1));

    // 4. Stashing into a too-small bank fails closed without mutating the bank.
    let mut small_bank = [0xAAu32; 6];
    assert!(h2.stash(&mut small_bank, &s1) == Err(RetentionError::BankTooSmall));
    let w: usize = kani::any();
    kani::assume(w < 6);
    assert!(small_bank[w] == 0xAAu32);

    // 5. Real 4-phase torn-write prefix rejection on h1 over an already-valid bank.
    struct TornBank<'a> {
        words: &'a mut [u32; 7],
        cut: usize,
        step: usize,
    }
    impl RtcWordBank for TornBank<'_> {
        fn len_words(&self) -> usize {
            7
        }
        fn read_word(&self, index: usize) -> u32 {
            self.words[index]
        }
        fn write_word(&mut self, index: usize, value: u32) {
            if self.step < self.cut {
                self.words[index] = value;
            }
            self.step += 1;
        }
    }
    let cut: usize = (kani::any::<usize>() % 4) + 1; // 1..=4 (before final header commit #5)
    let p2 = PairBlock(kani::any(), kani::any());
    {
        let mut torn = TornBank {
            words: &mut bank,
            cut,
            step: 0,
        };
        assert!(h1.stash(&mut torn, &p2).is_ok());
        assert!(torn.step == 5);
    }
    assert!(h1.restore(&bank) == Err(RetentionError::EmptyOrTorn));
    // Neighboring slot h2 remains completely intact!
    assert!(h2.restore(&bank) == Ok(s1));

    kani::cover!(cut == 1, "torn right after header invalidate");
    kani::cover!(cut == 4, "torn right before header commit");
}
