//! Bounded CBMC (`cargo kani`) formal verification suite for `hypnos`.

use miser::storage::{StorageError, SECTOR_SIZE, STORE_SECTORS};

use crate::flash::{checked_offset_addr, valid_geometry, AlignedChunk};

fn apply_chunk(flash: &mut [u8; 16], addr: u32, bytes: &[u8]) {
    assert!(addr.is_multiple_of(4));
    assert!(!bytes.is_empty() && bytes.len().is_multiple_of(4));
    let start = addr as usize;
    assert!(start + bytes.len() <= flash.len());
    let mut i = 0usize;
    while i < bytes.len() {
        flash[start + i] &= bytes[i];
        i += 1;
    }
}

fn check_aligned_chunk_len<const LEN: usize>() -> usize {
    let init_flash: [u8; 16] = kani::any();
    let payload: [u8; LEN] = kani::any();
    // Covers all 4 alignment residue classes modulo 4 (`0, 1, 2, 3`).
    let offset: usize = kani::any();
    kani::assume(offset < 4 && offset + LEN <= 16);

    let mut flash = init_flash;
    let mut addr = offset as u32;
    let mut remaining: &[u8] = &payload;
    let mut scratch = [0xFFu8; 4];
    let mut chunks = 0usize;

    // Unroll the 3-chunk upper bound explicitly (avoids symbolic fat-slice loop unrolling):
    if let Some(c1) = AlignedChunk::next(addr, remaining, &mut scratch) {
        chunks += 1;
        assert!(c1.consumed > 0 && c1.consumed <= remaining.len());
        apply_chunk(&mut flash, c1.address, c1.bytes);
        addr += c1.consumed as u32;
        remaining = &remaining[c1.consumed..];
    }
    if let Some(c2) = AlignedChunk::next(addr, remaining, &mut scratch) {
        chunks += 1;
        assert!(c2.consumed > 0 && c2.consumed <= remaining.len());
        apply_chunk(&mut flash, c2.address, c2.bytes);
        addr += c2.consumed as u32;
        remaining = &remaining[c2.consumed..];
    }
    if let Some(c3) = AlignedChunk::next(addr, remaining, &mut scratch) {
        chunks += 1;
        assert!(c3.consumed > 0 && c3.consumed <= remaining.len());
        apply_chunk(&mut flash, c3.address, c3.bytes);
        addr += c3.consumed as u32;
        remaining = &remaining[c3.consumed..];
    }

    // Proves termination in <= 3 chunks for EVERY modulo-4 residue and payload!
    assert!(remaining.is_empty());
    assert!(AlignedChunk::next(addr, remaining, &mut scratch).is_none());

    // Universal symbolic witness over all 16 bytes: target slice applied NOR &=,
    // and every neighbor byte outside [offset .. offset + LEN] is untouched!
    let w: usize = kani::any();
    kani::assume(w < 16);
    if w >= offset && w < offset + LEN {
        assert!(flash[w] == (init_flash[w] & payload[w - offset]));
    } else {
        assert!(flash[w] == init_flash[w]);
    }
    chunks
}

/// Proof #1: `AlignedChunk::next` 4-byte alignment, `<= 3` write batching, exact NOR payload
/// application, and universal neighbor-byte non-interference across unaligned lengths.
#[kani::proof]
#[kani::unwind(17)]
fn proof_aligned_chunk_bounds_nor_preservation_and_max_three_writes() {
    assert!(check_aligned_chunk_len::<0>() == 0);
    let c1 = check_aligned_chunk_len::<1>();
    let c4 = check_aligned_chunk_len::<4>();
    let c11 = check_aligned_chunk_len::<11>();
    assert!(c1 <= 1 && c4 <= 2 && c11 <= 3);
    kani::cover!(
        c11 == 3,
        "unaligned write batches into prefix + middle + tail"
    );
}

/// Proof #2: `valid_geometry` and `checked_offset_addr` exact widened-integer overflow fencing.
#[kani::proof]
fn proof_flash_adapter_geometry_and_checked_addr_overflow_fencing() {
    let erase_size: usize = kani::any();
    let write_size: usize = kani::any();
    let expected_geom =
        erase_size == 4_096 && (write_size == 1 || write_size == 2 || write_size == 4);
    assert!(valid_geometry(erase_size, write_size) == expected_geom);

    let base_offset: u32 = kani::any();
    let sector: usize = kani::any();
    let offset: usize = kani::any();
    let len: usize = kani::any();

    let res = checked_offset_addr(base_offset, sector, offset, len);
    let in_sector =
        sector < STORE_SECTORS && (offset as u128) + (len as u128) <= (SECTOR_SIZE as u128);
    if !in_sector {
        assert!(res == Err(StorageError::OutOfBounds));
    } else {
        let wide_addr =
            (base_offset as u128) + (sector as u128) * (SECTOR_SIZE as u128) + (offset as u128);
        if wide_addr > (u32::MAX as u128) {
            assert!(res == Err(StorageError::OutOfBounds));
        } else {
            assert!(res == Ok(wide_addr as u32));
        }
    }

    kani::cover!(
        expected_geom && write_size == 2,
        "2-byte write granule accepted"
    );
    kani::cover!(
        in_sector && res == Err(StorageError::OutOfBounds),
        "u32 base_offset wraparound rejected"
    );
}

/// Proof #3: `SleepPinPlanner` polarity resolution (active-low FET `P0.14`),
/// lease-aware GNSS `VRTC` retention (`P0.08`), open-drain HiZ release,
/// duplicate pin non-mutation, and grounded-button (`GPIO21`/`K1`) push-pull exclusion.
#[kani::proof]
#[kani::unwind(10)]
fn proof_sleep_pin_planner_polarity_leases_and_no_button_contention() {
    use miser::pins::PinNumber;
    use miser::sleep_plan::WakePinKind;

    use crate::sleep_planner::{
        LeaseBit, LeaseMask, OutputSleepPolicy, PinDeclaration, SleepPinPlanError, SleepPinPlanner,
    };

    let active_high_fet: bool = kani::any();
    let active_high_vrtc: bool = kani::any();
    let active_high_exp: bool = kani::any();
    let vrtc_leased: bool = kani::any();

    let Some(vrtc_bit) = LeaseBit::new(0) else {
        panic!("bit 0 valid");
    };
    let Some(btn_pin) = PinNumber::new(21) else {
        panic!("pin 21 valid");
    };
    let Some(fet_pin) = PinNumber::new(14) else {
        panic!("pin 14 valid");
    };
    let Some(vrtc_pin) = PinNumber::new(8) else {
        panic!("pin 8 valid");
    };
    let Some(od_pin) = PinNumber::new(5) else {
        panic!("pin 5 valid");
    };
    let Some(hiz_pin) = PinNumber::new(9) else {
        panic!("pin 9 valid");
    };
    let Some(high_hiz_pin) = PinNumber::new(70) else {
        panic!("pin 70 valid");
    };

    let mut planner = SleepPinPlanner::<8>::new();
    assert!(planner
        .declare(PinDeclaration::mcu_input_pull_up(
            btn_pin,
            Some(WakePinKind::UnconditionalExternal)
        ))
        .is_ok());
    assert!(planner
        .declare(PinDeclaration::mcu_output(
            fet_pin,
            active_high_fet,
            OutputSleepPolicy::Deassert
        ))
        .is_ok());
    assert!(planner
        .declare(PinDeclaration::mcu_output(
            vrtc_pin,
            active_high_vrtc,
            OutputSleepPolicy::AssertWhileLeased(vrtc_bit)
        ))
        .is_ok());
    assert!(planner
        .declare(PinDeclaration::mcu_open_drain(
            od_pin,
            OutputSleepPolicy::AssertWhileLeased(vrtc_bit)
        ))
        .is_ok());
    assert!(planner.declare(PinDeclaration::mcu_hiz(hiz_pin)).is_ok());
    assert!(planner
        .declare(PinDeclaration::mcu_hiz(high_hiz_pin))
        .is_ok());
    assert!(planner
        .declare(PinDeclaration::expander_output(
            0,
            1,
            active_high_exp,
            OutputSleepPolicy::AssertWhileLeased(vrtc_bit)
        ))
        .is_ok());

    // Duplicate declaration of grounded button GPIO21 as push-pull MUST fail without mutation.
    let before_len = planner.len();
    let leases = if vrtc_leased {
        LeaseMask::EMPTY.with(vrtc_bit)
    } else {
        LeaseMask::EMPTY
    };
    let Ok(before_planned) = planner.build(leases) else {
        panic!("valid planner must build before dup");
    };
    let dup_res = planner.declare(PinDeclaration::mcu_output(
        btn_pin,
        true,
        OutputSleepPolicy::KeepAsserted,
    ));
    assert!(dup_res == Err(SleepPinPlanError::DuplicateMcuPin(21)));
    assert!(planner.len() == before_len);
    kani::cover!(
        true,
        "duplicate grounded-button output declaration rejected"
    );

    // Invalid PIN_UNUSED latch pins and ExpanderOutput ReleaseHiZ MUST fail closed without mutation.
    assert!(
        planner.set_power_latch(miser::sleep_plan::PowerLatchMode::HoldPin {
            enable_pin: miser::pins::PIN_UNUSED,
            button_pin: None,
        }) == Err(SleepPinPlanError::InvalidLatchPin(miser::pins::PIN_UNUSED))
    );
    assert!(
        planner.declare(PinDeclaration::expander_output(
            0,
            2,
            false,
            OutputSleepPolicy::ReleaseHiZ,
        )) == Err(SleepPinPlanError::UnsupportedExpanderHiZ {
            expander: 0,
            bit: 2,
        })
    );
    assert!(planner.len() == before_len);

    let Ok(planned) = planner.build(leases) else {
        panic!("valid planner must build");
    };
    assert!(planned.mcu_plan().sleep_hold_count == before_planned.mcu_plan().sleep_hold_count);
    assert!(planned.mcu_plan().wake_input_count == before_planned.mcu_plan().wake_input_count);
    assert!(planned.hiz_mask() == before_planned.hiz_mask());

    // Grounded button (21) and HiZ pin (9) NEVER appear in MCU sleep_holds.
    let holds = planned.mcu_plan().sleep_holds();
    let mut found_fet = false;
    let mut found_vrtc = false;
    let mut found_od = false;
    let mut i = 0usize;
    while i < holds.len() {
        if let Some(h) = holds[i] {
            assert!(h.pin != 21);
            assert!(h.pin != 9);
            if h.pin == 14 {
                assert!(h.high == !active_high_fet);
                found_fet = true;
            } else if h.pin == 8 {
                assert!(h.high == (active_high_vrtc == vrtc_leased));
                found_vrtc = true;
            } else if h.pin == 5 {
                // Open-drain only drives LOW when leased; never push-pull HIGH.
                assert!(vrtc_leased && !h.high);
                found_od = true;
            }
        }
        i += 1;
    }
    assert!(found_fet && found_vrtc);
    assert!(found_od == vrtc_leased);
    assert!(planned.is_hiz(hiz_pin));
    assert!(planned.is_hiz(high_hiz_pin));
    assert!(planned.is_hiz(od_pin) == !vrtc_leased);
    assert!((planned.hiz_mask() & (1u64 << 9)) != 0);
    assert!(((planned.hiz_mask() & (1u64 << 5)) != 0) == !vrtc_leased);
    kani::cover!(
        planned.is_hiz(high_hiz_pin),
        "high GPIO >= 64 HiZ directive preserved without silent drop"
    );

    // Expander hold reflects polarity and lease state.
    let exp_holds = planned.expander_holds();
    assert!(exp_holds.len() == 1);
    let Some(eh) = exp_holds[0] else {
        panic!("expander hold present");
    };
    assert!(eh.expander == 0 && eh.bit == 1 && eh.high == (active_high_exp == vrtc_leased));

    kani::cover!(!active_high_fet, "active-low FET deasserts HIGH");
    kani::cover!(
        vrtc_leased && active_high_vrtc,
        "VRTC retained HIGH while leased"
    );
    kani::cover!(
        !vrtc_leased,
        "VRTC deasserted and open-drain released HiZ when unleased"
    );
}

#[derive(PartialEq, Eq)]
struct MockKaniBus<'a> {
    hw: &'a core::cell::Cell<[u8; 2]>,
    fail_plan: [bool; 8],
    latch_on_fail: [bool; 8],
    step: usize,
}

impl crate::spi_cs::ExpanderBus for MockKaniBus<'_> {
    type Error = u8;

    fn write_port(&mut self, port: usize, value: u8) -> Result<(), u8> {
        let idx = self.step;
        self.step += 1;
        if idx < self.fail_plan.len() && self.fail_plan[idx] {
            if self.latch_on_fail[idx] {
                let mut cur = self.hw.get();
                cur[port] = value;
                self.hw.set(cur);
            }
            return Err(0xE1);
        }
        let mut cur = self.hw.get();
        cur[port] = value;
        self.hw.set(cur);
        Ok(())
    }
}

/// Proof #4: `ExpanderShadow<B, 2>` + `SharedSpiCsGuard` all-CS-high init invariant,
/// single-CS mutual exclusion, CS-pin protection in `set_pin`, ambiguous acquire-I2C
/// `BusFault` latching (including post-latch LOW before I2C error), and fail-closed
/// release-I2C fault + recovery.
#[kani::proof]
#[kani::unwind(6)]
fn proof_expander_shadow_all_cs_high_mutual_exclusion_and_i2c_rollback() {
    use crate::spi_cs::{CsError, ExpanderError, ExpanderPin, ExpanderShadow};
    use core::cell::Cell;

    let init_out: [u8; 2] = kani::any();
    let fail_init: bool = kani::any();
    let fail_set: bool = kani::any();
    let fail_acq1: bool = kani::any();
    let latch_acq_fault: bool = kani::any();
    let fail_rel1: bool = kani::any();
    let fail_rec: bool = kani::any();

    let Some(ex_lora_cs) = ExpanderPin::new(0, 1) else {
        panic!("valid pin");
    };
    let Some(ex_lcd_cs) = ExpanderPin::new(0, 2) else {
        panic!("valid pin");
    };
    let Some(led_pin) = ExpanderPin::new(1, 0) else {
        panic!("valid pin");
    };
    let cs_mask = [ex_lora_cs.mask() | ex_lcd_cs.mask(), 0u8];

    // Write sequence:
    //   step 0: init port 0 (fails iff fail_init)
    //   step 1: init port 1
    //   step 2: set_pin(led_pin, true) (fails iff fail_set)
    //   step 3: acquire_cs(ex_lora_cs) (fails iff fail_acq1; may physically latch LOW before Err)
    //   step 4: if fail_acq1 -> recover_all_cs_high (fails iff fail_rec)
    //           else -> release(ex_lora_cs) (fails iff fail_rel1)
    //   step 5: if !fail_acq1 && fail_rel1 -> recover_all_cs_high (fails iff fail_rec)
    let hw = Cell::new([0u8; 2]);
    let bus = MockKaniBus {
        hw: &hw,
        fail_plan: [
            fail_init,
            false,
            fail_set,
            fail_acq1,
            if fail_acq1 { fail_rec } else { fail_rel1 },
            fail_rec,
            false,
            false,
        ],
        latch_on_fail: [
            false,
            false,
            false,
            latch_acq_fault,
            false,
            false,
            false,
            false,
        ],
        step: 0,
    };
    let init_res = ExpanderShadow::init(bus, init_out, cs_mask);
    if fail_init {
        assert!(init_res == Err(0xE1));
        kani::cover!(true, "init fails closed on I2C error");
        return;
    }
    let Ok(mut shadow) = init_res else {
        panic!("init must succeed when bus healthy");
    };

    // Invariant 1: All CS bits HIGH in both hardware and shadow after init.
    assert!(shadow.shadow_port(0) == Some(hw.get()[0]));
    assert!(shadow.shadow_port(1) == Some(hw.get()[1]));
    assert!((hw.get()[0] & cs_mask[0]) == cs_mask[0]);

    // Invariant 2: set_pin cannot touch CS bits.
    let before_hw = hw.get();
    assert!(shadow.set_pin(ex_lora_cs, false) == Err(ExpanderError::CsPinRequiresGuard));
    assert!(hw.get() == before_hw);
    assert!(shadow.shadow_port(0) == Some(hw.get()[0]));

    // Invariant 3: set_pin on non-CS pin rolls back cleanly on I2C error.
    let set_res = shadow.set_pin(led_pin, true);
    assert!(shadow.shadow_port(0) == Some(hw.get()[0]));
    assert!(shadow.shadow_port(1) == Some(hw.get()[1]));
    if fail_set {
        assert!(set_res == Err(ExpanderError::Bus(0xE1)));
        kani::cover!(true, "set_pin I2C error leaves shadow synced with hw");
    } else {
        assert!(set_res == Ok(()));
    }

    // Invariant 4: acquire_cs asserts only the requested CS bit LOW while active,
    // and ambiguous acquire_cs I2C failure (whether or not the expander physically
    // latched CS LOW before reporting Err) latches BusFault, blocking subsequent
    // acquire_cs and set_pin until recover_all_cs_high succeeds.
    let mut spi = 0u8;
    let acq_and_rel = match shadow.acquire_cs(&mut spi, ex_lora_cs) {
        Err(err) => Err(err),
        Ok(guard) => {
            assert!(!fail_acq1);
            // Only EX_LORA_CS is LOW; EX_LCD_CS stays HIGH!
            assert!((hw.get()[0] & ex_lora_cs.mask()) == 0);
            assert!((hw.get()[0] & ex_lcd_cs.mask()) == ex_lcd_cs.mask());
            Ok(guard.release())
        }
    };
    let rel_res = match acq_and_rel {
        Err(err) => {
            assert!(fail_acq1 && err == CsError::Bus(0xE1));
            assert!(shadow.is_faulted());
            assert!(shadow.active_cs().is_none());
            // Physical EX_LORA_CS is LOW iff the fault occurred after latching.
            assert!(((hw.get()[0] & ex_lora_cs.mask()) == 0) == latch_acq_fault);
            assert!((hw.get()[0] & ex_lcd_cs.mask()) == ex_lcd_cs.mask());
            // Both second CS acquisition and set_pin MUST be refused while faulted!
            assert!(matches!(
                shadow.acquire_cs(&mut spi, ex_lcd_cs),
                Err(CsError::BusFaulted)
            ));
            assert!(shadow.set_pin(led_pin, false) == Err(ExpanderError::BusFaulted));
            assert!((hw.get()[0] & ex_lcd_cs.mask()) == ex_lcd_cs.mask());
            kani::cover!(
                latch_acq_fault,
                "post-latch acquire_cs I2C error latches BusFault and fences second CS"
            );
            kani::cover!(
                !latch_acq_fault,
                "pre-latch acquire_cs I2C error latches BusFault and fences second CS"
            );
            let rec_res = shadow.recover_all_cs_high();
            if fail_rec {
                assert!(rec_res == Err(0xE1));
                assert!(shadow.is_faulted());
            } else {
                assert!(rec_res == Ok(()));
                assert!(!shadow.is_faulted());
                assert!((hw.get()[0] & cs_mask[0]) == cs_mask[0]);
                assert!(shadow.shadow_port(0) == Some(hw.get()[0]));
                kani::cover!(
                    latch_acq_fault,
                    "recovery restores latched-LOW CS HIGH after ambiguous acquire fault"
                );
            }
            return;
        }
        Ok(r) => r,
    };
    assert!(shadow.shadow_port(0) == Some(hw.get()[0]));
    if fail_rel1 {
        assert!(rel_res == Err(0xE1));
        assert!(shadow.is_faulted());
        assert!((hw.get()[0] & ex_lora_cs.mask()) == 0);
        // Second CS and set_pin MUST be refused while faulted!
        assert!(matches!(
            shadow.acquire_cs(&mut spi, ex_lcd_cs),
            Err(CsError::BusFaulted)
        ));
        assert!(shadow.set_pin(led_pin, false) == Err(ExpanderError::BusFaulted));
        assert!((hw.get()[0] & ex_lcd_cs.mask()) == ex_lcd_cs.mask());
        kani::cover!(true, "release I2C failure fences second CS acquisition");

        // Recovery restores all CS HIGH iff bus succeeds.
        let rec_res = shadow.recover_all_cs_high();
        assert!(shadow.shadow_port(0) == Some(hw.get()[0]));
        if fail_rec {
            assert!(rec_res == Err(0xE1));
            assert!(shadow.is_faulted());
            kani::cover!(true, "recovery I2C failure keeps fault latched");
        } else {
            assert!(rec_res == Ok(()));
            assert!(!shadow.is_faulted());
            assert!((hw.get()[0] & cs_mask[0]) == cs_mask[0]);
            kani::cover!(true, "recovery restores all-CS-high and clears fault");
        }
    } else {
        assert!(rel_res == Ok(()));
        assert!(!shadow.is_faulted());
        assert!((hw.get()[0] & cs_mask[0]) == cs_mask[0]);
        kani::cover!(true, "normal acquire + release cycle preserves all-CS-high");
    }
}
