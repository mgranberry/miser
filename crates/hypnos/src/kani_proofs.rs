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
