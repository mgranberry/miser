//! Kani proofs for [`crate::slot_jitter::SlotJitterWindow`] and
//! [`crate::watermark::ContiguousWatermark`].

use crate::slot_jitter::SlotJitterWindow;
use crate::timer::NonZeroDeadline;
use crate::watermark::{ContiguousWatermark, WatermarkAdvanceSpec};

/// Fast Kani proof (`< 10 s`): `SlotJitterWindow::select_tx_at_ms` always respects
/// `[window_start_ms + edge_guard_ms, window_end_ms - frame_toa_ms - edge_guard_ms]`,
/// fails closed (`None`) when the frame cannot fit, and produces strictly guarded
/// non-overlapping slots (`>= frame_toa_ms + inter_frame_guard_ms` apart) for any
/// symbolic `i1 != i2` when `guarded_slot_count() >= 2`.
#[kani::proof]
#[kani::solver(kissat)]
fn proof_slot_jitter_window_bounds_and_disjoint_slots() {
    let start: u64 = kani::any();
    let span: u64 = kani::any();
    let toa: u64 = if kani::any() { 41 } else { 112 };
    let guard: u64 = 5;
    kani::assume(start <= 10_000);
    kani::assume(span <= 800);
    let end = start + span;
    let w = SlotJitterWindow {
        window_start_ms: start,
        window_end_ms: end,
        frame_toa_ms: toa,
        edge_guard_ms: guard,
        inter_frame_guard_ms: guard,
    };
    let node_id: u32 = kani::any();
    let salt: u64 = kani::any();
    kani::assume(salt <= 255);

    let res = w.select_tx_at_ms(node_id, salt);
    let earliest = start + guard;
    let fits = end >= earliest + toa + guard;
    if !fits {
        assert!(res.is_none());
        assert!(w.guarded_slot_count() == 0);
        kani::cover!(true, "window too tight returns None");
    } else {
        let Some(at) = res else {
            panic!("fitting window must return Some");
        };
        assert!(at >= earliest);
        assert!(at + toa + guard <= end);
        let step = w.guarded_slot_step_ms();
        assert!(step == toa + guard);
        let count = w.guarded_slot_count();
        if count >= 2 {
            let i1: u64 = kani::any();
            let i2: u64 = kani::any();
            kani::assume(i1 < count && i2 < count && i1 != i2);
            let t1 = w.slot_tx_at_ms(i1);
            let t2 = w.slot_tx_at_ms(i2);
            assert!(t1 >= earliest && t1 + toa + guard <= end);
            assert!(t2 >= earliest && t2 + toa + guard <= end);
            assert!(t1.abs_diff(t2) >= step);
        }
        kani::cover!(count >= 2, "multi-slot guarded stagger");
        kani::cover!(count == 1, "single-slot fit");
    }
}

/// Fast Kani proof (`< 2 s`): `ContiguousWatermark::advance` is strictly monotonic
/// (`next >= before`), never exceeds `head_seq` when advancing, and never jumps past
/// `first_skipped_seq` (zero-skip).
#[kani::proof]
fn proof_contiguous_watermark_monotonic_and_zero_skip() {
    let initial: u32 = kani::any();
    let head_seq: u32 = kani::any();
    let packed_max_seq: u32 = kani::any();
    let has_skip: bool = kani::any();
    let skip_seq: u32 = kani::any();

    let mut wm = ContiguousWatermark::from_seq(initial);
    let spec = WatermarkAdvanceSpec {
        head_seq,
        packed_max_seq,
        first_skipped_seq: if has_skip { Some(skip_seq) } else { None },
    };

    let after = wm.advance(spec);
    assert!(after == wm.seq());
    // Monotonicity: watermark never regresses.
    assert!(after >= initial);

    if after > initial {
        // Any advance is bounded by head_seq and packed_max_seq.
        assert!(after <= head_seq);
        assert!(after <= packed_max_seq);
        // Zero-skip: cannot advance to or past first_skipped_seq.
        if let Some(skip) = spec.first_skipped_seq {
            assert!(after < skip);
        }
    }

    kani::cover!(after > initial && has_skip, "advanced up to before skipped seq");
    kani::cover!(after > initial && !has_skip, "advanced without skip");
    kani::cover!(after == initial && has_skip, "blocked by skipped seq or already ahead");
    kani::cover!(after == initial && !has_skip, "no advance without skip");
}

/// Fast Kani proof (`< 1 s`): `NonZeroDeadline` is 8-byte niche-optimized, maps `0` to `NONE`,
/// and partitions armed timestamps into disjoint `is_active` vs. `is_due` predicates.
#[kani::proof]
fn proof_nonzero_deadline_niche_and_due_bounds() {
    assert!(core::mem::size_of::<NonZeroDeadline>() == core::mem::size_of::<u64>());
    let raw: u64 = kani::any();
    let now_ms: u64 = kani::any();

    let d = NonZeroDeadline::from_raw(raw);
    assert!(d.raw_or_zero() == raw);
    if raw == 0 {
        assert!(d.is_none());
        assert!(!d.is_some());
        assert!(d.get().is_none());
        assert!(!d.is_due(now_ms));
        assert!(!d.is_active(now_ms));
        kani::cover!(true, "zero maps to NONE");
    } else {
        assert!(d.is_some());
        assert!(!d.is_none());
        assert!(d.get() == Some(raw));
        assert!(d.is_due(now_ms) == (now_ms >= raw));
        assert!(d.is_active(now_ms) == (now_ms < raw));
        assert!(d.is_due(now_ms) ^ d.is_active(now_ms));
        kani::cover!(d.is_due(now_ms), "armed deadline is due");
        kani::cover!(d.is_active(now_ms), "armed deadline is active");
    }
}
