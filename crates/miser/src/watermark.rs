//! Monotonic contiguous sync watermark (`#![no_std]`, zero-heap, `#![forbid(unsafe_code)]`).
//!
//! `ContiguousWatermark` is a `#[repr(transparent)]` `u32` cursor whose [`ContiguousWatermark::advance`]
//! method advances within caller-reported packing bounds for one non-wrapping sequence epoch.

/// Typed inputs for [`ContiguousWatermark::advance`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct WatermarkAdvanceSpec {
    /// Current head in the same sequence epoch.
    pub head_seq: u32,
    /// Highest sequence packed for the update.
    pub packed_max_seq: u32,
    /// First gap in the packed range, if any. The caller must report the earliest gap.
    pub first_skipped_seq: Option<u32>,
}

/// Monotonic contiguous sync watermark (`0 B` overhead over `u32`) within one
/// non-wrapping sequence epoch. Reset or restore the cursor when changing epochs.
///
/// ```
/// use miser::watermark::{ContiguousWatermark, WatermarkAdvanceSpec};
///
/// let mut wm = ContiguousWatermark::ZERO;
/// assert_eq!(
///     wm.advance(WatermarkAdvanceSpec {
///         head_seq: 10,
///         packed_max_seq: 8,
///         first_skipped_seq: Some(5),
///     }),
///     4
/// );
/// assert_eq!(wm.seq(), 4);
/// ```
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[repr(transparent)]
pub struct ContiguousWatermark(u32);

impl ContiguousWatermark {
    /// Initial watermark at sequence `0`.
    pub const ZERO: Self = Self(0);

    /// Construct a watermark at a known persisted sequence number.
    #[inline]
    pub const fn from_seq(seq: u32) -> Self {
        Self(seq)
    }

    /// Current contiguous watermark sequence number.
    #[inline]
    pub const fn seq(self) -> u32 {
        self.0
    }

    /// Reset the watermark to `0`.
    #[inline]
    pub fn reset(&mut self) {
        *self = Self::ZERO;
    }

    /// Advance monotonically through `spec.packed_max_seq` without ever skipping
    /// `spec.first_skipped_seq` or exceeding `spec.head_seq`. Returns the retained cursor
    /// when a cap is at or below it, including when the supplied head has moved backward.
    #[inline]
    pub fn advance(&mut self, spec: WatermarkAdvanceSpec) -> u32 {
        let capped = match spec.first_skipped_seq {
            Some(skip) => {
                let before_skip = skip.saturating_sub(1);
                if spec.packed_max_seq < before_skip {
                    spec.packed_max_seq
                } else {
                    before_skip
                }
            }
            None => spec.packed_max_seq,
        };
        let clamped = if capped > spec.head_seq {
            spec.head_seq
        } else {
            capped
        };
        if clamped > self.0 {
            self.0 = clamped;
        }
        self.0
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn watermark_is_zero_overhead_u32() {
        assert_eq!(
            core::mem::size_of::<ContiguousWatermark>(),
            core::mem::size_of::<u32>()
        );
        assert_eq!(
            core::mem::align_of::<ContiguousWatermark>(),
            core::mem::align_of::<u32>()
        );
    }

    #[test]
    fn advance_caps_before_skipped_and_head() {
        let mut wm = ContiguousWatermark::ZERO;
        // Skipped at 5 caps advance at 4 even though packed_max_seq is 9.
        assert_eq!(
            wm.advance(WatermarkAdvanceSpec {
                head_seq: 12,
                packed_max_seq: 9,
                first_skipped_seq: Some(5),
            }),
            4
        );
        // Never regresses when a smaller packed_max_seq arrives.
        assert_eq!(
            wm.advance(WatermarkAdvanceSpec {
                head_seq: 12,
                packed_max_seq: 2,
                first_skipped_seq: None,
            }),
            4
        );
        // Clamps to head_seq when packed_max_seq > head_seq.
        assert_eq!(
            wm.advance(WatermarkAdvanceSpec {
                head_seq: 7,
                packed_max_seq: 20,
                first_skipped_seq: None,
            }),
            7
        );
        wm.reset();
        assert_eq!(wm.seq(), 0);
    }

    #[test]
    fn skip_at_zero_saturates_without_underflow() {
        let mut wm = ContiguousWatermark::from_seq(3);
        assert_eq!(
            wm.advance(WatermarkAdvanceSpec {
                head_seq: 10,
                packed_max_seq: 10,
                first_skipped_seq: Some(0),
            }),
            3
        );
    }
}
