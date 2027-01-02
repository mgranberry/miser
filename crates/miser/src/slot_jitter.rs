//! Physics-derived deterministic slot jitter / stagger window (`#![no_std]`, zero-heap,
//! `#![forbid(unsafe_code)]`).
//!
//! Assigns sibling responders to guarded `frame_toa_ms + inter_frame_guard_ms`
//! sub-slots inside `[window_start_ms + edge_guard_ms, window_end_ms - frame_toa_ms - edge_guard_ms]`
//! using a deterministic SplitMix64 hash of `(node_id, salt)`. Fails closed (`None`) when the
//! frame plus edge guards cannot fit. Distinct guarded slots are disjoint, but responders
//! can select the same slot. A window with one guarded slot jitters within its usable span.

/// Cross-lane bit rotation for mixing `salt` with `node_id` inside [`SlotJitterWindow`]
/// (odd half-word + 1 rotation so low-bit salts spread across high ID bits).
pub const SLOT_JITTER_SALT_ROTATE_BITS: u32 = (u32::BITS >> 1) + 1;

/// SplitMix64 avalanche shift 1.
const SPLITMIX64_SHIFT_1: u32 = 30;
/// SplitMix64 avalanche shift 2.
const SPLITMIX64_SHIFT_2: u32 = 27;
/// SplitMix64 avalanche shift 3.
const SPLITMIX64_SHIFT_3: u32 = 31;
/// SplitMix64 avalanche multiplier 1 (Stafford Mix13).
const SPLITMIX64_MUL_1: u64 = 0xBF58_476D_1CE4_E5B9;
/// SplitMix64 avalanche multiplier 2 (Stafford Mix13).
const SPLITMIX64_MUL_2: u64 = 0x94D0_49BB_1331_11EB;

/// Deterministic 64-bit SplitMix64 (Stafford Mix13) avalanche mixer.
#[inline]
pub const fn mix64(mut x: u64) -> u64 {
    x ^= x >> SPLITMIX64_SHIFT_1;
    x = x.wrapping_mul(SPLITMIX64_MUL_1);
    x ^= x >> SPLITMIX64_SHIFT_2;
    x = x.wrapping_mul(SPLITMIX64_MUL_2);
    x ^ (x >> SPLITMIX64_SHIFT_3)
}

/// Physics-derived deterministic jitter/stagger window `[window_start_ms + edge_guard_ms,
/// window_end_ms - frame_toa_ms - edge_guard_ms]` that spreads sibling responders across
/// guarded `frame_toa_ms + inter_frame_guard_ms` sub-slots using a mixed `(node_id, salt)` hash.
///
/// ```
/// use miser::slot_jitter::SlotJitterWindow;
///
/// let w = SlotJitterWindow {
///     window_start_ms: 1_000,
///     window_end_ms: 1_300,
///     frame_toa_ms: 41,
///     edge_guard_ms: 5,
///     inter_frame_guard_ms: 5,
/// };
/// assert_eq!(w.guarded_slot_count(), 6);
/// let tx_at = w.select_tx_at_ms(42, 7).expect("window fits");
/// assert!(tx_at >= 1_005);
/// assert!(tx_at + 41 + 5 <= 1_300);
/// ```
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct SlotJitterWindow {
    pub window_start_ms: u64,
    pub window_end_ms: u64,
    pub frame_toa_ms: u64,
    pub edge_guard_ms: u64,
    pub inter_frame_guard_ms: u64,
}

impl SlotJitterWindow {
    /// Deterministic slot index in `0..total_slots` mixed from `(node_id, salt)`.
    /// Returns `0` when `total_slots` is zero.
    #[inline]
    pub const fn hash_slot_index(node_id: u32, salt: u64, total_slots: u64) -> u64 {
        if total_slots <= 1 {
            return 0;
        }
        let hash = mix64((node_id as u64) ^ salt.rotate_left(SLOT_JITTER_SALT_ROTATE_BITS));
        match slot_div_rem(hash, total_slots) {
            Some((_, remainder)) => remainder,
            None => 0,
        }
    }

    /// Single guarded slot step duration (`frame_toa_ms + inter_frame_guard_ms`).
    #[inline]
    pub const fn guarded_slot_step_ms(&self) -> u64 {
        self.frame_toa_ms.saturating_add(self.inter_frame_guard_ms)
    }

    /// Earliest legal TX start inside the window (`window_start_ms + edge_guard_ms`).
    #[inline]
    pub const fn earliest_start_ms(&self) -> u64 {
        self.window_start_ms.saturating_add(self.edge_guard_ms)
    }

    /// Latest legal TX start that still completes with trailing `edge_guard_ms` before
    /// `window_end_ms`. Returns `None` if the frame + edge guards cannot fit or overflow.
    #[inline]
    pub const fn latest_start_ms(&self) -> Option<u64> {
        let Some(earliest) = self.window_start_ms.checked_add(self.edge_guard_ms) else {
            return None;
        };
        let Some(needed) = self.frame_toa_ms.checked_add(self.edge_guard_ms) else {
            return None;
        };
        let Some(latest) = self.window_end_ms.checked_sub(needed) else {
            return None;
        };
        if latest < earliest {
            None
        } else {
            Some(latest)
        }
    }

    /// Usable start-time span in ms (`0` if exact single-frame fit or no fit).
    #[inline]
    pub const fn usable_span_ms(&self) -> u64 {
        match self.latest_start_ms() {
            Some(latest) => latest - self.earliest_start_ms(),
            None => 0,
        }
    }

    /// Number of non-overlapping guarded `frame_toa_ms + inter_frame_guard_ms` slots that fit.
    /// Returns `0` when the frame + edge guards cannot fit inside `[window_start_ms, window_end_ms]`.
    /// The count saturates at `u64::MAX` if every `u64` timestamp would be a slot.
    #[inline]
    pub const fn guarded_slot_count(&self) -> u64 {
        let Some(latest) = self.latest_start_ms() else {
            return 0;
        };
        let earliest = self.earliest_start_ms();
        Self::slot_count(latest - earliest, self.guarded_slot_step_ms())
    }

    const fn slot_count(span: u64, step: u64) -> u64 {
        match slot_div_rem(span, step) {
            Some((steps, _)) => steps.saturating_add(1),
            None => 1,
        }
    }

    /// Exact TX start timestamp for guarded slot `slot_idx` (`slot_idx < guarded_slot_count()`).
    #[inline]
    pub const fn slot_tx_at_ms(&self, slot_idx: u64) -> u64 {
        let step = self.guarded_slot_step_ms();
        self.earliest_start_ms()
            .saturating_add(slot_idx.saturating_mul(step))
    }

    /// Deterministically pick a legal TX timestamp inside `[earliest_start_ms, latest_start_ms]`
    /// mixed from `(node_id, salt)`. Returns `None` if the frame does not fit in the window.
    #[inline]
    pub const fn select_tx_at_ms(&self, node_id: u32, salt: u64) -> Option<u64> {
        let Some(latest) = self.latest_start_ms() else {
            return None;
        };
        let earliest = self.earliest_start_ms();
        let span = latest - earliest;
        let step = self.guarded_slot_step_ms();
        let count = Self::slot_count(span, step);
        if count > 1 {
            let idx = Self::hash_slot_index(node_id, salt, count);
            return Some(self.slot_tx_at_ms(idx));
        }
        let offset = if self.inter_frame_guard_ms > 0 && span >= self.inter_frame_guard_ms {
            let sub_slots = Self::slot_count(span, self.inter_frame_guard_ms);
            Self::hash_slot_index(node_id, salt, sub_slots)
                .saturating_mul(self.inter_frame_guard_ms)
        } else {
            Self::hash_slot_index(node_id, salt, span.saturating_add(1))
        };
        Some(earliest.saturating_add(offset))
    }
}

// Native division is available on 64-bit hosts. The restoring path avoids wide
// division libcalls on MCUs while preserving the same quotient and remainder.
#[inline]
const fn slot_div_rem(numer: u64, denom: u64) -> Option<(u64, u64)> {
    #[cfg(target_pointer_width = "64")]
    {
        match numer.checked_div(denom) {
            Some(quotient) => Some((quotient, numer % denom)),
            None => None,
        }
    }
    #[cfg(not(target_pointer_width = "64"))]
    {
        crate::math::div_rem_u64(numer, denom)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn tight_window_fails_closed() {
        let w = SlotJitterWindow {
            window_start_ms: 100,
            window_end_ms: 150,
            frame_toa_ms: 41,
            edge_guard_ms: 5,
            inter_frame_guard_ms: 5,
        };
        // Needs 41 + 2*5 = 51 ms, only 50 ms available.
        assert_eq!(w.latest_start_ms(), None);
        assert_eq!(w.guarded_slot_count(), 0);
        assert_eq!(w.select_tx_at_ms(1, 0), None);
    }

    #[test]
    fn exact_single_slot_fit_returns_earliest() {
        let w = SlotJitterWindow {
            window_start_ms: 100,
            window_end_ms: 151,
            frame_toa_ms: 41,
            edge_guard_ms: 5,
            inter_frame_guard_ms: 5,
        };
        assert_eq!(w.earliest_start_ms(), 105);
        assert_eq!(w.latest_start_ms(), Some(105));
        assert_eq!(w.guarded_slot_count(), 1);
        assert_eq!(w.select_tx_at_ms(99, 123), Some(105));
    }

    #[test]
    fn multi_slot_slots_are_disjoint_and_in_bounds() {
        let w = SlotJitterWindow {
            window_start_ms: 1_000,
            window_end_ms: 1_300,
            frame_toa_ms: 41,
            edge_guard_ms: 5,
            inter_frame_guard_ms: 5,
        };
        let count = w.guarded_slot_count();
        assert_eq!(count, 6);
        for i in 0..count {
            let t = w.slot_tx_at_ms(i);
            assert!(t >= 1_005);
            assert!(t + 41 + 5 <= 1_300);
            if i + 1 < count {
                assert_eq!(w.slot_tx_at_ms(i + 1) - t, 46);
            }
        }
    }

    #[test]
    fn full_range_with_unit_step_saturates_slot_count() {
        let w = SlotJitterWindow {
            window_start_ms: 0,
            window_end_ms: u64::MAX,
            frame_toa_ms: 0,
            edge_guard_ms: 0,
            inter_frame_guard_ms: 1,
        };
        assert_eq!(w.guarded_slot_count(), u64::MAX);
        assert_eq!(w.slot_tx_at_ms(u64::MAX - 1), u64::MAX - 1);
        assert_eq!(w.select_tx_at_ms(42, 7), Some(0x611ecfa3db1c0f97));
    }

    #[test]
    fn overflow_window_fails_closed() {
        let w = SlotJitterWindow {
            window_start_ms: u64::MAX - 2,
            window_end_ms: u64::MAX,
            frame_toa_ms: 10,
            edge_guard_ms: 5,
            inter_frame_guard_ms: 5,
        };
        assert_eq!(w.latest_start_ms(), None);
        assert_eq!(w.select_tx_at_ms(1, 2), None);
    }
}
