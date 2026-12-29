//! Calibrated RC oscillator drift estimator (2-bit packed rolling epochs), staged guard
//! tracker, pairwise drift-overlap math, retained multi-miss deep-sleep slot advance,
//! and bounded clock-tier phase pull (`HYP-11`).

use core::num::NonZeroU32;

pub use crate::clocks::ClockQualityTier;
use crate::handoff::{Clock, Elapsed};
use crate::math::{
    checked_mul_div_ceil_u64_by_u32, div_ceil_bounded_u16_by_u32, div_ceil_u64, div_floor_u64,
    div_rem_u64, mul_div_floor_u64_by_u32, mul_ppm_ceil_u64, PPM_SCALE,
};
use crate::retention::{RetentionError, RtcBlockTag, RtcRetentionSlot, RtcStorable};

const EPOCH: u16 = 8192;
const WIDTH: u32 = 2000;
const LAST: usize = 31;
const MAX_IN_RANGE_PPM: u32 = (LAST as u32 - 1) * WIDTH;
pub const RC_CALIBRATED_FLOOR_PPM: u32 = 5_000;
pub const RC_STOCK_FALLBACK_PPM: u32 = 70_000;
const QUIET: u8 = 32;

pub const DEFAULT_OBSERVE_MAX_GAP_MS: u32 = 65_000;
pub const CALIBRATED_GUARD_REFRESH_US: u64 = 25_000_000;
pub const CALIBRATED_GUARD_HARD_EXPIRY_US: u64 = 35_000_000;
pub const CALIBRATED_GUARD_RETRY_US: u64 = 2_000_000;
pub const RTC_MARGIN_PAYLOAD_WORDS: usize = 19;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Coverage {
    P99,
    P999,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Confidence {
    C95,
    C99,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct RtcPolicy {
    pub coverage: Coverage,
    pub confidence: Confidence,
}

impl RtcPolicy {
    pub const fn thresholds(self) -> [u16; 2] {
        match (self.coverage, self.confidence) {
            (Coverage::P99, Confidence::C95) => [299, 473],
            (Coverage::P99, Confidence::C99) => [459, 662],
            (Coverage::P999, Confidence::C95) => [2995, 4742],
            (Coverage::P999, Confidence::C99) => [4603, 6636],
        }
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
struct Epoch {
    /// 32 × 2-bit saturating bin counts (`0..=3` per bin, 8 B total).
    bins: u64,
    count: u16,
    sum: i32,
    squares: u64,
}

impl Epoch {
    const fn empty() -> Self {
        Self {
            bins: 0,
            count: 0,
            sum: 0,
            squares: 0,
        }
    }

    #[inline]
    const fn bin_get(&self, i: usize) -> u8 {
        ((self.bins >> (i * 2)) & 0b11) as u8
    }

    #[inline]
    fn bin_inc(&mut self, i: usize) {
        let shift = i * 2;
        let cur = (self.bins >> shift) & 0b11;
        if cur < 3 {
            self.bins = (self.bins & !(0b11u64 << shift)) | ((cur + 1) << shift);
        }
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
struct FastEnvelope {
    recent: [u16; 8],
    next: u8,
    ppm: u32,
}

impl FastEnvelope {
    const fn empty() -> Self {
        Self {
            recent: [0; 8],
            next: 0,
            ppm: 0,
        }
    }

    fn push(&mut self, magnitude: u16) {
        self.recent[usize::from(self.next)] = magnitude;
        self.next = (self.next + 1) & 7;
        let mut peak = 0u32;
        let mut i = 0;
        while i < self.recent.len() {
            let v = u32::from(self.recent[i]);
            if v > peak {
                peak = v;
            }
            i += 1;
        }
        let target = (2 * peak + WIDTH).clamp(RC_CALIBRATED_FLOOR_PPM, RC_STOCK_FALLBACK_PPM);
        self.ppm = target.max(self.ppm.saturating_sub(5_000));
    }
}

/// Compute `ceil(|new - old| * 1_000_000 / old)` when it fits in `0..=MAX_IN_RANGE_PPM`
/// (`60_000`), or `None` when the drift falls in the overflow bin (`bin == LAST`).
///
/// Delegates to [`crate::math::div_ceil_bounded_u16_by_u32`] so 32-bit targets never emit
/// `__aeabi_uldivmod` / `__udivdi3`.
fn drift_ppm_ceil(old: u32, new: u32) -> Option<u16> {
    debug_assert!(old > 0);
    let diff = old.abs_diff(new);
    let target = u64::from(diff) * u64::from(PPM_SCALE);
    div_ceil_bounded_u16_by_u32(target, old, MAX_IN_RANGE_PPM as u16)
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct RtcEstimate {
    pub fast_ppm: Option<u32>,
    pub samples: u16,
    pub signed_sum_ppm: i64,
    pub sum_squares_ppm2: u64,
    pub margin_ppm: Option<u32>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct RtcMarginEstimator {
    policy: RtcPolicy,
    fast: FastEnvelope,
    current: Epoch,
    previous: Epoch,
    margin: u32,
    quiet: u8,
    previous_period: u32,
    previous_ms: u32,
}

impl RtcMarginEstimator {
    pub const fn new(policy: RtcPolicy) -> Self {
        Self {
            policy,
            fast: FastEnvelope::empty(),
            current: Epoch::empty(),
            previous: Epoch::empty(),
            margin: RC_STOCK_FALLBACK_PPM,
            quiet: 0,
            previous_period: 0,
            previous_ms: 0,
        }
    }

    pub fn reset(&mut self) {
        *self = Self::new(self.policy);
    }

    pub fn observe_at(&mut self, now_ms: u32, old: u32, new: u32, max_gap_ms: u32) -> RtcEstimate {
        if self.previous_period != 0
            && (self.previous_period != old
                || !(1..=max_gap_ms).contains(&now_ms.wrapping_sub(self.previous_ms)))
        {
            self.reset();
        }
        self.previous_ms = now_ms;
        self.previous_period = new;
        self.observe(old, new)
    }

    pub fn observe(&mut self, old: u32, new: u32) -> RtcEstimate {
        if old == 0 || new == 0 {
            self.reset();
            return self.estimate();
        }
        let Some(magnitude) = drift_ppm_ceil(old, new) else {
            self.reset();
            self.current.bin_inc(LAST);
            return self.estimate();
        };
        let mag_u32 = u32::from(magnitude);
        let bin = mag_u32.div_ceil(WIDTH) as usize;
        if self.current.count == EPOCH {
            self.previous = self.current;
            self.current = Epoch::empty();
        }
        self.fast.push(magnitude);
        let epoch = &mut self.current;
        epoch.bin_inc(bin);
        epoch.count += 1;
        epoch.sum += if new < old {
            -(mag_u32 as i32)
        } else {
            mag_u32 as i32
        };
        epoch.squares += u64::from(mag_u32 * mag_u32);

        let n = epoch.count + self.previous.count;
        let [first, second] = self.policy.thresholds();
        if n >= first {
            let mut skip = u16::from(n >= second);
            let mut rank = LAST;
            let mut idx = LAST;
            while idx > 0 {
                idx -= 1;
                let count = u16::from(epoch.bin_get(idx)) + u16::from(self.previous.bin_get(idx));
                if count > skip {
                    rank = idx;
                    break;
                }
                skip -= count;
            }
            let target = ((rank.max(bin) as u32 + 1) * WIDTH).max(RC_CALIBRATED_FLOOR_PPM);
            if target >= self.margin {
                self.margin = target;
                self.quiet = 0;
            } else {
                self.quiet += 1;
                if self.quiet == QUIET {
                    self.margin = target.max(self.margin - WIDTH);
                    self.quiet = 0;
                }
            }
        }
        self.estimate()
    }

    pub const fn estimate(&self) -> RtcEstimate {
        let samples = self.current.count + self.previous.count;
        RtcEstimate {
            fast_ppm: if samples >= 4 && self.fast.ppm < RC_STOCK_FALLBACK_PPM {
                Some(self.fast.ppm)
            } else {
                None
            },
            samples,
            signed_sum_ppm: (self.current.sum as i64) + (self.previous.sum as i64),
            sum_squares_ppm2: self.current.squares.saturating_add(self.previous.squares),
            margin_ppm: if self.margin < RC_STOCK_FALLBACK_PPM {
                Some(self.margin)
            } else {
                None
            },
        }
    }

    pub const fn effective_ppm(&self) -> u32 {
        let est = self.estimate();
        if let Some(m) = est.margin_ppm {
            m
        } else if let Some(f) = est.fast_ppm {
            f
        } else {
            RC_STOCK_FALLBACK_PPM
        }
    }

    pub const fn policy(&self) -> RtcPolicy {
        self.policy
    }

    /// Return word `idx` (`0..RTC_MARGIN_PAYLOAD_WORDS`) of the packed retention payload
    /// without allocating a `[u32; 19]` stack buffer.
    pub fn retention_payload_word(&self, idx: usize) -> u32 {
        match idx {
            0 => {
                let fast_next = self.fast.next & 0x07;
                u32::from(encode_policy_bits(self.policy))
                    | (u32::from(self.quiet) << 8)
                    | (u32::from(fast_next) << 16)
            }
            1 => self.margin,
            2 => self.fast.ppm,
            3..=6 => {
                let pair = idx - 3;
                let lo = u32::from(self.fast.recent[pair * 2]);
                let hi = u32::from(self.fast.recent[pair * 2 + 1]);
                lo | (hi << 16)
            }
            7..=12 => epoch_word(&self.current, idx - 7),
            13..=18 => epoch_word(&self.previous, idx - 13),
            _ => 0,
        }
    }

    /// Decode a retention payload by streaming words `0..RTC_MARGIN_PAYLOAD_WORDS` via `read_word`.
    pub fn decode_retention_words(read_word: impl Fn(usize) -> u32) -> Option<Self> {
        let meta = read_word(0);
        let policy_bits = (meta & 0xFF) as u8;
        let quiet = ((meta >> 8) & 0xFF) as u8;
        let fast_next = ((meta >> 16) & 0xFF) as u8;
        if (meta >> 24) != 0 || fast_next >= 8 {
            return None;
        }
        let policy = decode_policy_bits(policy_bits)?;
        let margin = read_word(1);
        let fast_ppm = read_word(2);
        if margin > RC_STOCK_FALLBACK_PPM || fast_ppm > RC_STOCK_FALLBACK_PPM {
            return None;
        }

        let mut recent = [0u16; 8];
        let mut r = 0usize;
        while r < 4 {
            let w = read_word(3 + r);
            recent[r * 2] = (w & 0xFFFF) as u16;
            recent[r * 2 + 1] = (w >> 16) as u16;
            r += 1;
        }
        let current = read_epoch_streaming(&read_word, 7)?;
        let previous = read_epoch_streaming(&read_word, 13)?;

        Some(Self {
            policy,
            fast: FastEnvelope {
                recent,
                next: fast_next,
                ppm: fast_ppm,
            },
            current,
            previous,
            margin,
            quiet,
            previous_period: 0,
            previous_ms: 0,
        })
    }

    pub fn encode_retention_payload(&self) -> [u32; RTC_MARGIN_PAYLOAD_WORDS] {
        let mut payload = [0u32; RTC_MARGIN_PAYLOAD_WORDS];
        let mut i = 0usize;
        while i < RTC_MARGIN_PAYLOAD_WORDS {
            payload[i] = self.retention_payload_word(i);
            i += 1;
        }
        payload
    }

    pub fn decode_retention_payload(
        payload: &[u32; RTC_MARGIN_PAYLOAD_WORDS],
        expected_policy: RtcPolicy,
    ) -> Option<Self> {
        let est = Self::decode_retention_words(|i| payload[i])?;
        if est.policy != expected_policy {
            return None;
        }
        Some(est)
    }
}

const fn encode_policy_bits(policy: RtcPolicy) -> u8 {
    let cov = match policy.coverage {
        Coverage::P99 => 0u8,
        Coverage::P999 => 1u8,
    };
    let conf = match policy.confidence {
        Confidence::C95 => 0u8,
        Confidence::C99 => 1u8,
    };
    cov | (conf << 1)
}

const fn decode_policy_bits(bits: u8) -> Option<RtcPolicy> {
    if bits > 3 {
        return None;
    }
    let coverage = if (bits & 1) == 0 {
        Coverage::P99
    } else {
        Coverage::P999
    };
    let confidence = if (bits & 2) == 0 {
        Confidence::C95
    } else {
        Confidence::C99
    };
    Some(RtcPolicy {
        coverage,
        confidence,
    })
}

const fn epoch_word(epoch: &Epoch, offset: usize) -> u32 {
    match offset {
        0 => epoch.bins as u32,
        1 => (epoch.bins >> 32) as u32,
        2 => epoch.count as u32,
        3 => epoch.sum as u32,
        4 => epoch.squares as u32,
        5 => (epoch.squares >> 32) as u32,
        _ => 0,
    }
}

fn read_epoch_streaming(read_word: &impl Fn(usize) -> u32, base: usize) -> Option<Epoch> {
    let bins = u64::from(read_word(base)) | (u64::from(read_word(base + 1)) << 32);
    let count_word = read_word(base + 2);
    if count_word > u32::from(EPOCH) {
        return None;
    }
    let count = count_word as u16;
    let mut non_overflow_sum: u32 = 0;
    let mut i = 0usize;
    while i < LAST {
        non_overflow_sum += ((bins >> (i * 2)) & 0b11) as u32;
        i += 1;
    }
    if non_overflow_sum > u32::from(count) {
        return None;
    }
    let sum = read_word(base + 3) as i32;
    let squares = u64::from(read_word(base + 4)) | (u64::from(read_word(base + 5)) << 32);
    let max_mag = (LAST as u32) * WIDTH;
    let max_sum = u32::from(count) * max_mag;
    let max_squares = u64::from(count) * u64::from(max_mag * max_mag);
    if sum.unsigned_abs() > max_sum || squares > max_squares {
        return None;
    }
    Some(Epoch {
        bins,
        count,
        sum,
        squares,
    })
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct CalibratedGuardState {
    installed_at_us: Option<u64>,
    pending_requested_us: Option<u64>,
    pending_generation: Option<u32>,
    idle_enabled: bool,
}

impl CalibratedGuardState {
    pub const fn new() -> Self {
        Self {
            installed_at_us: None,
            pending_requested_us: None,
            pending_generation: None,
            idle_enabled: false,
        }
    }

    pub fn record_staged(&mut self, now_us: u64, current_generation: u32) {
        self.pending_requested_us = Some(now_us);
        self.pending_generation = Some(current_generation);
    }

    pub fn sync(&mut self, now_us: u64, current_generation: u32, idle_guard: bool) -> Option<u64> {
        if !idle_guard {
            *self = Self::new();
            return None;
        }
        self.idle_enabled = true;
        if let Some(pending_gen) = self.pending_generation {
            if pending_gen != current_generation {
                self.installed_at_us = self.pending_requested_us;
                self.pending_generation = None;
                self.pending_requested_us = None;
            }
        }
        let installed_at = self.installed_at_us?;
        let elapsed = now_us.saturating_sub(installed_at);
        if elapsed >= CALIBRATED_GUARD_HARD_EXPIRY_US {
            self.installed_at_us = None;
            return None;
        }
        Some(CALIBRATED_GUARD_HARD_EXPIRY_US - elapsed)
    }

    pub fn is_measurement_due(&self, now_us: u64) -> bool {
        if !self.idle_enabled {
            return false;
        }
        if let Some(pending_req) = self.pending_requested_us {
            return now_us.saturating_sub(pending_req) >= CALIBRATED_GUARD_RETRY_US;
        }
        match self.installed_at_us {
            None => true,
            Some(installed_at) => {
                now_us.saturating_sub(installed_at) >= CALIBRATED_GUARD_REFRESH_US
            }
        }
    }

    pub fn needs_refresh(&self, now_us: u64) -> bool {
        self.is_measurement_due(now_us)
    }
}

/// Number of `u32` payload words in [`RetainedSlotSchedule`].
pub const RTC_SLOT_SCHEDULE_PAYLOAD_WORDS: usize = 18;
/// Total `u32` words (header + payload + checksum) for [`RetainedSlotSchedule`] in RTC RAM.
pub const RTC_SLOT_SCHEDULE_RETENTION_WORDS: usize =
    RtcRetentionSlot::<RTC_SLOT_SCHEDULE_PAYLOAD_WORDS>::TOTAL_WORDS;
const SLOT_SCHEDULE_RETENTION_VERSION: u8 = 3;
/// Minimum elapsed reference interval (ms) required before updating `ppm_trim` so 1 ms
/// timestamp quantization stays bounded.
const MIN_FREQ_EST_DT_MS: u64 = 1_000;

/// Read-only snapshot of a [`RetainedSlotSchedule`]'s coupled frequency-reference state
/// for learning bounded integer `ppm_trim`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FreqRefState {
    None,
    Anchor {
        local_ms: u64,
        anchor_ms: u64,
    },
    HigherPeer {
        peer_id: NonZeroU32,
        peer_slot_ms: u64,
    },
}

/// Apply a signed frequency trim (`ppm_trim` in ppm) to a nominal duration in ms without
/// 64-bit hardware/libcall division.
#[inline]
pub const fn apply_ppm_trim_ms(nominal_ms: u64, ppm_trim: i32) -> Option<u64> {
    if ppm_trim == 0 || nominal_ms == 0 {
        return Some(nominal_ms);
    }
    let mag_ppm = ppm_trim.unsigned_abs();
    let Some(delta) = mul_div_floor_u64_by_u32(nominal_ms, mag_ppm, PPM_SCALE) else {
        return None;
    };
    if ppm_trim > 0 {
        nominal_ms.checked_add(delta)
    } else {
        Some(nominal_ms.saturating_sub(delta))
    }
}

/// Compute exact bounded signed ppm `clamp(sign * floor(err_abs * 1_000_000 / dt_true), ±max_ppm)`
/// over the full `u64` domain with zero 64-bit division libcalls, zero `u128`, and zero overflow.
///
/// Uses a 20-step overflow-free modular double-and-add on `PPM_SCALE` (`1_000_000 < 2^20`) when
/// `err_abs < dt_true`, maintaining `quot * dt_true + rem == err_abs * processed_bits` with
/// `0 <= rem < dt_true`.
#[inline]
pub(crate) const fn signed_ppm_clamped(
    err_abs: u64,
    positive: bool,
    dt_true: u64,
    max_ppm: u32,
) -> i32 {
    if dt_true == 0 || max_ppm == 0 || err_abs == 0 {
        return 0;
    }
    let max_i32 = max_ppm as i32;
    let clamped_cap = if max_ppm <= PPM_SCALE {
        max_ppm
    } else {
        PPM_SCALE
    };
    if err_abs >= dt_true {
        return if positive { max_i32 } else { -max_i32 };
    }
    if dt_true <= u32::MAX as u64 && err_abs <= (u32::MAX / PPM_SCALE) as u64 {
        let q = ((err_abs as u32) * PPM_SCALE) / (dt_true as u32);
        let mag = if q <= clamped_cap { q as i32 } else { max_i32 };
        return if positive { mag } else { -mag };
    }
    // Exact 20-step double-and-add for `floor(err_abs * PPM_SCALE / dt_true)` where `err_abs < dt_true`.
    // Invariant: `0 <= rem < dt_true` and `quot * dt_true + rem == err_abs * prefix(PPM_SCALE)`.
    let mut quot: u32 = 0;
    let mut rem: u64 = 0;
    let mut bit: u32 = 20;
    while bit > 0 {
        bit -= 1;
        quot <<= 1;
        let to_dt = dt_true - rem;
        if rem >= to_dt {
            rem -= to_dt;
            quot += 1;
        } else {
            rem += rem;
        }
        if ((PPM_SCALE >> bit) & 1) != 0 {
            let gap = dt_true - err_abs;
            if rem >= gap {
                rem -= gap;
                quot += 1;
            } else {
                rem += err_abs;
            }
        }
    }
    let mag = if quot <= clamped_cap {
        quot as i32
    } else {
        max_i32
    };
    if positive {
        mag
    } else {
        -mag
    }
}

/// Compute the pairwise half-width RX guard window in milliseconds:
/// `ceil(elapsed_ms * (local_ppm + peer_ppm) / 1_000_000) + jitter_floor_ms`.
///
/// Strictly integer-only, saturating on overflow, monotonic in all inputs, and emits zero
/// 64-bit division libcalls on 32-bit targets.
#[inline]
pub const fn pairwise_guard_ms(
    elapsed_ms: u64,
    local_ppm: u32,
    peer_ppm: u32,
    jitter_floor_ms: u32,
) -> u64 {
    let sum_ppm = local_ppm.saturating_add(peer_ppm);
    let drift_ms = mul_ppm_ceil_u64(elapsed_ms, sum_ppm);
    drift_ms.saturating_add(jitter_floor_ms as u64)
}

/// Exact maximum silence horizon (`elapsed_ms`) for which
/// `pairwise_guard_ms(elapsed_ms, local_ppm, peer_ppm, jitter_floor_ms) <= max_rx_guard_ms`.
///
/// Returns `0` if `jitter_floor_ms > max_rx_guard_ms`, and `u64::MAX` if `local_ppm + peer_ppm == 0`
/// (or if the horizon saturates `u64::MAX`). Zero 64-bit division libcalls.
#[inline]
pub const fn max_coasting_horizon_ms(
    local_ppm: u32,
    peer_ppm: u32,
    jitter_floor_ms: u32,
    max_rx_guard_ms: u64,
) -> u64 {
    let floor = jitter_floor_ms as u64;
    if floor > max_rx_guard_ms {
        return 0;
    }
    let budget_ms = max_rx_guard_ms - floor;
    let sum_ppm = local_ppm.saturating_add(peer_ppm);
    if sum_ppm == 0 {
        return u64::MAX;
    }
    match mul_div_floor_u64_by_u32(budget_ms, PPM_SCALE, sum_ppm) {
        Some(h) => h,
        None => u64::MAX,
    }
}

/// Provenance of a [`RetainedSlotSchedule`]'s phase reference.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum PhaseSource {
    /// Synchronized directly to an authoritative infrastructure anchor / gateway.
    AuthoritativeAnchor = 0,
    /// Coasting or trimmed from a peer sample (never promoted to authoritative time).
    PeerCoasting = 1,
}

impl PhaseSource {
    #[inline]
    pub const fn from_raw(raw: u8) -> Option<Self> {
        match raw {
            0 => Some(Self::AuthoritativeAnchor),
            1 => Some(Self::PeerCoasting),
            _ => None,
        }
    }
}

/// Fail-closed reason why a retained periodic schedule cannot advance to a usable RX slot.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ScheduleExpired {
    /// Schedule has invalid parameters (`period_ms == 0` or `clock_tier == ClockQualityTier::Unknown`).
    InvalidSchedule,
    /// Clock continuity was lost across reset (`Clock::Unknown`, epoch mismatch, or backward clock).
    ClockContinuityLost,
    /// Widened drift guard exceeds `max_guard_ms` battery cap (must fall back to discovery/resync).
    GuardBudgetExceeded,
    /// Advancing the schedule would overflow `u64` millisecond timestamps.
    TimestampOverflow,
}

/// First usable future periodic RX window computed by [`RetainedSlotSchedule::advance_missed_slots`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct NextWakeWindow {
    /// Number of periods advanced from `phase_ms`
    /// (`Some(expected_center_ms) == schedule.next_slot_ms(slots_advanced)`).
    pub slots_advanced: u64,
    /// Earliest RX listen open timestamp (`expected_center_ms - guard_ms`, guaranteed `>= now_ms`).
    pub open_rx_at_ms: u64,
    /// Expected slot center timestamp (`schedule.next_slot_ms(slots_advanced)`).
    pub expected_center_ms: u64,
    /// Latest RX listen close timestamp (`expected_center_ms + guard_ms`).
    pub close_rx_at_ms: u64,
    /// Half-width guard margin in ms (`<= max_guard_ms`).
    pub guard_ms: u64,
}

/// Outcome of [`RetainedSlotSchedule::resync_from_peer_sample`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PhasePullOutcome {
    /// Peer sample ignored (peer tier is `Unknown` or strictly lower than local tier, or local tier is `Unknown`).
    IgnoredLowerTier,
    /// Reconstructed peer slot timestamp underflowed (`rx_done_ms < frame_toa_ms + subslot_offset_ms`);
    /// schedule left unchanged.
    InvalidTimestamp,
    /// Reconstructed peer slot timestamp is stale (`< last_sync_ms` or `<= last_freq_ref_ms`);
    /// schedule left unchanged.
    StaleTimestamp,
    /// Applying the phase pull would overflow `u64` timestamps or require lifting a negative
    /// underflow by a non-exact fractional trimmed period (`(nominal * |trim|) % 1_000_000 != 0`),
    /// which would lose sub-millisecond phase continuity; schedule left unchanged.
    TimestampOverflow,
    /// Bounded phase correction applied; schedule is marked [`PhaseSource::PeerCoasting`].
    Applied {
        /// Signed phase adjustment applied in ms (`-max_step_ms..=max_step_ms`).
        applied_step_ms: i64,
        /// Uncompensated residual phase error in ms (`|target_step - applied_step_ms|`)
        /// retained in [`RetainedSlotSchedule::residual_phase_err_ms`] so subsequent RX guards
        /// never shrink below the clamped residual.
        residual_error_ms: u32,
        /// Always [`PhaseSource::PeerCoasting`].
        source: PhaseSource,
    },
}

/// Retained periodic wake/rendezvous schedule supporting multi-miss deep-sleep slot advance,
/// pairwise drift-widened RX guard windows, bounded clock-tier phase pulls, and bounded integer
/// frequency-trim learning (`HYP-11`).
///
/// Implements [`RtcStorable`] (`TAG = RtcBlockTag::SLOT_SCHEDULE`, `VERSION = 3`, `18` words,
/// zero stack scratch). All fields are private and coupled invariants (`period_ms != 0`,
/// `|ppm_trim| <= clock_tier.max_ppm()`, epoch/period/tier consistency of `freq_ref`) are
/// maintained across every mutator so `encode -> decode` always round-trips.
///
/// ```
/// use core::num::NonZeroU32;
/// use miser::clocks::ClockQualityTier;
/// use miser::rtc_margin::{PhaseSource, RetainedSlotSchedule};
///
/// let sched = RetainedSlotSchedule::new(
///     1,
///     1_000,
///     NonZeroU32::new(1_000).unwrap(),
///     1_000,
///     5_000,
///     5_000,
///     5,
///     ClockQualityTier::CalibratedRc,
///     PhaseSource::AuthoritativeAnchor,
/// );
/// assert_eq!(sched.epoch_id(), 1);
/// assert_eq!(sched.phase_ms(), 1_000);
/// assert_eq!(sched.period_ms(), 1_000);
/// assert_eq!(sched.last_sync_ms(), 1_000);
/// assert_eq!(sched.local_ppm(), 5_000);
/// assert_eq!(sched.peer_ppm(), 5_000);
/// assert_eq!(sched.jitter_floor_ms(), 5);
/// assert_eq!(sched.clock_tier(), ClockQualityTier::CalibratedRc);
/// assert_eq!(sched.phase_source(), PhaseSource::AuthoritativeAnchor);
/// assert_eq!(sched.residual_phase_err_ms(), 0);
/// assert_eq!(sched.ppm_trim(), 0);
/// ```
///
/// Private coupled fields cannot be mutated directly on a constructed schedule:
///
/// ```compile_fail
/// use core::num::NonZeroU32;
/// use miser::clocks::ClockQualityTier;
/// use miser::rtc_margin::{PhaseSource, RetainedSlotSchedule};
///
/// let mut sched = RetainedSlotSchedule::new(
///     1, 1_000, NonZeroU32::new(1_000).unwrap(), 1_000,
///     5_000, 5_000, 5, ClockQualityTier::CalibratedRc, PhaseSource::AuthoritativeAnchor,
/// );
/// sched.clock_tier = ClockQualityTier::Xtal32k;
/// ```
///
/// ```compile_fail
/// use core::num::NonZeroU32;
/// use miser::clocks::ClockQualityTier;
/// use miser::rtc_margin::{PhaseSource, RetainedSlotSchedule};
///
/// let mut sched = RetainedSlotSchedule::new(
///     1, 1_000, NonZeroU32::new(1_000).unwrap(), 1_000,
///     5_000, 5_000, 5, ClockQualityTier::CalibratedRc, PhaseSource::AuthoritativeAnchor,
/// );
/// sched.period_ms = NonZeroU32::new(500).unwrap();
/// ```
///
/// ```compile_fail
/// use core::num::NonZeroU32;
/// use miser::clocks::ClockQualityTier;
/// use miser::rtc_margin::{PhaseSource, RetainedSlotSchedule};
///
/// let mut sched = RetainedSlotSchedule::new(
///     1, 1_000, NonZeroU32::new(1_000).unwrap(), 1_000,
///     5_000, 5_000, 5, ClockQualityTier::CalibratedRc, PhaseSource::AuthoritativeAnchor,
/// );
/// sched.phase_ms = 2_000;
/// ```
///
/// ```compile_fail
/// use core::num::NonZeroU32;
/// use miser::clocks::ClockQualityTier;
/// use miser::rtc_margin::{PhaseSource, RetainedSlotSchedule};
///
/// let mut sched = RetainedSlotSchedule::new(
///     1, 1_000, NonZeroU32::new(1_000).unwrap(), 1_000,
///     5_000, 5_000, 5, ClockQualityTier::CalibratedRc, PhaseSource::AuthoritativeAnchor,
/// );
/// sched.ppm_trim = Some(999_999);
/// ```
///
/// ```compile_fail
/// use core::num::NonZeroU32;
/// use miser::clocks::ClockQualityTier;
/// use miser::rtc_margin::{PhaseSource, RetainedSlotSchedule};
///
/// let mut sched = RetainedSlotSchedule::new(
///     1, 1_000, NonZeroU32::new(1_000).unwrap(), 1_000,
///     5_000, 5_000, 5, ClockQualityTier::CalibratedRc, PhaseSource::AuthoritativeAnchor,
/// );
/// sched.residual_phase_err_ms = 0;
/// ```
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct RetainedSlotSchedule {
    epoch_id: u32,
    phase_ms: u64,
    period_ms: NonZeroU32,
    last_sync_ms: u64,
    local_ppm: u32,
    peer_ppm: u32,
    jitter_floor_ms: u32,
    clock_tier: ClockQualityTier,
    phase_source: PhaseSource,
    /// Uncompensated phase error in ms left over from a clamped peer phase pull (`0` on
    /// construction or authoritative anchor sync). Folded into all RX guard calculations.
    residual_phase_err_ms: u32,
    /// Learned signed frequency trim in ppm (`Some(-clock_tier.max_ppm()..=+clock_tier.max_ppm())`
    /// once locked, or `None` before the first valid frequency-difference sample).
    /// Positive means local clock runs fast relative to reference time.
    ppm_trim: Option<i32>,
    /// Coupled frequency-reference sample state (`None`, `Anchor`, or `HigherPeer`).
    freq_ref: FreqRefState,
    /// Monotonic local-clock watermark of the most recently accepted anchor or peer observation
    /// in the current epoch (rejects duplicate/out-of-order equal-tier, higher-tier, and anchor
    /// observations before any state mutation).
    last_obs_local_ms: Option<u64>,
}

impl RetainedSlotSchedule {
    /// Construct a fresh retained slot schedule with zero residual phase error and zero
    /// frequency trim.
    #[inline]
    #[allow(clippy::too_many_arguments)]
    pub const fn new(
        epoch_id: u32,
        phase_ms: u64,
        period_ms: NonZeroU32,
        last_sync_ms: u64,
        local_ppm: u32,
        peer_ppm: u32,
        jitter_floor_ms: u32,
        clock_tier: ClockQualityTier,
        phase_source: PhaseSource,
    ) -> Self {
        Self {
            epoch_id,
            phase_ms,
            period_ms,
            last_sync_ms,
            local_ppm,
            peer_ppm,
            jitter_floor_ms,
            clock_tier,
            phase_source,
            residual_phase_err_ms: 0,
            ppm_trim: None,
            freq_ref: FreqRefState::None,
            last_obs_local_ms: None,
        }
    }

    /// Monotonic clock epoch identifier.
    #[inline]
    pub const fn epoch_id(&self) -> u32 {
        self.epoch_id
    }

    /// Anchor slot timestamp in local monotonic milliseconds.
    #[inline]
    pub const fn phase_ms(&self) -> u64 {
        self.phase_ms
    }

    /// Nominal slot period in milliseconds (always non-zero).
    #[inline]
    pub const fn period_ms(&self) -> u32 {
        self.period_ms.get()
    }

    /// Nominal slot period as [`NonZeroU32`].
    #[inline]
    pub const fn period_nonzero(&self) -> NonZeroU32 {
        self.period_ms
    }

    /// Timestamp of the most recent authoritative anchor sync in local monotonic milliseconds.
    #[inline]
    pub const fn last_sync_ms(&self) -> u64 {
        self.last_sync_ms
    }

    /// Local oscillator worst-case drift bound in ppm.
    #[inline]
    pub const fn local_ppm(&self) -> u32 {
        self.local_ppm
    }

    /// Peer oscillator worst-case drift bound in ppm.
    #[inline]
    pub const fn peer_ppm(&self) -> u32 {
        self.peer_ppm
    }

    /// Fixed RX jitter floor in milliseconds.
    #[inline]
    pub const fn jitter_floor_ms(&self) -> u32 {
        self.jitter_floor_ms
    }

    /// Local clock quality tier.
    #[inline]
    pub const fn clock_tier(&self) -> ClockQualityTier {
        self.clock_tier
    }

    /// Provenance of the schedule's phase reference.
    #[inline]
    pub const fn phase_source(&self) -> PhaseSource {
        self.phase_source
    }

    /// Uncompensated residual phase error in ms from the most recent clamped peer phase pull.
    #[inline]
    pub const fn residual_phase_err_ms(&self) -> u32 {
        self.residual_phase_err_ms
    }

    /// Learned signed frequency trim in ppm (`-clock_tier.max_ppm()..=+clock_tier.max_ppm()`),
    /// or `0` before the first valid frequency-difference sample.
    #[inline]
    pub const fn ppm_trim(&self) -> i32 {
        match self.ppm_trim {
            Some(v) => v,
            None => 0,
        }
    }

    /// Learned signed frequency trim (`Some(ppm)` once trained, `None` before initial lock),
    /// distinguishing untrained `None` from an explicitly learned `Some(0)` ppm trim.
    #[inline]
    pub const fn ppm_trim_opt(&self) -> Option<i32> {
        self.ppm_trim
    }

    /// Read-only snapshot of the active frequency-reference state.
    #[inline]
    pub const fn freq_ref(&self) -> FreqRefState {
        self.freq_ref
    }

    /// Monotonic local-clock watermark of the most recent accepted anchor or peer observation
    /// in the current epoch, if any.
    #[inline]
    pub const fn last_obs_local_ms(&self) -> Option<u64> {
        self.last_obs_local_ms
    }

    /// Update the local clock tier and worst-case local ppm bound while preserving the
    /// `|ppm_trim| <= clock_tier.max_ppm()` invariant (`Unknown` clears `ppm_trim` & `freq_ref`).
    pub fn set_clock_tier(&mut self, clock_tier: ClockQualityTier, local_ppm: u32) {
        self.clock_tier = clock_tier;
        self.local_ppm = local_ppm;
        if !clock_tier.is_known() {
            self.ppm_trim = None;
            self.freq_ref = FreqRefState::None;
            return;
        }
        if let Some(trim) = self.ppm_trim {
            let max_ppm = clock_tier.max_ppm() as i32;
            self.ppm_trim = Some(trim.clamp(-max_ppm, max_ppm));
        }
    }

    /// Reconfigure the nominal slot period. Invalidates any `HigherPeer` frequency reference
    /// because period-multiple differentiation depends on `period_ms`.
    pub fn reconfigure_period(&mut self, period_ms: NonZeroU32) {
        if self.period_ms != period_ms {
            self.period_ms = period_ms;
            if matches!(self.freq_ref, FreqRefState::HigherPeer { .. }) {
                self.freq_ref = FreqRefState::None;
            }
        }
    }

    /// Update the monotonic clock epoch identifier. When the epoch changes, invalidates
    /// `freq_ref` and `last_obs_local_ms` so timestamps from different epochs are never compared.
    pub fn set_epoch_id(&mut self, epoch_id: u32) {
        if self.epoch_id != epoch_id {
            self.epoch_id = epoch_id;
            self.freq_ref = FreqRefState::None;
            self.last_obs_local_ms = None;
        }
    }

    /// Update pairwise drift bounds (`local_ppm`, `peer_ppm`, `jitter_floor_ms`).
    pub fn set_drift_bounds(&mut self, local_ppm: u32, peer_ppm: u32, jitter_floor_ms: u32) {
        self.local_ppm = local_ppm;
        self.peer_ppm = peer_ppm;
        self.jitter_floor_ms = jitter_floor_ms;
    }

    /// Active frequency trim applied to `CalibratedRc` slot predictions for `(tier, ppm_trim)`.
    #[inline]
    const fn effective_slot_ppm_trim_for(tier: ClockQualityTier, ppm_trim: Option<i32>) -> i32 {
        let Some(trim) = ppm_trim else {
            return 0;
        };
        if trim == 0 || !matches!(tier, ClockQualityTier::CalibratedRc) {
            return 0;
        }
        let max_ppm = tier.max_ppm() as i32;
        if trim > max_ppm {
            max_ppm
        } else if trim < -max_ppm {
            -max_ppm
        } else {
            trim
        }
    }

    /// Active frequency trim applied to `CalibratedRc` slot predictions, clamped to
    /// `±clock_tier.max_ppm()`. Returns `0` for non-`CalibratedRc` tiers.
    #[inline]
    const fn effective_slot_ppm_trim(&self) -> i32 {
        Self::effective_slot_ppm_trim_for(self.clock_tier, self.ppm_trim)
    }

    /// Predict the local monotonic timestamp of slot `slots_advanced` after `self.phase_ms`.
    ///
    /// For [`ClockQualityTier::CalibratedRc`] schedules, applies the bounded learned
    /// `self.ppm_trim` (clamped to `±clock_tier.max_ppm()`) so crystal-free RC boards
    /// compensate their oscillator skew during coasting.
    #[inline]
    pub const fn next_slot_ms(&self, slots_advanced: u64) -> Option<u64> {
        let Some(nominal_advance) = slots_advanced.checked_mul(self.period_ms.get() as u64) else {
            return None;
        };
        let trim = self.effective_slot_ppm_trim();
        let Some(effective_advance) = apply_ppm_trim_ms(nominal_advance, trim) else {
            return None;
        };
        self.phase_ms.checked_add(effective_advance)
    }

    /// Compute the next bounded `ppm_trim` value (3/4 EMA after initial lock) without mutating `self`.
    #[inline]
    const fn next_ppm_trim_value(
        current: Option<i32>,
        sample_ppm: i32,
        tier: ClockQualityTier,
    ) -> Option<i32> {
        let max_ppm = tier.max_ppm() as i32;
        if max_ppm == 0 {
            return None;
        }
        let clamped = if sample_ppm > max_ppm {
            max_ppm
        } else if sample_ppm < -max_ppm {
            -max_ppm
        } else {
            sample_ppm
        };
        let next = match current {
            None => clamped,
            Some(prev) => {
                let blended = (prev * 3 + clamped) / 4;
                if blended > max_ppm {
                    max_ppm
                } else if blended < -max_ppm {
                    -max_ppm
                } else {
                    blended
                }
            }
        };
        Some(next)
    }

    /// Record an authenticated authoritative anchor beacon timestamp pair
    /// `(local_rx_ms, anchor_ts_ms)` together with the authoritative slot lattice phase
    /// `slot_phase_ms` in the current clock epoch.
    ///
    /// - Rejects stale/backward timestamps (`local_rx_ms < self.last_sync_ms`, or non-increasing
    ///   anchor reference pair) with [`ScheduleExpired::ClockContinuityLost`] **before** mutating
    ///   any state.
    /// - Atomically updates `phase_ms = slot_phase_ms`, `last_sync_ms = local_rx_ms`,
    ///   `phase_source = PhaseSource::AuthoritativeAnchor`, and clears `residual_phase_err_ms = 0`.
    /// - When a prior anchor sample exists with `dt_anchor >= 1_000 ms`, learns the bounded
    ///   integer frequency trim (`ppm_trim`, clamped to `±clock_tier.max_ppm()`) with zero
    ///   64-bit division libcalls.
    pub fn observe_anchor_sync(
        &mut self,
        local_rx_ms: u64,
        anchor_ts_ms: u64,
        slot_phase_ms: u64,
    ) -> Result<i32, ScheduleExpired> {
        if local_rx_ms < self.last_sync_ms {
            return Err(ScheduleExpired::ClockContinuityLost);
        }
        if let Some(prev_obs) = self.last_obs_local_ms {
            if local_rx_ms <= prev_obs {
                return Err(ScheduleExpired::ClockContinuityLost);
            }
        }
        if let FreqRefState::Anchor {
            local_ms: prev_local,
            anchor_ms: prev_anchor,
        } = self.freq_ref
        {
            if local_rx_ms <= prev_local || anchor_ts_ms <= prev_anchor {
                return Err(ScheduleExpired::ClockContinuityLost);
            }
            if self.clock_tier.is_known() {
                let dt_local = local_rx_ms - prev_local;
                let dt_anchor = anchor_ts_ms - prev_anchor;
                if dt_anchor >= MIN_FREQ_EST_DT_MS {
                    let sample_ppm = signed_ppm_clamped(
                        dt_local.abs_diff(dt_anchor),
                        dt_local >= dt_anchor,
                        dt_anchor,
                        self.clock_tier.max_ppm(),
                    );
                    self.ppm_trim =
                        Self::next_ppm_trim_value(self.ppm_trim, sample_ppm, self.clock_tier);
                }
            }
        }

        self.phase_ms = slot_phase_ms;
        self.last_sync_ms = local_rx_ms;
        self.phase_source = PhaseSource::AuthoritativeAnchor;
        self.residual_phase_err_ms = 0;
        self.freq_ref = FreqRefState::Anchor {
            local_ms: local_rx_ms,
            anchor_ms: anchor_ts_ms,
        };
        self.last_obs_local_ms = Some(local_rx_ms);
        Ok(self.ppm_trim())
    }

    /// Re-anchor the schedule after a clock epoch discontinuity (e.g. cold boot or reset)
    /// while preserving any valid `ppm_trim` clamped to the new `clock_tier`.
    pub fn reanchor_epoch(
        &mut self,
        new_epoch_id: u32,
        local_rx_ms: u64,
        anchor_ts_ms: u64,
        slot_phase_ms: u64,
        clock_tier: ClockQualityTier,
        local_ppm: u32,
    ) {
        self.set_clock_tier(clock_tier, local_ppm);
        self.epoch_id = new_epoch_id;
        self.phase_ms = slot_phase_ms;
        self.last_sync_ms = local_rx_ms;
        self.phase_source = PhaseSource::AuthoritativeAnchor;
        self.residual_phase_err_ms = 0;
        self.freq_ref = FreqRefState::Anchor {
            local_ms: local_rx_ms,
            anchor_ms: anchor_ts_ms,
        };
        self.last_obs_local_ms = Some(local_rx_ms);
    }

    /// Half-width RX guard window in ms for `elapsed_ms` since `last_sync_ms`:
    /// `pairwise_guard_ms(elapsed_ms, local_ppm, peer_ppm, jitter_floor_ms) + residual_phase_err_ms`.
    #[inline]
    pub const fn guard_ms_at(&self, elapsed_ms: u64) -> u64 {
        pairwise_guard_ms(
            elapsed_ms,
            self.local_ppm,
            self.peer_ppm,
            self.jitter_floor_ms,
        )
        .saturating_add(self.residual_phase_err_ms as u64)
    }

    /// Exact maximum silence horizon (`ms`) before this schedule's guard exceeds `max_guard_ms`.
    #[inline]
    pub const fn max_coasting_horizon_ms(&self, max_guard_ms: u64) -> u64 {
        let Some(rem_budget) = max_guard_ms.checked_sub(self.residual_phase_err_ms as u64) else {
            return 0;
        };
        max_coasting_horizon_ms(
            self.local_ppm,
            self.peer_ppm,
            self.jitter_floor_ms,
            rem_budget,
        )
    }

    /// Advance across `0` or more missed periods to the **first usable future slot** at or after
    /// `now_ms` whose widened `[center - guard, center + guard]` window has not already started
    /// (`open_rx_at_ms >= now_ms`) and satisfies `guard <= max_guard_ms`.
    ///
    /// Every branch routes through [`Self::first_slot_at_or_after`] so
    /// `Some(win.expected_center_ms) == self.next_slot_ms(win.slots_advanced)` always holds,
    /// including degenerate `sum_ppm >= PPM_SCALE` schedules with an active `ppm_trim`.
    /// Fails closed with [`ScheduleExpired`] on invalid schedule parameters, backward clock,
    /// drift exceeding `max_guard_ms`, or `u64` timestamp overflow.
    pub fn advance_missed_slots(
        &self,
        now_ms: u64,
        max_guard_ms: u64,
    ) -> Result<NextWakeWindow, ScheduleExpired> {
        if !self.clock_tier.is_known() {
            return Err(ScheduleExpired::InvalidSchedule);
        }
        if now_ms < self.last_sync_ms {
            return Err(ScheduleExpired::ClockContinuityLost);
        }

        let sum_ppm = self.local_ppm.saturating_add(self.peer_ppm);
        let elapsed_now = now_ms - self.last_sync_ms;
        let base_floor = u64::from(self.jitter_floor_ms) + u64::from(self.residual_phase_err_ms);

        if sum_ppm >= PPM_SCALE {
            if elapsed_now > 0 || base_floor > 0 {
                return Err(ScheduleExpired::GuardBudgetExceeded);
            }
            if sum_ppm > PPM_SCALE {
                // Only `center == last_sync_ms` (`E == 0`) satisfies `center - guard >= now_ms`.
                if self.phase_ms > self.last_sync_ms {
                    return Err(ScheduleExpired::GuardBudgetExceeded);
                }
                let (k, center) = self.first_slot_at_or_after(self.last_sync_ms)?;
                if center != self.last_sync_ms {
                    return Err(ScheduleExpired::GuardBudgetExceeded);
                }
                return Ok(NextWakeWindow {
                    slots_advanced: k,
                    open_rx_at_ms: center,
                    expected_center_ms: center,
                    close_rx_at_ms: center,
                    guard_ms: 0,
                });
            }
            // `sum_ppm == PPM_SCALE`, `now_ms == last_sync_ms`, `base_floor == 0`:
            // every `center >= last_sync_ms` has `guard == center - last_sync_ms` and `open == now_ms`.
            let (k, center) = self.first_slot_at_or_after(self.last_sync_ms)?;
            let guard = center - self.last_sync_ms;
            if guard > max_guard_ms {
                return Err(ScheduleExpired::GuardBudgetExceeded);
            }
            let close_rx_at_ms = center
                .checked_add(guard)
                .ok_or(ScheduleExpired::TimestampOverflow)?;
            return Ok(NextWakeWindow {
                slots_advanced: k,
                open_rx_at_ms: self.last_sync_ms,
                expected_center_ms: center,
                close_rx_at_ms,
                guard_ms: guard,
            });
        }

        // Exact O(1) bound for `sum_ppm < PPM_SCALE`:
        // `center - guard(center) >= now_ms` iff `E >= ceil((elapsed_now + base_floor) * M / (M - S))`.
        let target = elapsed_now
            .checked_add(base_floor)
            .ok_or(ScheduleExpired::TimestampOverflow)?;
        let e_min = checked_mul_div_ceil_u64_by_u32(target, PPM_SCALE, PPM_SCALE - sum_ppm)
            .ok_or(ScheduleExpired::TimestampOverflow)?;
        let min_center = self
            .last_sync_ms
            .checked_add(e_min)
            .ok_or(ScheduleExpired::TimestampOverflow)?;

        let (k, center) = self.first_slot_at_or_after(min_center)?;
        let guard = self.guard_ms_at(center - self.last_sync_ms);
        if guard > max_guard_ms {
            return Err(ScheduleExpired::GuardBudgetExceeded);
        }
        let open_rx_at_ms = center - guard;
        let close_rx_at_ms = center
            .checked_add(guard)
            .ok_or(ScheduleExpired::TimestampOverflow)?;
        Ok(NextWakeWindow {
            slots_advanced: k,
            open_rx_at_ms,
            expected_center_ms: center,
            close_rx_at_ms,
            guard_ms: guard,
        })
    }

    /// Find the exact smallest `k >= 0` such that `self.next_slot_ms(k) >= min_center`.
    fn first_slot_at_or_after(&self, min_center: u64) -> Result<(u64, u64), ScheduleExpired> {
        if self.phase_ms >= min_center {
            return Ok((0, self.phase_ms));
        }
        let period = u64::from(self.period_ms.get());
        let trim = self.effective_slot_ppm_trim();
        if trim == 0 {
            let k = div_ceil_u64(min_center - self.phase_ms, period)
                .ok_or(ScheduleExpired::InvalidSchedule)?;
            let center = self
                .next_slot_ms(k)
                .ok_or(ScheduleExpired::TimestampOverflow)?;
            return Ok((k, center));
        }
        self.find_trimmed_slot_at_or_after(min_center, period, trim)
    }

    /// Find the exact smallest `k >= 0` such that `self.next_slot_ms(k) >= min_center`
    /// when `CalibratedRc` has a non-zero bounded `trim` (`|trim| <= 5_000 ppm`).
    fn find_trimmed_slot_at_or_after(
        &self,
        min_center: u64,
        period: u64,
        trim: i32,
    ) -> Result<(u64, u64), ScheduleExpired> {
        let needed = min_center - self.phase_ms;
        let eff_scale = (PPM_SCALE as i32 + trim) as u32;
        let nom_est = mul_div_floor_u64_by_u32(needed, PPM_SCALE, eff_scale)
            .ok_or(ScheduleExpired::TimestampOverflow)?;
        let mut k = div_floor_u64(nom_est, period).ok_or(ScheduleExpired::InvalidSchedule)?;
        let mut center = self
            .next_slot_ms(k)
            .ok_or(ScheduleExpired::TimestampOverflow)?;
        if center < min_center {
            for _ in 0..2 {
                k = k.checked_add(1).ok_or(ScheduleExpired::TimestampOverflow)?;
                center = self
                    .next_slot_ms(k)
                    .ok_or(ScheduleExpired::TimestampOverflow)?;
                if center >= min_center {
                    break;
                }
            }
        } else {
            for _ in 0..2 {
                if k == 0 {
                    break;
                }
                if let Some(prev_c) = self.next_slot_ms(k - 1) {
                    if prev_c >= min_center {
                        k -= 1;
                        center = prev_c;
                        continue;
                    }
                }
                break;
            }
        }
        if center < min_center {
            return Err(ScheduleExpired::TimestampOverflow);
        }
        Ok((k, center))
    }

    /// Compute the signed phase error (`peer_slot_ms - predicted_center_ms`) and the nearest
    /// predicted slot center on the active trimmed lattice.
    ///
    /// Returns `None` if computing the nearest trimmed slot center overflows `u64`.
    fn nearest_slot_innovation(&self, peer_slot_ms: u64) -> Option<(i64, Option<u64>)> {
        let p = u64::from(self.period_ms.get());
        let trim = self.effective_slot_ppm_trim();
        let offset = peer_slot_ms.abs_diff(self.phase_ms);
        let (d_lo, d_hi) = if trim == 0 {
            let (k_lo, rem) = div_rem_u64(offset, p)?;
            let d_lo = k_lo.checked_mul(p)?;
            let d_hi = d_lo.checked_add(p)?;
            debug_assert_eq!(offset - d_lo, rem);
            (d_lo, d_hi)
        } else {
            let eff_scale = (PPM_SCALE as i32 + trim) as u32;
            let nom_est = mul_div_floor_u64_by_u32(offset, PPM_SCALE, eff_scale)?;
            let mut k_lo = div_floor_u64(nom_est, p)?;
            let mut d_lo = apply_ppm_trim_ms(k_lo.checked_mul(p)?, trim)?;
            for _ in 0..2 {
                if d_lo <= offset || k_lo == 0 {
                    break;
                }
                k_lo -= 1;
                d_lo = apply_ppm_trim_ms(k_lo.checked_mul(p)?, trim)?;
            }
            let mut k_hi = k_lo.checked_add(1)?;
            let mut d_hi = apply_ppm_trim_ms(k_hi.checked_mul(p)?, trim)?;
            for _ in 0..2 {
                if d_hi > offset {
                    break;
                }
                k_lo = k_hi;
                d_lo = d_hi;
                k_hi = k_lo.checked_add(1)?;
                d_hi = apply_ppm_trim_ms(k_hi.checked_mul(p)?, trim)?;
            }
            (d_lo, d_hi)
        };

        let err_lo = offset - d_lo;
        let err_hi = d_hi - offset;
        if peer_slot_ms >= self.phase_ms {
            if err_lo <= err_hi {
                Some((i64::try_from(err_lo).ok()?, Some(self.phase_ms + d_lo)))
            } else {
                let err_neg = i64::try_from(err_hi).ok()?.checked_neg()?;
                Some((err_neg, self.phase_ms.checked_add(d_hi)))
            }
        } else if err_lo <= err_hi {
            let err_neg = i64::try_from(err_lo).ok()?.checked_neg()?;
            Some((err_neg, Some(self.phase_ms - d_lo)))
        } else {
            Some((i64::try_from(err_hi).ok()?, self.phase_ms.checked_sub(d_hi)))
        }
    }

    /// Checked trimmed-lattice-preserving phase shift by `step` ms.
    ///
    /// When `step < 0` and `base < |step|`, lifts forward by the minimal number of **exact
    /// integer trimmed periods** (`apply_ppm_trim_ms(periods * period, trim)`) so every future
    /// trimmed slot center stays bit-exact on the active trimmed lattice. Fails closed (`None`)
    /// on `u64` overflow or when `trim != 0` would discard a fractional sub-millisecond remainder
    /// (`(periods * period * |trim|) % 1_000_000 != 0`).
    #[inline]
    fn checked_shift_phase_ms(base: u64, step: i64, period: u64, trim: i32) -> Option<u64> {
        if step >= 0 {
            return base.checked_add(step as u64);
        }
        let sub = step.unsigned_abs();
        if base >= sub {
            return Some(base - sub);
        }
        let deficit = sub - base;
        let eff_period = apply_ppm_trim_ms(period, trim)?;
        if eff_period == 0 {
            return None;
        }
        let mut periods = div_ceil_u64(deficit, eff_period)?;
        let mut nominal = periods.checked_mul(period)?;
        let mut lift = apply_ppm_trim_ms(nominal, trim)?;
        if lift < deficit {
            periods = periods.checked_add(1)?;
            nominal = periods.checked_mul(period)?;
            lift = apply_ppm_trim_ms(nominal, trim)?;
        }
        if trim != 0 {
            let (_, r) = div_rem_u64(nominal, u64::from(PPM_SCALE))?;
            let (_, frac_rem) =
                div_rem_u64(r * u64::from(trim.unsigned_abs()), u64::from(PPM_SCALE))?;
            if frac_rem != 0 {
                return None;
            }
        }
        base.checked_add(lift)?.checked_sub(sub)
    }

    /// Validate a [`Clock`] wake sample against `self.epoch_id` and advance to the first usable
    /// future slot. Rejects [`Clock::Unknown`], epoch mismatches, and backward clocks.
    pub fn next_usable_slot_from_clock(
        &self,
        wake_clock: Clock,
        max_guard_ms: u64,
    ) -> Result<NextWakeWindow, ScheduleExpired> {
        let Clock::Sample { epoch, ms } = wake_clock else {
            return Err(ScheduleExpired::ClockContinuityLost);
        };
        if epoch != self.epoch_id || ms < self.last_sync_ms {
            return Err(ScheduleExpired::ClockContinuityLost);
        }
        self.advance_missed_slots(ms, max_guard_ms)
    }

    /// Advance to the first usable future slot using a validated [`Elapsed`] duration from
    /// [`crate::handoff`] and current monotonic `now_ms`.
    pub fn next_usable_slot_after_wake(
        &self,
        elapsed: &Elapsed,
        now_ms: u64,
        max_guard_ms: u64,
    ) -> Result<NextWakeWindow, ScheduleExpired> {
        let min_now = self
            .last_sync_ms
            .checked_add(elapsed.millis())
            .ok_or(ScheduleExpired::TimestampOverflow)?;
        if now_ms < min_now {
            return Err(ScheduleExpired::ClockContinuityLost);
        }
        self.advance_missed_slots(now_ms, max_guard_ms)
    }

    /// Apply a bounded clock-tier phase pull from a received peer frame identified by `peer_id`.
    ///
    /// - Rejects invalid/underflowing timestamps ([`PhasePullOutcome::InvalidTimestamp`]), stale
    ///   timestamps (`< last_sync_ms` or `<= last_freq_ref_ms`, [`PhasePullOutcome::StaleTimestamp`]),
    ///   lower/unknown tiers ([`PhasePullOutcome::IgnoredLowerTier`]), and `u64` phase overflow
    ///   ([`PhasePullOutcome::TimestampOverflow`]) **before** mutating any state.
    /// - Computes the phase innovation against the active **trimmed** slot lattice
    ///   ([`Self::next_slot_ms`]) and rebases `phase_ms` to the updated observed slot whenever
    ///   the effective frequency trim changes, preventing double-counting of learned skew.
    /// - Learns bounded `ppm_trim` only from consecutive strictly higher-tier chirps from the
    ///   **same** `peer_id` whose worst-case accumulated drift stays strictly below `period_ms / 4`
    ///   (eliminating missed-period aliasing).
    /// - Preserves `self.last_sync_ms` and always marks [`PhaseSource::PeerCoasting`].
    pub fn resync_from_peer_sample(
        &mut self,
        peer_id: NonZeroU32,
        rx_done_ms: u64,
        frame_toa_ms: u32,
        subslot_offset_ms: u32,
        peer_tier: ClockQualityTier,
        max_step_ms: u32,
    ) -> PhasePullOutcome {
        if !self.clock_tier.is_known() || !peer_tier.is_known() || peer_tier < self.clock_tier {
            return PhasePullOutcome::IgnoredLowerTier;
        }
        let total_offset_ms = u64::from(frame_toa_ms) + u64::from(subslot_offset_ms);
        let Some(peer_slot_ms) = rx_done_ms.checked_sub(total_offset_ms) else {
            return PhasePullOutcome::InvalidTimestamp;
        };
        if peer_slot_ms < self.last_sync_ms || self.is_stale_peer_ref(peer_slot_ms) {
            return PhasePullOutcome::StaleTimestamp;
        }

        let Some((raw_error, predicted_center)) = self.nearest_slot_innovation(peer_slot_ms) else {
            return PhasePullOutcome::TimestampOverflow;
        };
        let target_step = if peer_tier == self.clock_tier {
            raw_error / 2
        } else {
            raw_error
        };
        let cap = i64::from(max_step_ms);
        let applied_step_ms = target_step.clamp(-cap, cap);
        let residual_error_ms = target_step
            .abs_diff(applied_step_ms)
            .min(u64::from(u32::MAX)) as u32;

        let p = u64::from(self.period_ms.get());
        let old_eff_trim = self.effective_slot_ppm_trim();
        let (next_ppm_trim, next_freq_ref) =
            self.compute_peer_freq_update(peer_id, peer_slot_ms, peer_tier, p);
        let new_eff_trim = Self::effective_slot_ppm_trim_for(self.clock_tier, next_ppm_trim);

        let base_phase = if new_eff_trim != old_eff_trim {
            let Some(pred) = predicted_center else {
                return PhasePullOutcome::TimestampOverflow;
            };
            pred
        } else {
            self.phase_ms
        };
        let Some(new_phase_ms) =
            Self::checked_shift_phase_ms(base_phase, applied_step_ms, p, new_eff_trim)
        else {
            return PhasePullOutcome::TimestampOverflow;
        };

        self.phase_ms = new_phase_ms;
        self.phase_source = PhaseSource::PeerCoasting;
        self.residual_phase_err_ms = residual_error_ms;
        self.ppm_trim = next_ppm_trim;
        self.freq_ref = next_freq_ref;
        self.last_obs_local_ms = Some(peer_slot_ms);

        PhasePullOutcome::Applied {
            applied_step_ms,
            residual_error_ms,
            source: PhaseSource::PeerCoasting,
        }
    }

    #[inline]
    const fn is_stale_peer_ref(&self, peer_slot_ms: u64) -> bool {
        if let Some(prev_obs) = self.last_obs_local_ms {
            if peer_slot_ms <= prev_obs {
                return true;
            }
        }
        match self.freq_ref {
            FreqRefState::None => false,
            FreqRefState::Anchor { local_ms, .. } => peer_slot_ms <= local_ms,
            FreqRefState::HigherPeer {
                peer_slot_ms: prev_slot_ms,
                ..
            } => peer_slot_ms <= prev_slot_ms,
        }
    }

    /// Compute candidate `(next_ppm_trim, next_freq_ref)` for a peer chirp without mutating `self`.
    fn compute_peer_freq_update(
        &self,
        peer_id: NonZeroU32,
        peer_slot_ms: u64,
        peer_tier: ClockQualityTier,
        period: u64,
    ) -> (Option<i32>, FreqRefState) {
        if !peer_tier.dominates(self.clock_tier) {
            return (self.ppm_trim, self.freq_ref);
        }
        let mut next_ppm_trim = self.ppm_trim;
        if let FreqRefState::HigherPeer {
            peer_id: prev_peer_id,
            peer_slot_ms: prev_slot_ms,
        } = self.freq_ref
        {
            if prev_peer_id == peer_id && peer_slot_ms > prev_slot_ms {
                let dt_local = peer_slot_ms - prev_slot_ms;
                let worst_ppm = self
                    .clock_tier
                    .max_ppm()
                    .saturating_add(peer_tier.max_ppm());
                let max_drift_ms = mul_ppm_ceil_u64(dt_local, worst_ppm);
                // Reject frequency learning whenever worst-case drift reaches `period / 4`
                // so nearest-period reconstruction can never alias across missed slots.
                if max_drift_ms < (period >> 2) {
                    let half_p = period >> 1;
                    let (_, rem) = div_rem_u64(dt_local, period).unwrap_or((0, 0));
                    let (err_abs, positive, dt_true) = if rem <= half_p {
                        (rem, true, dt_local - rem)
                    } else {
                        let neg = period - rem;
                        (neg, false, dt_local.saturating_add(neg))
                    };
                    if dt_true >= MIN_FREQ_EST_DT_MS {
                        let sample_ppm = signed_ppm_clamped(
                            err_abs,
                            positive,
                            dt_true,
                            self.clock_tier.max_ppm(),
                        );
                        next_ppm_trim =
                            Self::next_ppm_trim_value(self.ppm_trim, sample_ppm, self.clock_tier);
                    }
                }
            }
        }
        (
            next_ppm_trim,
            FreqRefState::HigherPeer {
                peer_id,
                peer_slot_ms,
            },
        )
    }
}

impl RtcStorable for RetainedSlotSchedule {
    const TAG: RtcBlockTag = RtcBlockTag::SLOT_SCHEDULE;
    const VERSION: u8 = SLOT_SCHEDULE_RETENTION_VERSION;
    const PAYLOAD_WORDS: usize = RTC_SLOT_SCHEDULE_PAYLOAD_WORDS;

    #[inline]
    fn payload_word(&self, idx: usize) -> u32 {
        match idx {
            0 => self.epoch_id,
            1 => self.phase_ms as u32,
            2 => (self.phase_ms >> 32) as u32,
            3 => self.period_ms.get(),
            4 => self.last_sync_ms as u32,
            5 => (self.last_sync_ms >> 32) as u32,
            6 => self.local_ppm,
            7 => self.peer_ppm,
            8 => self.jitter_floor_ms,
            9 => {
                let freq_ref_tag: u32 = match self.freq_ref {
                    FreqRefState::None => 0,
                    FreqRefState::Anchor { .. } => 1,
                    FreqRefState::HigherPeer { .. } => 2,
                };
                u32::from(self.clock_tier.raw())
                    | (u32::from(self.phase_source as u8) << 8)
                    | (freq_ref_tag << 16)
                    | (u32::from(self.ppm_trim.is_some()) << 18)
                    | (u32::from(self.last_obs_local_ms.is_some()) << 19)
            }
            10 => self.residual_phase_err_ms,
            11 => self.ppm_trim.unwrap_or(0) as u32,
            12 => match self.freq_ref {
                FreqRefState::None => 0,
                FreqRefState::Anchor { local_ms, .. } => local_ms as u32,
                FreqRefState::HigherPeer { peer_slot_ms, .. } => peer_slot_ms as u32,
            },
            13 => match self.freq_ref {
                FreqRefState::None => 0,
                FreqRefState::Anchor { local_ms, .. } => (local_ms >> 32) as u32,
                FreqRefState::HigherPeer { peer_slot_ms, .. } => (peer_slot_ms >> 32) as u32,
            },
            14 => match self.freq_ref {
                FreqRefState::Anchor { anchor_ms, .. } => anchor_ms as u32,
                FreqRefState::HigherPeer { peer_id, .. } => peer_id.get(),
                FreqRefState::None => 0,
            },
            15 => match self.freq_ref {
                FreqRefState::Anchor { anchor_ms, .. } => (anchor_ms >> 32) as u32,
                FreqRefState::None | FreqRefState::HigherPeer { .. } => 0,
            },
            16 => self.last_obs_local_ms.unwrap_or(0) as u32,
            17 => (self.last_obs_local_ms.unwrap_or(0) >> 32) as u32,
            _ => 0,
        }
    }

    fn decode_from_words(read_word: impl Fn(usize) -> u32) -> Result<Self, RetentionError> {
        let epoch_id = read_word(0);
        let phase_ms = u64::from(read_word(1)) | (u64::from(read_word(2)) << 32);
        let Some(period_ms) = NonZeroU32::new(read_word(3)) else {
            return Err(RetentionError::InvalidPayload);
        };
        let last_sync_ms = u64::from(read_word(4)) | (u64::from(read_word(5)) << 32);
        let local_ppm = read_word(6);
        let peer_ppm = read_word(7);
        let jitter_floor_ms = read_word(8);
        let flags = read_word(9);
        let residual_phase_err_ms = read_word(10);
        let ppm_trim_raw = read_word(11) as i32;
        let ref_local_ms = u64::from(read_word(12)) | (u64::from(read_word(13)) << 32);
        let ref_word_14 = read_word(14);
        let ref_word_15 = read_word(15);
        let last_obs_raw = u64::from(read_word(16)) | (u64::from(read_word(17)) << 32);
        if (flags >> 20) != 0 {
            return Err(RetentionError::InvalidPayload);
        }
        let Some(clock_tier) = ClockQualityTier::from_raw((flags & 0xFF) as u8) else {
            return Err(RetentionError::InvalidPayload);
        };
        let Some(phase_source) = PhaseSource::from_raw(((flags >> 8) & 0xFF) as u8) else {
            return Err(RetentionError::InvalidPayload);
        };
        let freq_ref = match (flags >> 16) & 0x03 {
            0 => {
                if ref_local_ms != 0 || ref_word_14 != 0 || ref_word_15 != 0 {
                    return Err(RetentionError::InvalidPayload);
                }
                FreqRefState::None
            }
            1 => FreqRefState::Anchor {
                local_ms: ref_local_ms,
                anchor_ms: u64::from(ref_word_14) | (u64::from(ref_word_15) << 32),
            },
            2 => {
                if ref_word_15 != 0 {
                    return Err(RetentionError::InvalidPayload);
                }
                let Some(peer_id) = NonZeroU32::new(ref_word_14) else {
                    return Err(RetentionError::InvalidPayload);
                };
                FreqRefState::HigherPeer {
                    peer_id,
                    peer_slot_ms: ref_local_ms,
                }
            }
            _ => return Err(RetentionError::InvalidPayload),
        };
        let ppm_trim_present = ((flags >> 18) & 0x01) != 0;
        let ppm_trim = if ppm_trim_present {
            let max_ppm = clock_tier.max_ppm() as i32;
            if !clock_tier.is_known() || ppm_trim_raw < -max_ppm || ppm_trim_raw > max_ppm {
                return Err(RetentionError::InvalidPayload);
            }
            Some(ppm_trim_raw)
        } else {
            if ppm_trim_raw != 0 {
                return Err(RetentionError::InvalidPayload);
            }
            None
        };
        let last_obs_present = ((flags >> 19) & 0x01) != 0;
        let last_obs_local_ms = if last_obs_present {
            Some(last_obs_raw)
        } else {
            if last_obs_raw != 0 {
                return Err(RetentionError::InvalidPayload);
            }
            None
        };
        match freq_ref {
            FreqRefState::None => {}
            FreqRefState::Anchor { local_ms, .. }
            | FreqRefState::HigherPeer {
                peer_slot_ms: local_ms,
                ..
            } => {
                if !matches!(last_obs_local_ms, Some(obs) if obs >= local_ms) {
                    return Err(RetentionError::InvalidPayload);
                }
            }
        }
        Ok(Self {
            epoch_id,
            phase_ms,
            period_ms,
            last_sync_ms,
            local_ppm,
            peer_ppm,
            jitter_floor_ms,
            clock_tier,
            phase_source,
            residual_phase_err_ms,
            ppm_trim,
            freq_ref,
            last_obs_local_ms,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::{drift_ppm_ceil, LAST, MAX_IN_RANGE_PPM, WIDTH};

    fn reference_drift_ppm_ceil(old: u32, new: u32) -> Option<u16> {
        let mag = (u64::from(old.abs_diff(new)) * 1_000_000).div_ceil(u64::from(old));
        let bin = mag.div_ceil(u64::from(WIDTH)).min(LAST as u64) as usize;
        if bin == LAST {
            None
        } else {
            Some(mag as u16)
        }
    }

    #[test]
    fn drift_ppm_ceil_matches_u64_div_ceil_at_boundaries() {
        let cases: &[(u32, u32)] = &[
            (1, 1),
            (1, 2),
            (1 << 19, 1 << 19),
            (1 << 19, (1 << 19) + 1),
            (1 << 19, (1 << 19) - 1),
            (1 << 19, (1 << 19) + 31_457),
            (1 << 19, (1 << 19) + 31_458),
            (1_000_000, 1_000_001),
            (1_000_000, 1_060_000),
            (1_000_000, 1_060_001),
            (1_000_000, 940_000),
            (1_000_000, 939_999),
            (u32::MAX, u32::MAX),
            (u32::MAX, 1),
            (u32::MAX, u32::MAX - 257_698_037),
            (u32::MAX, u32::MAX - 257_698_038),
        ];
        for &(old, new) in cases {
            let got = drift_ppm_ceil(old, new);
            let want = reference_drift_ppm_ceil(old, new);
            assert_eq!(got, want, "mismatch for old={old}, new={new}");
            if let Some(q) = got {
                assert!(u32::from(q) <= MAX_IN_RANGE_PPM);
            }
        }
    }
}
