//! Zero-libcall integer restoring-division and fixed-point ppm scaling helpers
//! (`#![no_std]`, zero-heap, `#![forbid(unsafe_code)]`).
//!
//! Avoids emitting `__aeabi_uldivmod`, `__aeabi_ldivmod`, or `__udivdi3` on 32-bit
//! MCU targets (`thumbv7em-none-eabihf`, `riscv32imc-unknown-none-elf`).

/// Parts-per-million denominator (`1_000_000`).
pub const PPM_SCALE: u32 = 1_000_000;

/// Exact unsigned 64-bit restoring division `(quotient, remainder)`.
///
/// Uses a fast 32-bit path when both operands fit in `u32` (hardware `UDIV` on Cortex-M,
/// zero 64-bit libcalls) and falls back to [`div_rem_u64_restoring`] for full 64-bit values.
/// Returns `None` when `denom == 0`. Never emits `__aeabi_uldivmod` / `__udivdi3`.
///
/// ```
/// use miser::math::div_rem_u64;
/// assert_eq!(div_rem_u64(10, 0), None);
/// assert_eq!(div_rem_u64(0, 7), Some((0, 0)));
/// assert_eq!(div_rem_u64(1_000_005, 1_000_000), Some((1, 5)));
/// assert_eq!(div_rem_u64(u64::MAX, 1), Some((u64::MAX, 0)));
/// assert_eq!(div_rem_u64(u64::MAX, u64::MAX), Some((1, 0)));
/// ```
#[inline]
pub const fn div_rem_u64(numer: u64, denom: u64) -> Option<(u64, u64)> {
    if denom == 0 {
        return None;
    }
    if numer < denom {
        return Some((0, numer));
    }
    if numer <= u32::MAX as u64 && denom <= u32::MAX as u64 {
        let n32 = numer as u32;
        let d32 = denom as u32;
        return Some(((n32 / d32) as u64, (n32 % d32) as u64));
    }
    div_rem_u64_restoring(numer, denom)
}

/// Pure shift-and-subtract 64-bit restoring division `(quotient, remainder)` with zero
/// division instructions or libcalls (handles full 64-bit `numer` and `denom`).
#[inline]
pub const fn div_rem_u64_restoring(numer: u64, denom: u64) -> Option<(u64, u64)> {
    if denom == 0 {
        return None;
    }
    if numer < denom {
        return Some((0, numer));
    }
    // Since `numer >= denom > 0`, `denom.leading_zeros() >= numer.leading_zeros()`,
    // so `denom << shift` never overflows `u64`. Shifting right by 1 per step avoids
    // variable shifts inside the loop.
    let shift = denom.leading_zeros() - numer.leading_zeros();
    let mut rem = numer;
    let mut quot: u64 = 0;
    let mut shifted = denom << shift;
    let mut bit_mask = 1u64 << shift;
    while bit_mask != 0 {
        if rem >= shifted {
            rem -= shifted;
            quot |= bit_mask;
        }
        shifted >>= 1;
        bit_mask >>= 1;
    }
    Some((quot, rem))
}

/// Exact unsigned 64-bit floor division without 64-bit division libcalls.
///
/// Returns `None` when `denom == 0`.
#[inline]
pub const fn div_floor_u64(numer: u64, denom: u64) -> Option<u64> {
    match div_rem_u64(numer, denom) {
        Some((q, _)) => Some(q),
        None => None,
    }
}

/// Overflow-safe unsigned 64-bit ceiling division (`ceil(numer / denom)`) without
/// 64-bit division libcalls.
///
/// Returns `None` when `denom == 0`. Safe for `numer == u64::MAX` because `rem > 0`
/// implies `denom >= 2` and therefore `quot <= u64::MAX / 2 < u64::MAX`.
///
/// ```
/// use miser::math::div_ceil_u64;
/// assert_eq!(div_ceil_u64(0, 5), Some(0));
/// assert_eq!(div_ceil_u64(1, 5), Some(1));
/// assert_eq!(div_ceil_u64(5, 5), Some(1));
/// assert_eq!(div_ceil_u64(6, 5), Some(2));
/// assert_eq!(div_ceil_u64(u64::MAX, 2), Some(1u64 << 63));
/// ```
#[inline]
pub const fn div_ceil_u64(numer: u64, denom: u64) -> Option<u64> {
    match div_rem_u64(numer, denom) {
        Some((q, 0)) => Some(q),
        Some((q, _)) => Some(q + 1),
        None => None,
    }
}

/// Bounded 16-step restoring ceiling division for a `u32` denominator, returning
/// `Some(ceil(numer / denom) as u16)` iff `denom > 0` and `ceil(numer / denom) <= max_q`.
///
/// Since `denom <= u32::MAX`, `denom * max_q` and `denom << 15` never overflow `u64`.
#[inline]
pub const fn div_ceil_bounded_u16_by_u32(numer: u64, denom: u32, max_q: u16) -> Option<u16> {
    if denom == 0 {
        return None;
    }
    if numer == 0 {
        return Some(0);
    }
    let d = denom as u64;
    if numer > d * (max_q as u64) {
        return None;
    }
    let mut rem = numer - 1;
    let mut q: u16 = 0;
    let mut bit: u32 = 16;
    while bit > 0 {
        bit -= 1;
        let shifted = d << bit;
        if rem >= shifted {
            rem -= shifted;
            q |= 1u16 << bit;
        }
    }
    Some(q + 1)
}

/// Bounded 16-step restoring ceiling division returning `Some(ceil(numer / denom) as u16)`
/// iff `denom > 0` and `ceil(numer / denom) <= max_q`, or `None` otherwise.
///
/// Fast fixed-iteration path for small bounded quotients (such as `0..=60_000` ppm).
#[inline]
pub const fn div_ceil_bounded_u16(numer: u64, denom: u64, max_q: u16) -> Option<u16> {
    if denom == 0 {
        return None;
    }
    if numer == 0 {
        return Some(0);
    }
    let Some(limit) = denom.checked_mul(max_q as u64) else {
        // `denom * max_q` overflows `u64`, so `numer <= u64::MAX < denom * max_q`
        // (and `max_q > 0`), meaning `ceil(numer / denom) <= max_q` is guaranteed.
        return match div_ceil_u64(numer, denom) {
            Some(q) if q <= max_q as u64 => Some(q as u16),
            _ => None,
        };
    };
    if numer > limit {
        return None;
    }
    // `0 < numer <= max_q * denom`, so `floor((numer - 1) / denom) < max_q <= u16::MAX`.
    let max_shift = denom.leading_zeros();
    let mut rem = numer - 1;
    let mut q: u16 = 0;
    let mut bit: u32 = 16;
    while bit > 0 {
        bit -= 1;
        if bit <= max_shift {
            let shifted = denom << bit;
            if rem >= shifted {
                rem -= shifted;
                q |= 1u16 << bit;
            }
        }
    }
    Some(q + 1)
}

/// Exact saturating `floor(a * mul / denom)` over the full `u64 × u32 × u32` domain
/// with zero `u128` arithmetic and zero 64-bit division libcalls.
///
/// Returns `None` when `denom == 0`.
#[inline]
pub const fn mul_div_floor_u64_by_u32(a: u64, mul: u32, denom: u32) -> Option<u64> {
    if denom == 0 {
        return None;
    }
    if a == 0 || mul == 0 {
        return Some(0);
    }
    let d = denom as u64;
    let m = mul as u64;
    if a < d {
        return div_floor_u64(a * m, d);
    }
    let Some((q, r)) = div_rem_u64(a, d) else {
        return None;
    };
    // `r < denom <= u32::MAX` and `m <= u32::MAX`, so `r * m < u64::MAX` always.
    let Some((rem_q, _)) = div_rem_u64(r * m, d) else {
        return None;
    };
    Some(q.saturating_mul(m).saturating_add(rem_q))
}

/// Exact saturating `ceil(a * mul / denom)` over the full `u64 × u32 × u32` domain
/// with zero `u128` arithmetic and zero 64-bit division libcalls.
///
/// Returns `None` when `denom == 0`.
#[inline]
pub const fn mul_div_ceil_u64_by_u32(a: u64, mul: u32, denom: u32) -> Option<u64> {
    if denom == 0 {
        return None;
    }
    if a == 0 || mul == 0 {
        return Some(0);
    }
    let d = denom as u64;
    let m = mul as u64;
    if a < d {
        return div_ceil_u64(a * m, d);
    }
    let Some((q, r)) = div_rem_u64(a, d) else {
        return None;
    };
    // `r < denom <= u32::MAX` and `m <= u32::MAX`, so `r * m < u64::MAX` always.
    let Some(rem_q) = div_ceil_u64(r * m, d) else {
        return None;
    };
    Some(q.saturating_mul(m).saturating_add(rem_q))
}

/// Exact checked `ceil(a * mul / denom)` over the full `u64 × u32 × u32` domain
/// with zero `u128` arithmetic and zero 64-bit division libcalls.
///
/// Returns `None` when `denom == 0` or the exact ceiling quotient exceeds `u64::MAX`.
#[inline]
pub const fn checked_mul_div_ceil_u64_by_u32(a: u64, mul: u32, denom: u32) -> Option<u64> {
    if denom == 0 {
        return None;
    }
    if a == 0 || mul == 0 {
        return Some(0);
    }
    let d = denom as u64;
    let m = mul as u64;
    if a < d {
        return div_ceil_u64(a * m, d);
    }
    let Some((q, r)) = div_rem_u64(a, d) else {
        return None;
    };
    let Some(rem_q) = div_ceil_u64(r * m, d) else {
        return None;
    };
    let Some(hi) = q.checked_mul(m) else {
        return None;
    };
    hi.checked_add(rem_q)
}

/// Exact saturating `ceil(value * ppm / 1_000_000)` with zero `u128` arithmetic and
/// zero 64-bit division libcalls.
///
/// ```
/// use miser::math::mul_ppm_ceil_u64;
/// assert_eq!(mul_ppm_ceil_u64(0, 5_000), 0);
/// assert_eq!(mul_ppm_ceil_u64(1_000, 5_000), 5);
/// assert_eq!(mul_ppm_ceil_u64(1_001, 5_000), 6);
/// ```
#[inline]
pub const fn mul_ppm_ceil_u64(value: u64, ppm: u32) -> u64 {
    match mul_div_ceil_u64_by_u32(value, ppm, PPM_SCALE) {
        Some(v) => v,
        None => 0,
    }
}
