//! Thin ESP32 `RTC_FAST` volatile word-array adapter implementing
//! [`miser::retention::RtcWordBank`] and [`miser::retention::RtcWordStorage`].

use miser::retention::{RtcWordBank, RtcWordStorage};

/// Volatile word-bank view over a `[u32; TOTAL]` buffer residing in `RTC_FAST` persistent RAM.
pub struct EspRtcFastWords<const TOTAL: usize>(*mut u32);

impl<const TOTAL: usize> EspRtcFastWords<TOTAL> {
    /// Wrap a raw pointer to a `[u32; TOTAL]` static in `RTC_FAST` persistent memory.
    ///
    /// # Safety
    /// Caller must ensure `ptr` points to a valid, 4-byte-aligned `[u32; TOTAL]` allocation
    /// that lives for the duration of this handle and has no concurrent Rust references
    /// (volatile reads/writes only).
    #[inline]
    pub const unsafe fn from_raw_ptr(ptr: *mut u32) -> Self {
        Self(ptr)
    }
}

impl<const TOTAL: usize> RtcWordBank for EspRtcFastWords<TOTAL> {
    #[inline]
    fn len_words(&self) -> usize {
        TOTAL
    }

    #[inline]
    fn read_word(&self, index: usize) -> u32 {
        debug_assert!(index < TOTAL);
        if index < TOTAL {
            // SAFETY: `index < TOTAL` and constructor guarantees valid backing words.
            unsafe { self.0.add(index).read_volatile() }
        } else {
            0
        }
    }

    #[inline]
    fn write_word(&mut self, index: usize, value: u32) {
        debug_assert!(index < TOTAL);
        if index < TOTAL {
            // SAFETY: `index < TOTAL` and constructor guarantees valid backing words.
            unsafe { self.0.add(index).write_volatile(value) };
        }
    }
}

impl<const TOTAL: usize> RtcWordStorage<TOTAL> for EspRtcFastWords<TOTAL> {
    #[inline]
    fn read_words(&self) -> [u32; TOTAL] {
        let mut words = [0u32; TOTAL];
        let mut i = 0usize;
        while i < TOTAL {
            // SAFETY: constructor guarantees `ptr` backs `TOTAL` initialized `u32` words
            // with no aliasing Rust references.
            words[i] = unsafe { self.0.add(i).read_volatile() };
            i += 1;
        }
        words
    }

    #[inline]
    fn write_word(&mut self, index: usize, value: u32) {
        RtcWordBank::write_word(self, index, value);
    }
}
