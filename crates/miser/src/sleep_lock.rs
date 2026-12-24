//! Cooperative two-level RAII sleep lock (`SleepLock` / `SleepGuard`).
//!
//! - [`SleepLevel::Deep`]: inhibits Deep Sleep / Power-Down while **allowing** MCU Light Sleep
//!   (e.g., autonomous `SX1262` continuous RX, BLE connected idle, Wi-Fi DTIM ModemSleep).
//! - [`SleepLevel::Light`]: inhibits both Light Sleep and Deep Sleep (active DMA, SPI, TX, flash).

use core::cell::{Cell, RefCell};
use core::future::poll_fn;
use core::marker::PhantomData;
use core::task::{Poll, Waker};

/// Sleep depth inhibited by a [`SleepGuard`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum SleepLevel {
    /// Inhibits both light sleep and deep sleep.
    Light = 0,
    /// Inhibits deep sleep while still allowing MCU Light Sleep.
    Deep = 1,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
struct Counts {
    no_light: u16,
    no_deep: u16,
}

/// Cooperative, zero-allocation RAII sleep inhibitor for single-executor embedded runtimes.
#[derive(Debug, Default)]
pub struct SleepLock {
    counts: Cell<Counts>,
    deep_waker: RefCell<Option<Waker>>,
}

impl SleepLock {
    pub const fn new() -> Self {
        Self {
            counts: Cell::new(Counts {
                no_light: 0,
                no_deep: 0,
            }),
            deep_waker: RefCell::new(None),
        }
    }

    pub fn acquire_no_deep_sleep(&self) -> SleepGuard<'_> {
        let mut c = self.counts.get();
        c.no_deep = c.no_deep.saturating_add(1);
        self.counts.set(c);
        SleepGuard {
            lock: self,
            level: SleepLevel::Deep,
            _not_send: PhantomData,
        }
    }

    pub fn acquire_no_light_sleep(&self) -> SleepGuard<'_> {
        let mut c = self.counts.get();
        c.no_light = c.no_light.saturating_add(1);
        self.counts.set(c);
        SleepGuard {
            lock: self,
            level: SleepLevel::Light,
            _not_send: PhantomData,
        }
    }

    pub fn can_light_sleep(&self) -> bool {
        self.counts.get().no_light == 0
    }

    pub fn can_deep_sleep(&self) -> bool {
        let c = self.counts.get();
        c.no_light == 0 && c.no_deep == 0
    }

    pub fn active_light_guards(&self) -> u16 {
        self.counts.get().no_light
    }

    pub fn active_deep_guards(&self) -> u16 {
        self.counts.get().no_deep
    }

    /// Zero-polling async wait until [`Self::can_deep_sleep`] becomes `true`.
    pub async fn wait_can_deep_sleep(&self) {
        poll_fn(|cx| {
            if self.can_deep_sleep() {
                Poll::Ready(())
            } else {
                *self.deep_waker.borrow_mut() = Some(cx.waker().clone());
                Poll::Pending
            }
        })
        .await;
    }

    fn release(&self, level: SleepLevel) {
        let mut c = self.counts.get();
        match level {
            SleepLevel::Light => c.no_light = c.no_light.saturating_sub(1),
            SleepLevel::Deep => c.no_deep = c.no_deep.saturating_sub(1),
        }
        self.counts.set(c);
        if c.no_light == 0 && c.no_deep == 0 {
            if let Some(w) = self.deep_waker.borrow_mut().take() {
                w.wake();
            }
        }
    }
}

/// Move-only `#[must_use]` RAII guard that releases a [`SleepLock`] hold on drop.
///
/// ```compile_fail
/// use miser::sleep_lock::SleepLock;
/// let lock = SleepLock::new();
/// let g = lock.acquire_no_deep_sleep();
/// let _g2 = g.clone();
/// ```
///
/// Compiling twin:
/// ```
/// use miser::sleep_lock::SleepLock;
/// let lock = SleepLock::new();
/// {
///     let _g = lock.acquire_no_deep_sleep();
///     assert!(lock.can_light_sleep());
///     assert!(!lock.can_deep_sleep());
/// }
/// assert!(lock.can_deep_sleep());
/// ```
#[must_use = "SleepGuard releases the sleep inhibition immediately if dropped"]
#[derive(Debug)]
pub struct SleepGuard<'a> {
    lock: &'a SleepLock,
    level: SleepLevel,
    _not_send: PhantomData<*mut ()>,
}

impl SleepGuard<'_> {
    pub const fn level(&self) -> SleepLevel {
        self.level
    }
}

impl Drop for SleepGuard<'_> {
    fn drop(&mut self) {
        self.lock.release(self.level);
    }
}
