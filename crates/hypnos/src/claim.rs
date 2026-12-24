//! `embassy-sync`-mutex-guarded wrapper around [`miser::claim_window::ClaimWindow`].

use core::cell::RefCell;

use embassy_sync::blocking_mutex::raw::RawMutex;
use embassy_sync::blocking_mutex::Mutex;
use miser::claim_window::{ClaimToken, ClaimWindow};

/// Shared generation-token-fenced claim window parameterized over an Embassy [`RawMutex`].
pub struct SharedClaimWindow<M: RawMutex> {
    inner: Mutex<M, RefCell<ClaimWindow>>,
}

impl<M: RawMutex> Default for SharedClaimWindow<M> {
    fn default() -> Self {
        Self::new()
    }
}

impl<M: RawMutex> SharedClaimWindow<M> {
    pub const fn new() -> Self {
        Self {
            inner: Mutex::new(RefCell::new(ClaimWindow::new())),
        }
    }

    pub fn begin(&self) -> Option<ClaimToken> {
        self.inner.lock(|cell| cell.borrow_mut().begin())
    }

    pub fn is_current(&self, token: &ClaimToken) -> bool {
        self.inner.lock(|cell| cell.borrow().is_current(token))
    }

    pub fn complete(&self, token: ClaimToken) -> bool {
        self.inner.lock(|cell| cell.borrow_mut().complete(token))
    }

    pub fn cancel(&self) {
        self.inner.lock(|cell| cell.borrow_mut().cancel());
    }

    pub fn reset(&self) {
        self.inner.lock(|cell| cell.borrow_mut().reset());
    }

    pub fn is_active(&self) -> bool {
        self.inner.lock(|cell| cell.borrow().is_active())
    }

    pub fn active_token(&self) -> Option<u32> {
        self.inner.lock(|cell| cell.borrow().active_token())
    }
}
