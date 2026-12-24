//! Move-only `NonZeroU32` generation-token claim window fencing stale async completions.

use core::num::NonZeroU32;

#[must_use = "ClaimToken must be passed to ClaimWindow::complete or dropped after cancel"]
#[derive(Debug, PartialEq, Eq)]
pub struct ClaimToken(NonZeroU32);

impl ClaimToken {
    pub const fn raw(&self) -> u32 {
        self.0.get()
    }
}

/// Generation-token-fenced claim window preventing stale async completions from mutating
/// active operations after cancel/reset.
///
/// ```compile_fail
/// use miser::claim_window::ClaimWindow;
/// let mut win = ClaimWindow::new();
/// let token = win.begin().unwrap();
/// assert!(win.complete(token));
/// let _ = win.complete(token);
/// ```
///
/// Compiling twin:
/// ```
/// use miser::claim_window::ClaimWindow;
/// let mut win = ClaimWindow::new();
/// let token = win.begin().unwrap();
/// assert!(win.is_current(&token));
/// assert!(win.complete(token));
/// assert!(!win.is_active());
/// ```
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ClaimWindow {
    generation: u32,
    active: Option<NonZeroU32>,
}

impl Default for ClaimWindow {
    fn default() -> Self {
        Self::new()
    }
}

impl ClaimWindow {
    pub const fn new() -> Self {
        Self {
            generation: 0,
            active: None,
        }
    }

    #[cfg(kani)]
    pub(crate) const fn with_generation_for_proof(generation: u32) -> Self {
        Self {
            generation,
            active: None,
        }
    }

    pub const fn active_token(&self) -> Option<u32> {
        match self.active {
            Some(cur) => Some(cur.get()),
            None => None,
        }
    }

    pub const fn is_active(&self) -> bool {
        self.active.is_some()
    }

    pub fn begin(&mut self) -> Option<ClaimToken> {
        if self.active.is_some() {
            return None;
        }
        self.generation = self.generation.wrapping_add(1);
        if self.generation == 0 {
            self.generation = 1;
        }
        let nz = match NonZeroU32::new(self.generation) {
            Some(v) => v,
            None => unreachable!("generation is normalized to non-zero"),
        };
        self.active = Some(nz);
        Some(ClaimToken(nz))
    }

    pub const fn is_current(&self, token: &ClaimToken) -> bool {
        match self.active {
            Some(cur) => cur.get() == token.0.get(),
            None => false,
        }
    }

    pub fn complete(&mut self, token: ClaimToken) -> bool {
        if self.is_current(&token) {
            self.active = None;
            true
        } else {
            false
        }
    }

    pub fn cancel(&mut self) {
        self.active = None;
    }

    pub fn reset(&mut self) {
        self.active = None;
        self.generation = 0;
    }
}
