#![no_std]
#![forbid(unsafe_code)]

//! **`hypnos`** — Chip-agnostic `#![no_std]`, zero-heap, `#![forbid(unsafe_code)]`
//! Embassy async runtime shim over [`miser`].
//!
//! - [`hal`] — platform traits for CPU clock tiering, RC calibration, and deep sleep entry
//! - [`claim`] — `SharedClaimWindow<M: RawMutex>` wrapping `miser::claim_window::ClaimWindow`
//! - [`runner`] — `HypnosRunner<N>` async forced-awake `Overlap` + `PostWake` scheduler loop
//! - [`flash`] — `SyncNorFlashAdapter`, `AsyncNorFlashRegion`, `AsyncNorFlashAdapter`, and
//!   `AsyncPersistentConfigStore` over `embedded-storage` / `embedded-storage-async`

pub use miser;

pub mod claim;
pub mod flash;
pub mod hal;
pub mod runner;
pub mod sleep_planner;
pub mod spi_cs;

#[cfg(kani)]
mod kani_proofs;

#[cfg(test)]
mod tests;
