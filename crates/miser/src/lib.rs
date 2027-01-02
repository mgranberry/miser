#![no_std]
#![forbid(unsafe_code)]

//! **`miser`** — Zero-dependency `#![no_std]`, zero-heap, `#![forbid(unsafe_code)]` embedded
//! power-hygiene primitives shared across Rodie (`od-device`) and Meshanthrope (`meshanthrope-core`
//! / `meshanthrope-device` / `mesh-sim`).
//!
//! Hoards every microamp via compile-time RAII guards and single-owner state machines:
//! - [`cadence`] — `RadioCadence` (`Idle`/`Active`/`Grace`) & `RadioEnergyController`
//! - [`dormant`] — `DormantPeripheral`, move-only `ActivePeripheral`, `RailPowerGate`, `IdleLeakFlags`
//! - [`sleep_lock`] — two-level cooperative `SleepLock` / `SleepGuard` (`Light` vs. `Deep`) & `ActiveWindowTracker`
//! - [`sleep_plan`] — hardware-agnostic `SleepPinPlan`, `IdleSleepTracker`, `AdaptivePollCadence`, `AnalogWakeTrigger`, and power/latch/charger config types
//! - [`wake_hooks`] — forced-awake `WakeScheduler` (`Overlap` + `PostWake`, aging `< 255`, headroom margin)
//! - [`retention`] — fence-separated torn-write-safe `RtcRetentionSlot` & `RtcMarginRetention`
//! - [`rtc_margin`] — 2-bit packed `RtcMarginEstimator` & `CalibratedGuardState`
//! - [`clocks`] — `BoardClocks`, `plan_sleep_clocks`, `SleepClockState` (`Xtal32k` vs. `InternalRc`)
//! - [`battery`] — `BatterySamplerPolicy` (active-load + post-TX holdoff, rotating median-of-3, rounded EMA)
//! - [`pins`] — O(1) `PinReservationSet` (`PIN_UNUSED = 0xFF`)
//! - [`lease`] — zero-`unsafe` `ExclusiveOwner`, `LocalExclusiveOwner`, `PortableExclusiveOwner`
//! - [`claim_window`] — move-only `NonZeroU32` `ClaimToken` & `ClaimWindow`
//! - [`slot_jitter`] — physics-derived `SlotJitterWindow` deterministic guarded slot stagger
//! - [`watermark`] — `#[repr(transparent)]` monotonic zero-skip `ContiguousWatermark`
//! - [`storage`] — streaming CRC-16/CCITT-FALSE, checked TLV cursors, 3-sector NOR A/B store & `BootLog`

pub mod battery;
pub mod cadence;
pub mod claim_window;
pub mod clocks;
pub mod crypto;
pub mod dormant;
pub mod handoff;
pub mod lease;
pub mod math;
pub mod pins;
pub mod retention;
pub mod rtc_margin;
pub mod scavenge;
pub mod sleep_lock;
pub mod sleep_plan;
pub mod slot_jitter;
pub mod storage;
pub mod table;
pub mod timer;
pub mod tlv;
pub mod wake_hooks;
pub mod watermark;

#[cfg(kani)]
mod kani_proofs;

#[cfg(all(test, loom))]
extern crate std;

#[cfg(all(test, not(loom)))]
mod tests;

#[cfg(all(test, loom, target_has_atomic = "32"))]
mod loom_tests;
