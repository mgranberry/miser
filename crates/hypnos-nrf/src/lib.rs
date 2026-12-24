#![no_std]

//! **`hypnos-nrf`** — Nordic `nRF52840` Layer 2 HAL / PAC / errata crate over [`miser`] and
//! [`hypnos`].
//!
//! Contains zero e-paper or application protocol logic:
//! - [`clocks`] — VDDH/DCDC config, bounded pre-Embassy `LFXO` probe, `LFRC` fallback, MPSL LFCLK translation
//! - [`gpio`] — pin disconnect/drive, GPIO `DETECT`/`SENSE` wake, sleep holds, latch release,
//!   QSPI `0xB9` DPD bit-bang, charger enable/sense, idle leak audit, System OFF, reboot, UF2 reset
//! - [`qspi`] — `DormantQspi` with nRF52840 Anomaly 122 (`0x4002_9054`) and `WAKE_ON_DROP = true`
//! - [`adc`] — `DormantSaadc` (`ENABLE = 0`, `CH[0].PSELP = Nc` while dormant) + mV averaging
//! - [`lpcomp`] — `~0.5 µA` `LPCOMP` analog wake trigger implementing `miser::sleep_plan::AnalogWakeTrigger`
//! - [`hfclk`] (`feature = "mpsl"`) — refcounted `SharedHfclk` / `HfclkLease` over MPSL's single HFXO request
//! - [`timeslot_flash`] (`feature = "mpsl"`) — `TimeslotFlash` with `IrqFreeRawMutex` workaround for `nrf-mpsl 0.4.0`

pub use hypnos;
pub use miser;

pub mod adc;
pub mod clocks;
pub mod gpio;
#[cfg(feature = "mpsl")]
pub mod hfclk;
pub mod lpcomp;
pub mod qspi;
#[cfg(feature = "mpsl")]
pub mod timeslot_flash;
