#![no_std]

//! **`hypnos-esp`** — Espressif `ESP32-C3` Layer 2 HAL / PAC / `RTC_FAST` / `TIMG0` / PLL crate
//! over [`miser`] and [`hypnos`].
//!
//! Contains zero e-paper or application protocol logic:
//! - [`retention`] — volatile `EspRtcFastWords<TOTAL>` implementing `miser::retention::RtcWordStorage`
//! - [`clocks`] — `TIMG0` `XTAL32K` probe, `ClockTree` fallback, PLL 80/160 MHz CPU divider scaling
//! - [`sleep`] — `UsbWakeLock`, `esp-rtos` auto light-sleep, pad-hold, latch release, charger helpers,
//!   idle leak audit, timed deep sleep keeping `RTC_FAST` powered, and software reset
//! - [`adc`] — `WakeLock`-guarded blocking/async SAR ADC averaging and resistor-ladder fast path
//! - [`tsens`] — internal temperature sensor rounded `0.5 °C` reader

pub use hypnos;
pub use miser;

pub mod adc;
pub mod clocks;
pub mod retention;
pub mod sleep;
pub mod tsens;
