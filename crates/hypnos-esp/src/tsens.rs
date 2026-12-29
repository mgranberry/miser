//! ESP32-C3 / ESP32-S3 internal temperature sensor reader (`0.5 °C` rounded `i16`).
//!
//! Reads the raw 8-bit sensor code directly from the hardware register and applies
//! factory eFuse calibration in pure 32-bit fixed-point arithmetic (`0.0001 °C` units),
//! avoiding `esp-hal`'s `f32` `Temperature::to_celsius()` and `Instant::now()` 64-bit
//! division (`__udivdi3`) on soft-float RV32IMC targets.

use esp_hal::tsens::{MeasurementRange, TemperatureSensor};

/// Stabilization delay when TSENS runs off 40 MHz XTAL (`20_000 / 40 MHz = 500 us`).
#[cfg(feature = "esp32c3")]
const TSENS_STABILIZATION_XTAL_US: u32 = 500;
/// Worst-case stabilization delay when TSENS runs off `RC_FAST` (`20_000 / 8 MHz = 2_500 us`).
const TSENS_STABILIZATION_RC_US: u32 = 2_500;

const fn range_offset(range: MeasurementRange) -> i32 {
    match range {
        MeasurementRange::Minus40To20C => 2,
        MeasurementRange::Minus30To50C => 1,
        MeasurementRange::Minus10To80C => 0,
        MeasurementRange::Plus20To100C => -1,
        MeasurementRange::Plus50To125C => -2,
        _ => 0,
    }
}

/// Convert raw 8-bit TSENS code, range offset, and optional eFuse calibration
/// (`0.1 °C` units) into rounded `0.5 °C` `i16` units using exact 32-bit fixed-point math.
///
/// Matches Espressif's formula:
/// `celsius = raw * 0.4386 - offset * 27.88 - 20.52 - calibration / 10.0`.
const fn raw_to_half_c(raw: u8, offset: i32, calibration_deci_c: Option<i16>) -> i16 {
    const SCALE_HALF_C: i32 = 5_000;
    let cal_10k = match calibration_deci_c {
        Some(c) => (c as i32) * 1_000,
        None => 0,
    };
    let c_10k = (raw as i32) * 4_386 - offset * 278_800 - 205_200 - cal_10k;
    let half_c = if c_10k >= 0 {
        (c_10k + SCALE_HALF_C / 2) / SCALE_HALF_C
    } else {
        (c_10k - SCALE_HALF_C / 2) / SCALE_HALF_C
    };
    half_c as i16
}

fn read_raw_after_stabilization(_sensor: &mut TemperatureSensor<'_>) -> u8 {
    #[cfg(feature = "esp32c3")]
    {
        let regs = esp_hal::peripherals::APB_SARADC::regs();
        let delay_us = if regs.tsens_ctrl2().read().clk_sel().bit_is_set() {
            TSENS_STABILIZATION_XTAL_US
        } else {
            TSENS_STABILIZATION_RC_US
        };
        esp_rom_sys::rom::ets_delay_us(delay_us);
        regs.tsens_ctrl().read().out().bits()
    }
    #[cfg(feature = "esp32s3")]
    {
        esp_rom_sys::rom::ets_delay_us(TSENS_STABILIZATION_RC_US);
        let ctrl = esp_hal::peripherals::SENS::regs().sar_tsens_ctrl();
        ctrl.modify(|_, w| w.sar_tsens_dump_out().set_bit());
        while ctrl.read().sar_tsens_ready().bit_is_clear() {}
        ctrl.modify(|_, w| w.sar_tsens_dump_out().clear_bit());
        ctrl.read().sar_tsens_out().bits()
    }
}

/// Sample the ESP32 internal temperature sensor for an explicit [`MeasurementRange`]
/// and return rounded `0.5 °C` units.
pub fn read_half_c_with_range(sensor: &mut TemperatureSensor<'_>, range: MeasurementRange) -> i16 {
    let raw = read_raw_after_stabilization(sensor);
    let cal = esp_hal::efuse::temperature_sensor_calibration();
    raw_to_half_c(raw, range_offset(range), cal)
}

/// Sample the ESP32 internal temperature sensor (default `Minus10To80C` range)
/// and return rounded `0.5 °C` units.
pub fn read_half_c(sensor: &mut TemperatureSensor<'_>) -> i16 {
    read_half_c_with_range(sensor, MeasurementRange::Minus10To80C)
}
