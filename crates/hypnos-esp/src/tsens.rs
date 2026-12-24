//! ESP32-C3 internal temperature sensor reader (`0.5 °C` rounded `i16`).

use esp_hal::tsens::TemperatureSensor;

/// Sample the ESP32 internal temperature sensor and return rounded `0.5 °C` units.
pub fn read_half_c(sensor: &mut TemperatureSensor<'_>) -> i16 {
    let t = sensor.get_temperature();
    let celsius = t
        .to_celsius()
        .unwrap_or_else(|| t.to_uncalibrated_celsius());
    let scaled = celsius * 2.0;
    if scaled >= 0.0 {
        (scaled + 0.5) as i16
    } else {
        (scaled - 0.5) as i16
    }
}
