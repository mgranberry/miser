//! `WakeLock`-guarded ESP32-C3 SAR ADC averaging and resistor-ladder fast path.

use esp_hal::analog::adc::{Adc, AdcCalScheme, AdcChannel, AdcPin};
use esp_hal::Blocking;

/// Number of oneshot ADC samples averaged per reading.
pub const ADC_AVG_SAMPLES: usize = 8;

/// Read [`ADC_AVG_SAMPLES`] oneshot samples from `pin` and return their integer average.
pub fn read_averaged<'a, ADCX, PIN, CS>(
    adc: &mut Adc<'a, ADCX, Blocking>,
    pin: &mut AdcPin<PIN, ADCX, CS>,
) -> Option<u16>
where
    ADCX: esp_hal::analog::adc::RegisterAccess + 'a,
    PIN: AdcChannel,
    CS: AdcCalScheme<ADCX>,
{
    let mut sum = 0u32;
    for _ in 0..ADC_AVG_SAMPLES {
        let sample = loop {
            match adc.read_oneshot(pin) {
                Ok(v) => break v,
                Err(nb::Error::WouldBlock) => core::hint::spin_loop(),
                Err(_) => return None,
            }
        };
        sum += u32::from(sample);
    }
    Some((sum / ADC_AVG_SAMPLES as u32) as u16)
}

/// Average interrupt-driven ADC samples. Keeps SAR powered via `WakeLock`.
pub async fn read_averaged_async<'d, PIN, CS>(
    adc: &mut Adc<'d, esp_hal::peripherals::ADC1<'d>, esp_hal::Async>,
    pin: &mut AdcPin<PIN, esp_hal::peripherals::ADC1<'d>, CS>,
) -> Option<u16>
where
    PIN: AdcChannel,
    CS: AdcCalScheme<esp_hal::peripherals::ADC1<'d>>,
{
    sample_async(adc, pin, None).await
}

struct DividerEnableGuard<'a, 'd> {
    pin: &'a mut esp_hal::gpio::Output<'d>,
    enable_inverted: bool,
}

impl<'a, 'd> DividerEnableGuard<'a, 'd> {
    fn new(pin: &'a mut esp_hal::gpio::Output<'d>, enable_inverted: bool) -> Self {
        if enable_inverted {
            pin.set_low();
        } else {
            pin.set_high();
        }
        Self {
            pin,
            enable_inverted,
        }
    }
}

impl Drop for DividerEnableGuard<'_, '_> {
    fn drop(&mut self) {
        if self.enable_inverted {
            self.pin.set_high();
        } else {
            self.pin.set_low();
        }
    }
}

/// Enable an optional switched battery divider, wait 2 ms for settling, sample, and disable
/// unconditionally (even if the future is cancelled mid-settle).
pub async fn read_averaged_with_optional_enable_async<'d, PIN, CS>(
    adc: &mut Adc<'d, esp_hal::peripherals::ADC1<'d>, esp_hal::Async>,
    pin: &mut AdcPin<PIN, esp_hal::peripherals::ADC1<'d>, CS>,
    enable: Option<&mut esp_hal::gpio::Output<'d>>,
    enable_inverted: bool,
) -> Option<u16>
where
    PIN: AdcChannel,
    CS: AdcCalScheme<esp_hal::peripherals::ADC1<'d>>,
{
    if let Some(en) = enable {
        let _divider = DividerEnableGuard::new(en, enable_inverted);
        embassy_time::Timer::after_millis(2).await;
        read_averaged_async(adc, pin).await
    } else {
        read_averaged_async(adc, pin).await
    }
}

/// Sample an idle resistor ladder once; average additional readings when pressed.
pub async fn read_ladder_async<'d, PIN, CS>(
    adc: &mut Adc<'d, esp_hal::peripherals::ADC1<'d>, esp_hal::Async>,
    pin: &mut AdcPin<PIN, esp_hal::peripherals::ADC1<'d>, CS>,
    idle_threshold: u16,
) -> Option<u16>
where
    PIN: AdcChannel,
    CS: AdcCalScheme<esp_hal::peripherals::ADC1<'d>>,
{
    sample_async(adc, pin, Some(idle_threshold)).await
}

async fn sample_async<'d, PIN, CS>(
    adc: &mut Adc<'d, esp_hal::peripherals::ADC1<'d>, esp_hal::Async>,
    pin: &mut AdcPin<PIN, esp_hal::peripherals::ADC1<'d>, CS>,
    idle_threshold: Option<u16>,
) -> Option<u16>
where
    PIN: AdcChannel,
    CS: AdcCalScheme<esp_hal::peripherals::ADC1<'d>>,
{
    let _wake = esp_hal::rtc_cntl::WakeLock::new();
    let first = adc.read_oneshot(pin).await.ok()?;
    if idle_threshold.is_some_and(|threshold| first >= threshold) {
        return Some(first);
    }
    let mut sum = u32::from(first);
    for _ in 1..ADC_AVG_SAMPLES {
        sum += u32::from(adc.read_oneshot(pin).await.ok()?);
    }
    Some((sum / ADC_AVG_SAMPLES as u32) as u16)
}

/// Enable a switched battery divider, wait 2 ms for settling, sample, and disable.
pub fn read_averaged_with_enable<'a, ADCX, PIN, CS>(
    adc: &mut Adc<'a, ADCX, Blocking>,
    pin: &mut AdcPin<PIN, ADCX, CS>,
    enable_pin: &mut esp_hal::gpio::Output<'_>,
    enable_inverted: bool,
) -> Option<u16>
where
    ADCX: esp_hal::analog::adc::RegisterAccess + 'a,
    PIN: AdcChannel,
    CS: AdcCalScheme<ADCX>,
{
    let on = if enable_inverted {
        esp_hal::gpio::Level::Low
    } else {
        esp_hal::gpio::Level::High
    };
    let off = if enable_inverted {
        esp_hal::gpio::Level::High
    } else {
        esp_hal::gpio::Level::Low
    };
    enable_pin.set_level(on);
    esp_hal::delay::Delay::new().delay_millis(2);
    let reading = read_averaged(adc, pin);
    enable_pin.set_level(off);
    reading
}
