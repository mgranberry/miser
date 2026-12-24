//! Dormant nRF52840 SAADC wrapper backed by [`miser::dormant::DormantPeripheral`].

use embassy_nrf::gpio::{Level, Output};
use embassy_nrf::pac;
use embassy_nrf::pac::saadc::vals::Psel;
use embassy_nrf::saadc::Saadc;
use embassy_time::{Duration, Timer};
use miser::dormant::{DormantPeripheral, PeripheralDormancy};

/// Number of SAADC samples averaged per battery reading.
pub const SAADC_AVG_SAMPLES: usize = 8;

/// Single-channel `Saadc` paired with its configured `CH[0].PSELP` input so
/// [`SaadcDormancy`] can disconnect `PSELP = Nc` alongside `ENABLE = 0` while dormant.
pub struct ConfiguredSaadc<'d> {
    inner: Saadc<'d, 1>,
    pselp: Psel,
}

impl<'d> ConfiguredSaadc<'d> {
    pub fn new(inner: Saadc<'d, 1>) -> Self {
        let pselp = pac::SAADC.ch(0).pselp().read().pselp();
        Self { inner, pselp }
    }
}

/// nRF52840 SAADC dormancy hooks for [`DormantPeripheral`].
pub struct SaadcDormancy;

impl<'d> PeripheralDormancy<ConfiguredSaadc<'d>> for SaadcDormancy {
    fn sleep(&mut self, saadc: &mut ConfiguredSaadc<'d>) {
        let r = pac::SAADC;
        let cur = r.ch(0).pselp().read().pselp();
        if cur != Psel::Nc {
            saadc.pselp = cur;
        }
        r.ch(0).pselp().write(|w| w.set_pselp(Psel::Nc));
        r.enable().write(|w| w.set_enable(false));
    }

    fn wake(&mut self, saadc: &mut ConfiguredSaadc<'d>) {
        let r = pac::SAADC;
        r.ch(0).pselp().write(|w| w.set_pselp(saadc.pselp));
        r.enable().write(|w| w.set_enable(true));
    }
}

/// Single-channel `Saadc` kept disabled (`SAADC.ENABLE = 0`, `CH[0].PSELP = Nc`) between readings.
pub type DormantSaadc<'d> = DormantPeripheral<ConfiguredSaadc<'d>, SaadcDormancy, false>;

/// Wrap an initialized 1-channel [`Saadc`] in a [`DormantSaadc`].
pub fn new_dormant_saadc(saadc: Saadc<'_, 1>) -> DormantSaadc<'_> {
    DormantSaadc::new(ConfiguredSaadc::new(saadc), SaadcDormancy)
}

/// Initialize a 1-channel [`Saadc`] and immediately wrap it in a [`DormantSaadc`].
pub fn init_dormant_saadc<'d, I>(
    saadc: embassy_nrf::Peri<'d, embassy_nrf::peripherals::SAADC>,
    irq: I,
    config: embassy_nrf::saadc::Config,
    channel_configs: [embassy_nrf::saadc::ChannelConfig<'d>; 1],
) -> DormantSaadc<'d>
where
    I: embassy_nrf::interrupt::typelevel::Binding<
            embassy_nrf::interrupt::typelevel::SAADC,
            embassy_nrf::saadc::InterruptHandler,
        > + 'd,
{
    new_dormant_saadc(Saadc::new(saadc, irq, config, channel_configs))
}

/// Map an nRF52840 GPIO pin number (`0..=47`) to its SAADC/LPCOMP analog channel (`AIN0..=AIN7`).
pub const fn pin_to_ain(pin: u8) -> Option<u8> {
    match pin {
        2 => Some(0),
        3 => Some(1),
        4 => Some(2),
        5 => Some(3),
        28 => Some(4),
        29 => Some(5),
        30 => Some(6),
        31 => Some(7),
        _ => None,
    }
}

/// Convert a 12-bit SAADC sample (`GAIN1_6` + internal `0.6 V` ref -> `3.6 V` FS) to millivolts.
pub const fn raw_12bit_gain1_6_to_mv(raw: i16) -> u16 {
    if raw <= 0 {
        return 0;
    }
    ((raw as u32) * 3600 / 4096) as u16
}

/// Sample a 1-channel [`DormantSaadc`] `SAADC_AVG_SAMPLES` times and return averaged mV.
pub async fn read_pin_mv(saadc: &mut DormantSaadc<'_>) -> u16 {
    let mut active = saadc.wake();
    let mut sum: i32 = 0;
    let mut buf = [0i16; 1];
    for _ in 0..SAADC_AVG_SAMPLES {
        active.inner.sample(&mut buf).await;
        sum = sum.saturating_add(i32::from(buf[0].max(0)));
    }
    raw_12bit_gain1_6_to_mv((sum / SAADC_AVG_SAMPLES as i32) as i16)
}

struct DividerEnableGuard<'a, 'd> {
    pin: &'a mut Output<'d>,
    off: Level,
}

impl<'a, 'd> DividerEnableGuard<'a, 'd> {
    fn new(pin: &'a mut Output<'d>, enable_inverted: bool) -> Self {
        let (on, off) = if enable_inverted {
            (Level::Low, Level::High)
        } else {
            (Level::High, Level::Low)
        };
        pin.set_level(on);
        Self { pin, off }
    }
}

impl Drop for DividerEnableGuard<'_, '_> {
    fn drop(&mut self) {
        self.pin.set_level(self.off);
    }
}

/// Enable a switched battery divider, wait 10 ms to settle, sample SAADC, and disable the divider
/// unconditionally (even if the future is cancelled mid-settle).
pub async fn read_pin_mv_with_enable(
    saadc: &mut DormantSaadc<'_>,
    enable_pin: &mut Output<'_>,
    enable_inverted: bool,
) -> u16 {
    let _divider = DividerEnableGuard::new(enable_pin, enable_inverted);
    Timer::after(Duration::from_millis(10)).await;
    read_pin_mv(saadc).await
}

/// Sample a 1-channel [`DormantSaadc`] with an optional switched divider enable pin.
pub async fn read_pin_mv_with_optional_enable(
    saadc: &mut DormantSaadc<'_>,
    enable_pin: Option<&mut Output<'_>>,
    enable_inverted: bool,
) -> u16 {
    match enable_pin {
        Some(en) => read_pin_mv_with_enable(saadc, en, enable_inverted).await,
        None => read_pin_mv(saadc).await,
    }
}
