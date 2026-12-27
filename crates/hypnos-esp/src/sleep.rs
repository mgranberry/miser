//! ESP32-C3 `UsbWakeLock`, `esp-rtos` auto light-sleep, pad-hold, latch release, charger
//! helpers, idle leak audit, timed deep sleep keeping `RTC_FAST` powered, and software reset.

#[cfg(feature = "rtos")]
use esp_hal::gpio::{Event, Input, WakeupConfig};
use esp_hal::gpio::{Level, Output, OutputConfig, OutputPin, Pull};
use esp_hal::peripherals::{GPIO, LPWR};
use miser::dormant::{IdleAuditReport, IdleLeakFlags};
#[cfg(feature = "rtos")]
use miser::handoff::{PreparedShutdown, PreparedSleep};
#[cfg(feature = "rtos")]
use miser::sleep_plan::PowerLatchMode;
use miser::sleep_plan::{ChargerConfig, InputPull, SleepHoldPin};

#[cfg(feature = "rtos")]
use esp_hal::rtc_cntl::{
    sleep::{LowPower, RtcSleepConfig},
    CpuRetentionStorage,
};
#[cfg(feature = "rtos")]
use esp_hal::time::{Duration, Instant};
#[cfg(feature = "rtos")]
use esp_hal::timer::timg::Timer;
#[cfg(feature = "rtos")]
use esp_rtos::sleep::DeepSleep;

/// Highest valid ESP32-C3 GPIO number (`GPIO0..=GPIO21`).
pub const ESP32C3_MAX_PIN: u8 = 21;

/// Highest valid ESP32-C3 deep-sleep wakeup GPIO (`GPIO0..=GPIO5` have a low-power path).
pub const ESP32C3_MAX_DEEP_SLEEP_WAKE_PIN: u8 = 5;

/// Highest valid ESP32-S3 GPIO number (`GPIO0..=GPIO48`).
pub const ESP32S3_MAX_PIN: u8 = 48;

/// Highest valid ESP32-S3 RTC GPIO number (`GPIO0..=GPIO21`, capable of deep-sleep wake).
pub const ESP32S3_MAX_RTC_GPIO_PIN: u8 = 21;

/// Highest valid GPIO number for the active ESP32 target feature (`21` on C3, `48` on S3).
#[cfg(feature = "esp32s3")]
pub const ESP_MAX_PIN: u8 = ESP32S3_MAX_PIN;

/// Highest valid GPIO number for the active ESP32 target feature (`21` on C3, `48` on S3).
#[cfg(not(feature = "esp32s3"))]
pub const ESP_MAX_PIN: u8 = ESP32C3_MAX_PIN;

/// Highest valid deep-sleep wake GPIO for the active target (`5` on C3, `21` on S3).
#[cfg(feature = "esp32s3")]
pub const ESP_MAX_RTC_GPIO_PIN: u8 = ESP32S3_MAX_RTC_GPIO_PIN;

/// Highest valid deep-sleep wake GPIO for the active target (`5` on C3, `21` on S3).
#[cfg(not(feature = "esp32s3"))]
pub const ESP_MAX_RTC_GPIO_PIN: u8 = ESP32C3_MAX_DEEP_SLEEP_WAKE_PIN;

/// Error returned when deep-sleep entry is refused to prevent an un-wakeable brick.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum EspDeepSleepError {
    /// Neither a non-zero `sleep_ms` timer nor an actually-armed low-power `wake_btn`
    /// wakeup source succeeded (e.g., `wake_btn` was `None` or on a pad without an LP
    /// wakeup path such as `GPIO6..=21` on ESP32-C3).
    UnwakeableDeepSleep,
    CheckpointFailed,
    MissingLatch,
    TimerOutOfRange,
}

/// Convert hardware-agnostic [`InputPull`] to `esp_hal::gpio::Pull`.
pub const fn to_esp_pull(pull: InputPull) -> Pull {
    match pull {
        InputPull::None => Pull::None,
        InputPull::Up => Pull::Up,
        InputPull::Down => Pull::Down,
    }
}

#[cfg(feature = "rtos")]
#[cfg_attr(
    feature = "reclaimed-cpu-retention",
    esp_hal::ram(reclaimed, unstable(zeroed))
)]
static CPU_RETENTION: CpuRetentionStorage = CpuRetentionStorage::new();

/// RAII light-sleep inhibitor held while USB power is active so USB-Serial/JTAG stays live.
pub struct UsbWakeLock {
    lock: Option<esp_hal::rtc_cntl::WakeLock>,
}

impl Default for UsbWakeLock {
    fn default() -> Self {
        Self::new()
    }
}

impl UsbWakeLock {
    /// Create an unlocked `UsbWakeLock`.
    pub const fn new() -> Self {
        Self { lock: None }
    }

    /// Acquire the wake lock while `usb_connected` is `true`, and release it when `false`.
    pub fn sync(&mut self, usb_connected: bool) {
        match (usb_connected, self.lock.is_some()) {
            (true, false) => self.lock = Some(esp_hal::rtc_cntl::WakeLock::new()),
            (false, true) => self.lock = None,
            _ => {}
        }
    }
}

/// Start `esp-rtos` with automatic light sleep and CPU domain power-down retention.
///
/// Returns `(deep_sleep, cpu_powerdown_enabled)`.
#[cfg(feature = "rtos")]
pub fn start_rtos_with_auto_light_sleep(
    timer0: Timer<'static>,
    lpwr: LPWR<'static>,
) -> (DeepSleep, bool) {
    let mut sleep = esp_rtos::sleep::configure(lpwr);
    let cpu_pd = sleep.enable_cpu_powerdown(CPU_RETENTION.take()).is_ok();
    esp_rtos::start_with_idle_hook(timer0, sleep.light_sleep_hook);
    (sleep.deep_sleep, cpu_pd)
}

/// Enable or release hardware pad-hold for any GPIO (`0..=21` on C3, `0..=48` on S3)
/// across deep sleep.
pub fn set_pin_pad_hold(pin: u8, enable: bool) {
    let lpwr = LPWR::regs();
    #[cfg(feature = "esp32s3")]
    {
        if pin <= ESP32S3_MAX_RTC_GPIO_PIN {
            let mask = 1u32 << pin;
            // SAFETY: `pin <= 21` addresses only that RTC pad's hold bit in `LPWR.pad_hold`.
            lpwr.pad_hold().modify(|r, w| unsafe {
                let bits = r.bits();
                w.bits(if enable { bits | mask } else { bits & !mask })
            });
        } else if pin <= ESP32S3_MAX_PIN {
            let mask = 1u32 << (pin - ESP32S3_MAX_RTC_GPIO_PIN);
            // SAFETY: `pin in 22..=48` maps to bit `1..=27` in `LPWR.dig_pad_hold`.
            lpwr.dig_pad_hold().modify(|r, w| unsafe {
                let bits = r.dig_pad_hold().bits();
                w.dig_pad_hold()
                    .bits(if enable { bits | mask } else { bits & !mask })
            });
        }
    }
    #[cfg(not(feature = "esp32s3"))]
    match pin {
        0 => {
            lpwr.pad_hold()
                .modify(|_, w| w.gpio_pin0_hold().bit(enable));
        }
        1 => {
            lpwr.pad_hold()
                .modify(|_, w| w.gpio_pin1_hold().bit(enable));
        }
        2 => {
            lpwr.pad_hold()
                .modify(|_, w| w.gpio_pin2_hold().bit(enable));
        }
        3 => {
            lpwr.pad_hold()
                .modify(|_, w| w.gpio_pin3_hold().bit(enable));
        }
        4 => {
            lpwr.pad_hold()
                .modify(|_, w| w.gpio_pin4_hold().bit(enable));
        }
        5 => {
            lpwr.pad_hold()
                .modify(|_, w| w.gpio_pin5_hold().bit(enable));
        }
        6..=21 => {
            let mask = 1u32 << pin;
            // SAFETY: bitmask only modifies `pin`'s own bit in `6..=21`.
            lpwr.dig_pad_hold().modify(|r, w| unsafe {
                let bits = r.dig_pad_hold().bits();
                w.dig_pad_hold()
                    .bits(if enable { bits | mask } else { bits & !mask })
            });
        }
        _ => {}
    }
}

/// Enable or disable the `IO_MUX` input buffer (`fun_ie`) on an ESP32 GPIO.
pub fn set_pin_input_enable(pin: u8, enable: bool) {
    if pin > ESP_MAX_PIN {
        return;
    }
    esp_hal::peripherals::IO_MUX::regs()
        .gpio(pin as usize)
        .modify(|_, w| w.fun_ie().bit(enable));
}

/// Route a GPIO away from peripheral muxing to simple push-pull GPIO output (`0x80` on C3, `0x100` on S3).
pub fn detach_pin_to_gpio_output(pin: u8) {
    #[cfg(feature = "esp32s3")]
    const GPIO_SIMPLE_OUT_SEL: u16 = 0x100;
    #[cfg(not(feature = "esp32s3"))]
    const GPIO_SIMPLE_OUT_SEL: u8 = 0x80;
    const IOMUX_MCU_SEL_GPIO: u8 = 1;
    if pin > ESP_MAX_PIN {
        return;
    }
    // SAFETY: `GPIO_SIMPLE_OUT_SEL` (`0x80` C3 / `0x100` S3) and `IOMUX_MCU_SEL_GPIO = 1`
    // are documented ESP32 simple-GPIO output matrix constants.
    GPIO::regs()
        .func_out_sel_cfg(pin as usize)
        .write(|w| unsafe { w.out_sel().bits(GPIO_SIMPLE_OUT_SEL) });
    esp_hal::peripherals::IO_MUX::regs()
        .gpio(pin as usize)
        .modify(|_, w| unsafe {
            w.mcu_sel().bits(IOMUX_MCU_SEL_GPIO);
            w.fun_ie().clear_bit();
            w
        });
}

/// Drive an ESP32 GPIO (`0..=ESP_MAX_PIN`) as a push-pull output at `high`, releasing pad-hold
/// and detaching non-GPIO reset muxes (e.g., JTAG `GPIO4..=7`).
pub fn drive_pin_level(pin: u8, high: bool) {
    if pin > ESP_MAX_PIN {
        return;
    }
    set_pin_pad_hold(pin, false);
    let gpio = GPIO::regs();
    #[cfg(feature = "esp32s3")]
    if pin >= 32 {
        let mask = 1u32 << (pin - 32);
        // SAFETY: `pin in 32..=48` so `1u32 << (pin - 32)` addresses only that single GPIO bit.
        if high {
            gpio.out1_w1ts().write(|w| unsafe { w.bits(mask) });
        } else {
            gpio.out1_w1tc().write(|w| unsafe { w.bits(mask) });
        }
        detach_pin_to_gpio_output(pin);
        gpio.enable1_w1ts().write(|w| unsafe { w.bits(mask) });
        return;
    }
    let mask = 1u32 << pin;
    // SAFETY: `pin < 32` so `1u32 << pin` addresses only that single GPIO bit.
    if high {
        gpio.out_w1ts().write(|w| unsafe { w.bits(mask) });
    } else {
        gpio.out_w1tc().write(|w| unsafe { w.bits(mask) });
    }
    detach_pin_to_gpio_output(pin);
    gpio.enable_w1ts().write(|w| unsafe { w.bits(mask) });
}

/// Release deep-sleep pad-hold at boot for every resolved sleep-hold entry.
pub fn release_sleep_hold_pins(holds: &[Option<SleepHoldPin>]) {
    for hold in holds.iter().flatten() {
        set_pin_pad_hold(hold.pin, false);
    }
}

/// Drive and pad-hold every resolved sleep-hold entry before deep sleep.
pub fn apply_sleep_hold_pins(holds: &[Option<SleepHoldPin>]) {
    for hold in holds.iter().flatten() {
        drive_pin_level(hold.pin, hold.high);
        set_pin_pad_hold(hold.pin, true);
    }
}

/// Release an external power-latch circuit (`HoldPin` or `Dff`) before deep sleep.
#[cfg(feature = "rtos")]
fn release_power_latch(mode: PowerLatchMode) {
    match mode {
        PowerLatchMode::None => {}
        PowerLatchMode::HoldPin { enable_pin, .. } => {
            drive_pin_level(enable_pin, false);
            set_pin_pad_hold(enable_pin, true);
        }
        PowerLatchMode::Dff {
            data_pin,
            clock_pin,
        } => {
            drive_pin_level(data_pin, false);
            drive_pin_level(clock_pin, true);
            esp_hal::delay::Delay::new().delay_micros(50);
            drive_pin_level(clock_pin, false);
            set_pin_pad_hold(data_pin, true);
            set_pin_pad_hold(clock_pin, true);
        }
    }
}

/// Drive the config-resolved charger enable / `HICHG` pin to its active level.
pub fn apply_charger_enable(cfg: ChargerConfig) {
    if let Some(en) = cfg.enable {
        drive_pin_level(en.pin, !en.active_low);
    }
}

/// Sample the config-resolved charger status pin on demand.
pub fn read_charge_state(cfg: ChargerConfig, usb_powered: bool) -> Option<bool> {
    let st = cfg.state?;
    if st.pin > ESP_MAX_PIN {
        return None;
    }
    if !usb_powered {
        return Some(false);
    }
    #[cfg(feature = "esp32s3")]
    let high = if st.pin >= 32 {
        (GPIO::regs().in1().read().bits() & (1u32 << (st.pin - 32))) != 0
    } else {
        (GPIO::regs().in_().read().bits() & (1u32 << st.pin)) != 0
    };
    #[cfg(not(feature = "esp32s3"))]
    let high = (GPIO::regs().in_().read().bits() & (1u32 << st.pin)) != 0;
    Some(if st.active_low { !high } else { high })
}

/// One-shot, zero-ongoing-power register probe checking ESP32 idle leakage indicators.
///
/// `raw_detail` bit layout:
/// - `bit 0`: `spi_sck` still routed to peripheral mux (not simple GPIO) with switched rail off
/// - `bit 1`: `spi_mosi` still routed to peripheral mux (not simple GPIO) with switched rail off
/// - `bit 2`: `spi_busy` `IO_MUX.fun_ie` left enabled with switched rail off
/// - `bit 3`: internal TSENS left powered on continuously
pub fn audit_idle_peripherals(
    spi_sck: u8,
    spi_mosi: u8,
    spi_busy: u8,
    switched_rail: bool,
) -> IdleAuditReport {
    #[cfg(feature = "esp32s3")]
    const SIMPLE_OUT: u16 = 0x100;
    #[cfg(not(feature = "esp32s3"))]
    const SIMPLE_OUT: u8 = 0x80;

    let mut leaks = IdleLeakFlags::NONE;
    let mut raw_detail = 0u32;

    if switched_rail {
        let gpio = GPIO::regs();
        if spi_sck <= ESP_MAX_PIN
            && gpio
                .func_out_sel_cfg(usize::from(spi_sck))
                .read()
                .out_sel()
                .bits()
                != SIMPLE_OUT
        {
            raw_detail |= 1 << 0;
            leaks.set(IdleLeakFlags::SPIM);
        }
        if spi_mosi <= ESP_MAX_PIN
            && gpio
                .func_out_sel_cfg(usize::from(spi_mosi))
                .read()
                .out_sel()
                .bits()
                != SIMPLE_OUT
        {
            raw_detail |= 1 << 1;
            leaks.set(IdleLeakFlags::SPIM);
        }
        if spi_busy <= ESP_MAX_PIN
            && esp_hal::peripherals::IO_MUX::regs()
                .gpio(usize::from(spi_busy))
                .read()
                .fun_ie()
                .bit_is_set()
        {
            raw_detail |= 1 << 2;
            leaks.set(IdleLeakFlags::GPIO_HIGH_ACC);
        }
    }

    #[cfg(feature = "esp32s3")]
    let tsens_on = esp_hal::peripherals::SENS::regs()
        .sar_tsens_ctrl()
        .read()
        .sar_tsens_power_up()
        .bit_is_set();
    #[cfg(not(feature = "esp32s3"))]
    let tsens_on = esp_hal::peripherals::APB_SARADC::regs()
        .tsens_ctrl()
        .read()
        .pu()
        .bit_is_set();
    if tsens_on {
        raw_detail |= 1 << 3;
        leaks.set(IdleLeakFlags::TSENS);
    }

    IdleAuditReport::with_raw_detail(leaks, raw_detail)
}

/// Drive and hold a MOSFET power-latch pin HIGH immediately at boot.
pub fn hold_power_latch<'d>(pin: impl OutputPin + 'd) -> Output<'d> {
    let mut out = Output::new(pin, Level::High, OutputConfig::default());
    out.set_pad_hold(false);
    out
}

/// Configure a sleep-hold output HIGH while awake, releasing any prior hold.
pub fn park_pin_high<'d>(pin: impl OutputPin + 'd) -> Output<'d> {
    let mut out = Output::new(pin, Level::High, OutputConfig::default());
    out.set_pad_hold(false);
    out
}

/// Configure a sleep-hold output LOW while awake, releasing any prior hold.
pub fn park_pin_low<'d>(pin: impl OutputPin + 'd) -> Output<'d> {
    let mut out = Output::new(pin, Level::Low, OutputConfig::default());
    out.set_pad_hold(false);
    out
}

/// Release a power latch with pad-hold, apply [`miser::sleep_plan::SleepPinPlan`], and enter deep sleep.
#[cfg(feature = "rtos")]
pub fn power_off_latch<'d>(
    mut latch: Option<Output<'d>>,
    mut wake_btn: Option<Input<'d>>,
    prepared: PreparedShutdown<'_>,
    extra_hold_pins: &[u8],
    mut deep_sleep: DeepSleep,
) -> Result<core::convert::Infallible, EspDeepSleepError> {
    let plan = prepared.plan();
    if !plan.can_release_power_latch()
        || (matches!(plan.power_latch, PowerLatchMode::HoldPin { .. }) && latch.is_none())
    {
        prepared.abort();
        return Err(EspDeepSleepError::MissingLatch);
    }
    match prepared.enter(|| {
        if let Some(rail) = plan.power_rail {
            drive_pin_level(rail.pin, rail.active_low);
            set_pin_pad_hold(rail.pin, true);
        }
        apply_sleep_hold_pins(plan.sleep_holds());
        for &pin in extra_hold_pins {
            set_pin_pad_hold(pin, true);
        }

        if let Some(latch) = latch.as_mut() {
            latch.set_pad_hold(false);
            latch.set_low();
            latch.set_pad_hold(true);
        }
        if matches!(plan.power_latch, PowerLatchMode::Dff { .. }) {
            release_power_latch(plan.power_latch);
        }

        if let Some(wake_btn) = wake_btn.as_mut() {
            wake_btn.listen(Event::LowLevel);
            let _ =
                wake_btn.apply_wakeup_config(&WakeupConfig::default().with_low_power_path(true));
        }

        deep_sleep.deep_sleep()
    }) {}
}

/// Hold `latch`, `sd_cs`, `plan.sleep_holds()`, and `extra_hold_pins` across deep sleep,
/// keeping `RTC_FAST` powered (`rtc_fastmem_pd_en = false`), and enter timed deep sleep
/// using the nonzero millisecond delay bound to the preparation.
///
/// Arms and verifies `wake_btn` (low-power wakeup path) **before** mutating any rail,
/// sleep-hold, latch, or SD-CS pin or consuming `deep_sleep`. Fails closed with
/// `Err(EspDeepSleepError::UnwakeableDeepSleep)` if the preparation has no timer
/// and `wake_btn` could not be armed as a deep-sleep wakeup source (note: `plan.wake_inputs`
/// and `plan.has_analog_wake` are not armed by this function and therefore do not satisfy
/// the wakeability gate).
#[cfg(feature = "rtos")]
pub fn enter_timed_deep_sleep<'d>(
    mut latch: Option<Output<'d>>,
    mut sd_cs: Option<Output<'d>>,
    mut wake_btn: Option<Input<'d>>,
    prepared: PreparedSleep<'_>,
    extra_hold_pins: &[u8],
    deep_sleep: DeepSleep,
) -> Result<core::convert::Infallible, EspDeepSleepError> {
    // HAL instants use wrapping microseconds. A duration outside the
    // positive half-range compares as a past deadline.
    let delay = match prepared.wake_after_ms() {
        None => None,
        Some(ms) if ms <= (u64::MAX / 2) / 1_000 => Some(Duration::from_millis(ms)),
        Some(_) => {
            prepared.abort();
            return Err(EspDeepSleepError::TimerOutOfRange);
        }
    };
    let plan = prepared.plan();
    let external_wake_armed = if let Some(wake_btn) = wake_btn.as_mut() {
        wake_btn.listen(Event::LowLevel);
        wake_btn
            .apply_wakeup_config(&WakeupConfig::default().with_low_power_path(true))
            .is_ok()
    } else {
        false
    };
    if delay.is_none() && !external_wake_armed {
        prepared.abort();
        return Err(EspDeepSleepError::UnwakeableDeepSleep);
    }
    prepared
        .enter(|| {
            if let Some(rail) = plan.power_rail {
                drive_pin_level(rail.pin, rail.active_low);
                set_pin_pad_hold(rail.pin, true);
            }
            apply_sleep_hold_pins(plan.sleep_holds());
            if let Some(latch) = latch.as_mut() {
                latch.set_high();
                latch.set_pad_hold(true);
            }
            if let Some(sd_cs) = sd_cs.as_mut() {
                sd_cs.set_high();
                sd_cs.set_pad_hold(true);
            }
            for &pin in extra_hold_pins {
                set_pin_pad_hold(pin, true);
            }

            // SAFETY: `DeepSleep` owns `LPWR<'static>`; consuming it immediately before
            // `lpwr.sleep_deep(...)` (`-> !`) does not alias any concurrent `LowPower` user.
            let _ = deep_sleep;
            let mut lpwr = LowPower::new(unsafe { LPWR::steal() });
            if let Some(duration) = delay {
                let deadline = Instant::now() + duration;
                lpwr.set_wakeup_deadline(deadline);
            }
            let mut sleep_cfg = RtcSleepConfig::deep();
            sleep_cfg.set_rtc_fastmem_pd_en(false);
            lpwr.sleep_deep(sleep_cfg)
        })
        .map_err(|_| EspDeepSleepError::CheckpointFailed)
}

/// Trigger an immediate SoC software reset.
pub fn reboot() -> ! {
    esp_hal::system::software_reset();
}

/// Drive an external peripheral/display power switch respecting `active_low`.
pub fn set_power_pin(pin: &mut Output<'_>, on: bool, active_low: bool) {
    let level = if on ^ active_low {
        Level::High
    } else {
        Level::Low
    };
    pin.set_level(level);
}

/// Clock a `74AHC1G79` D-flip-flop power latch with a 50 µs rising-edge pulse.
pub fn pulse_dff_latch(d_pin: &mut Output<'_>, cp_pin: &mut Output<'_>, high: bool) {
    d_pin.set_level(if high { Level::High } else { Level::Low });
    cp_pin.set_high();
    esp_hal::delay::Delay::new().delay_micros(50);
    cp_pin.set_low();
}
