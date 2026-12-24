//! ESP32-C3 `UsbWakeLock`, `esp-rtos` auto light-sleep, pad-hold, latch release, charger
//! helpers, idle leak audit, timed deep sleep keeping `RTC_FAST` powered, and software reset.

#[cfg(feature = "rtos")]
use esp_hal::gpio::{Event, Input, WakeupConfig};
use esp_hal::gpio::{Level, Output, OutputConfig, OutputPin, Pull};
use esp_hal::peripherals::{GPIO, LPWR};
use miser::dormant::{IdleAuditReport, IdleLeakFlags};
#[cfg(feature = "rtos")]
use miser::sleep_plan::SleepPinPlan;
use miser::sleep_plan::{ChargerConfig, InputPull, PowerLatchMode, SleepHoldPin};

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

/// Enable or release hardware pad-hold for any ESP32-C3 GPIO (`0..=21`) across deep sleep.
pub fn set_pin_pad_hold(pin: u8, enable: bool) {
    let lpwr = LPWR::regs();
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

/// Enable or disable the `IO_MUX` input buffer (`fun_ie`) on an ESP32-C3 GPIO.
pub fn set_pin_input_enable(pin: u8, enable: bool) {
    if pin > ESP32C3_MAX_PIN {
        return;
    }
    esp_hal::peripherals::IO_MUX::regs()
        .gpio(pin as usize)
        .modify(|_, w| w.fun_ie().bit(enable));
}

/// Route a GPIO away from peripheral muxing to simple push-pull GPIO output (`0x80`).
pub fn detach_pin_to_gpio_output(pin: u8) {
    const GPIO_SIMPLE_OUT_SEL: u8 = 0x80;
    const IOMUX_MCU_SEL_GPIO: u8 = 1;
    if pin > ESP32C3_MAX_PIN {
        return;
    }
    // SAFETY: `GPIO_SIMPLE_OUT_SEL = 0x80` and `IOMUX_MCU_SEL_GPIO = 1` are documented ESP32-C3 constants.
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

/// Drive an ESP32-C3 GPIO (`0..=21`) as a push-pull output at `high`, releasing pad-hold
/// and detaching non-GPIO reset muxes (e.g., JTAG `GPIO4..=7`).
pub fn drive_pin_level(pin: u8, high: bool) {
    if pin > ESP32C3_MAX_PIN {
        return;
    }
    set_pin_pad_hold(pin, false);
    let mask = 1u32 << pin;
    let gpio = GPIO::regs();
    // SAFETY: `pin <= 21` so `1u32 << pin` addresses only that single GPIO bit.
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
pub fn release_power_latch(mode: PowerLatchMode) {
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
    if st.pin > ESP32C3_MAX_PIN {
        return None;
    }
    if !usb_powered {
        return Some(false);
    }
    let high = (GPIO::regs().in_().read().bits() & (1u32 << st.pin)) != 0;
    Some(if st.active_low { !high } else { high })
}

/// One-shot, zero-ongoing-power register probe checking ESP32-C3 idle leakage indicators.
///
/// `raw_detail` bit layout:
/// - `bit 0`: `spi_sck` still routed to peripheral mux (not GPIO `0x80`) with switched rail off
/// - `bit 1`: `spi_mosi` still routed to peripheral mux (not GPIO `0x80`) with switched rail off
/// - `bit 2`: `spi_busy` `IO_MUX.fun_ie` left enabled with switched rail off
/// - `bit 3`: `APB_SARADC.tsens_ctrl.pu` left powered on continuously
pub fn audit_idle_peripherals(
    spi_sck: u8,
    spi_mosi: u8,
    spi_busy: u8,
    switched_rail: bool,
) -> IdleAuditReport {
    let mut leaks = IdleLeakFlags::NONE;
    let mut raw_detail = 0u32;

    if switched_rail {
        let gpio = GPIO::regs();
        if spi_sck <= ESP32C3_MAX_PIN
            && gpio
                .func_out_sel_cfg(usize::from(spi_sck))
                .read()
                .out_sel()
                .bits()
                != 0x80
        {
            raw_detail |= 1 << 0;
            leaks.set(IdleLeakFlags::SPIM);
        }
        if spi_mosi <= ESP32C3_MAX_PIN
            && gpio
                .func_out_sel_cfg(usize::from(spi_mosi))
                .read()
                .out_sel()
                .bits()
                != 0x80
        {
            raw_detail |= 1 << 1;
            leaks.set(IdleLeakFlags::SPIM);
        }
        if spi_busy <= ESP32C3_MAX_PIN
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

    if esp_hal::peripherals::APB_SARADC::regs()
        .tsens_ctrl()
        .read()
        .pu()
        .bit_is_set()
    {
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

/// Release a power latch with pad-hold, apply [`SleepPinPlan`], and enter deep sleep.
#[cfg(feature = "rtos")]
pub fn power_off_latch<'d>(
    mut latch: Option<Output<'d>>,
    mut wake_btn: Option<Input<'d>>,
    plan: &SleepPinPlan,
    extra_hold_pins: &[u8],
    mut deep_sleep: DeepSleep,
) -> ! {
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
        let _ = wake_btn.apply_wakeup_config(&WakeupConfig::default().with_low_power_path(true));
    }

    deep_sleep.deep_sleep();
}

/// Hold `latch`, `sd_cs`, `plan.sleep_holds()`, and `extra_hold_pins` across deep sleep,
/// keeping `RTC_FAST` powered (`rtc_fastmem_pd_en = false`), and enter timed deep sleep.
#[cfg(feature = "rtos")]
pub fn enter_timed_deep_sleep<'d>(
    mut latch: Option<Output<'d>>,
    mut sd_cs: Option<Output<'d>>,
    mut wake_btn: Option<Input<'d>>,
    plan: &SleepPinPlan,
    extra_hold_pins: &[u8],
    deep_sleep: DeepSleep,
    sleep_secs: u16,
) -> ! {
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

    if let Some(wake_btn) = wake_btn.as_mut() {
        wake_btn.listen(Event::LowLevel);
        let _ = wake_btn.apply_wakeup_config(&WakeupConfig::default().with_low_power_path(true));
    }

    // SAFETY: `DeepSleep` owns `LPWR<'static>`; consuming it immediately before
    // `lpwr.sleep_deep(...)` (`-> !`) does not alias any concurrent `LowPower` user.
    let _ = deep_sleep;
    let mut lpwr = LowPower::new(unsafe { LPWR::steal() });
    if sleep_secs > 0 {
        let deadline = Instant::now() + Duration::from_secs(u64::from(sleep_secs));
        lpwr.set_wakeup_deadline(deadline);
    }
    let mut sleep_cfg = RtcSleepConfig::deep();
    sleep_cfg.set_rtc_fastmem_pd_en(false);
    lpwr.sleep_deep(sleep_cfg)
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
