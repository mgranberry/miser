//! nRF52840 GPIO pin control, `DETECT`/`SENSE` wake, sleep holds, latch release,
//! QSPI `0xB9` Deep Power-Down bit-bang, charger helpers, idle-leak audit, System OFF, and resets.

use embassy_nrf::gpio::{Level, Output, OutputDrive, Pin};
use embassy_nrf::pac;
use embassy_nrf::pac::gpio::vals::{Dir, Drive, Input as InputBuf, Pull as PacPull, Sense};
use embassy_nrf::Peri;
use miser::dormant::{IdleAuditReport, IdleLeakFlags};
use miser::sleep_lock::{DeepSleepPermit, DeepSleepWakeContext};
use miser::sleep_plan::{ChargerConfig, PowerLatchMode, SleepHoldPin, SleepPinPlan};

/// Highest valid nRF52840 GPIO number (`P0.00..=P0.31` = `0..=31`, `P1.00..=P1.15` = `32..=47`).
pub const NRF52840_MAX_PIN: u8 = 47;

/// JEDEC Deep Power-Down opcode for external QSPI/SPI NOR flash (e.g., XIAO Sense `P25Q16H`).
const JEDEC_CMD_DEEP_POWER_DOWN: u8 = 0xB9;

/// Adafruit/Seeed nRF52 UF2 bootloader magic value (`DFU_MAGIC_UF2_RESET`).
const DFU_MAGIC_UF2_RESET: u8 = 0x57;

fn gpio_port_and_index(pin: u8) -> Option<(pac::gpio::Gpio, usize)> {
    if pin < 32 {
        Some((pac::P0, pin as usize))
    } else if pin <= NRF52840_MAX_PIN {
        Some((pac::P1, (pin - 32) as usize))
    } else {
        None
    }
}

/// Disconnect a GPIO input buffer and disable pull/sense (zero floating-pin leakage).
pub fn disconnect_pin_input(pin: u8) {
    let Some((port, idx)) = gpio_port_and_index(pin) else {
        return;
    };
    port.pin_cnf(idx).write(|w| {
        w.set_dir(Dir::Input);
        w.set_input(InputBuf::Disconnect);
        w.set_pull(PacPull::Disabled);
        w.set_sense(Sense::Disabled);
    });
}

/// Connect a GPIO as a high-impedance input.
pub fn connect_pin_input(pin: u8) {
    let Some((port, idx)) = gpio_port_and_index(pin) else {
        return;
    };
    port.pin_cnf(idx).write(|w| {
        w.set_dir(Dir::Input);
        w.set_input(InputBuf::Connect);
        w.set_pull(PacPull::Disabled);
        w.set_sense(Sense::Disabled);
    });
}

/// Drive an nRF52840 GPIO (`0..=47`) as a standard push-pull output at `high`.
pub fn drive_pin_level(pin: u8, high: bool) {
    let Some((port, idx)) = gpio_port_and_index(pin) else {
        return;
    };
    let bit = 1u32 << idx;
    if high {
        port.outset().write(|w| w.0 = bit);
    } else {
        port.outclr().write(|w| w.0 = bit);
    }
    port.pin_cnf(idx).write(|w| {
        w.set_dir(Dir::Output);
        w.set_input(InputBuf::Disconnect);
        w.set_pull(PacPull::Disabled);
        w.set_drive(Drive::S0s1);
        w.set_sense(Sense::Disabled);
    });
}

/// Arm GPIO `DETECT`/`SENSE` wakeup on either `P0` (`0..32`) or `P1` (`32..48`)
/// before entering System OFF.
pub fn arm_gpio_sense_wake(pin: u8, active_low: bool) {
    let Some((port, idx)) = gpio_port_and_index(pin) else {
        return;
    };
    let sense = if active_low { Sense::Low } else { Sense::High };
    port.pin_cnf(idx).modify(|w| {
        w.set_dir(Dir::Input);
        w.set_input(InputBuf::Connect);
        w.set_sense(sense);
    });
}

/// Drive every configured sleep-hold entry to its target level before entering System OFF.
pub fn apply_sleep_hold_pins(holds: &[Option<SleepHoldPin>]) {
    for hold in holds.iter().flatten() {
        drive_pin_level(hold.pin, hold.high);
    }
}

/// Release an external power-latch circuit (`HoldPin` or `Dff`) before System OFF.
pub fn release_power_latch(mode: PowerLatchMode) {
    match mode {
        PowerLatchMode::None => {}
        PowerLatchMode::HoldPin { enable_pin, .. } => {
            drive_pin_level(enable_pin, false);
        }
        PowerLatchMode::Dff {
            data_pin,
            clock_pin,
        } => {
            // Clock D=0 into a rising-edge D-flip-flop (e.g., 74AHC1G79).
            drive_pin_level(data_pin, false);
            drive_pin_level(clock_pin, false);
            cortex_m::asm::delay(640); // ~10 µs at 64 MHz
            drive_pin_level(clock_pin, true);
            cortex_m::asm::delay(640);
            drive_pin_level(clock_pin, false);
        }
    }
}

/// Disconnect input buffers and disable pulls/sense on every nRF52840 GPIO not
/// present in `retained_mask` to eliminate floating-pin leakage in System OFF.
pub fn disconnect_unused_gpio_buffers(retained_mask: u64) {
    for pin in 0..=NRF52840_MAX_PIN {
        if (retained_mask & (1u64 << pin)) != 0 {
            continue;
        }
        if let Some((port, idx)) = gpio_port_and_index(pin) {
            port.pin_cnf(idx).write(|w| {
                w.set_dir(Dir::Input);
                w.set_input(InputBuf::Disconnect);
                w.set_pull(PacPull::Disabled);
                w.set_sense(Sense::Disabled);
            });
        }
    }
}

/// Issue JEDEC Deep Power-Down (`0xB9`) to an external SPI/QSPI NOR flash
/// (such as the `P25Q16H` on Seeed XIAO nRF52840 Sense) and park `CSN` HIGH.
pub fn qspi_flash_deep_power_down(
    sck: u8,
    csn: u8,
    io0_mosi: u8,
    io1_miso: u8,
    io2_wp: u8,
    io3_hold: u8,
) {
    drive_pin_level(csn, true);
    drive_pin_level(sck, false);
    drive_pin_level(io0_mosi, false);
    drive_pin_level(io2_wp, true);
    drive_pin_level(io3_hold, true);
    disconnect_pin_input(io1_miso);
    cortex_m::asm::delay(64);
    drive_pin_level(csn, false);
    for bit in (0..8).rev() {
        let high = ((JEDEC_CMD_DEEP_POWER_DOWN >> bit) & 1) != 0;
        drive_pin_level(io0_mosi, high);
        cortex_m::asm::delay(16);
        drive_pin_level(sck, true);
        cortex_m::asm::delay(16);
        drive_pin_level(sck, false);
    }
    cortex_m::asm::delay(16);
    drive_pin_level(csn, true);
    // tDP <= 3 µs on P25Q16H.
    cortex_m::asm::delay(320);
}

/// Build the [`DeepSleepWakeContext`] for nRF52840 System OFF (`max_wake_pin = 47`,
/// `timer_wake_capable = false`, `autonomous_subsys_awake = false`).
///
/// nRF52840 System OFF stops the LFXO RTC and powers down RAM, so `timer_armed == true`
/// always causes [`DeepSleepPermit::try_new`] to fail closed with
/// `Err(DeepSleepDenyReason::TimerWakeUnsupported)`.
#[inline]
pub const fn nrf52840_system_off_context(
    timer_armed: bool,
    allow_power_latch_shutdown: bool,
) -> DeepSleepWakeContext {
    DeepSleepWakeContext {
        max_wake_pin: NRF52840_MAX_PIN,
        timer_wake_capable: false,
        timer_armed,
        autonomous_subsys_awake: false,
        allow_power_latch_shutdown,
    }
}

/// Execute a hardware-agnostic [`SleepPinPlan`] and enter nRF52840 System OFF
/// inside an interrupt-free critical section.
///
/// Type-gated on a [`DeepSleepPermit`] minted from `(&SleepLock, &SleepPinPlan,
/// nrf52840_system_off_context(...))`. Refuses System OFF and returns immediately if
/// `permit.timer_armed()` is `true` (nRF52840 System OFF cannot timer-wake), if USB VBUS
/// is present, or if `plan` has neither an unconditional wake source (`<= 47`) nor a
/// releasable power latch.
pub fn enter_system_off_with_plan(
    permit: DeepSleepPermit,
    plan: &SleepPinPlan,
    extra_preserved_pins: &[u8],
) {
    if permit.timer_armed() {
        return;
    }
    cortex_m::interrupt::free(|_| {
        if usb_vbus_present()
            || !(plan.has_unconditional_external_wake_up_to(NRF52840_MAX_PIN)
                || plan.can_release_power_latch())
        {
            return;
        }
        if let Some(rail) = plan.power_rail {
            drive_pin_level(rail.pin, rail.active_low);
        }
        apply_sleep_hold_pins(plan.sleep_holds());
        for input in plan.wake_inputs().iter().flatten() {
            if input.wake_enabled && input.pin <= NRF52840_MAX_PIN {
                arm_gpio_sense_wake(input.pin, input.inverted);
            }
        }
        release_power_latch(plan.power_latch);
        disconnect_unused_gpio_buffers(plan.retained_pin_mask(extra_preserved_pins));
        enter_system_off();
    });
}

/// Drive the config-resolved charger enable / `HICHG` pin to its active level when configured.
pub fn apply_charger_enable(cfg: ChargerConfig) {
    if let Some(en) = cfg.enable {
        drive_pin_level(en.pin, !en.active_low);
    }
}

/// Sample the config-resolved charger status pin on demand, disconnecting buffer/pull afterward.
pub fn read_charge_state(cfg: ChargerConfig, usb_powered: bool) -> Option<bool> {
    let st = cfg.state?;
    let (port, idx) = gpio_port_and_index(st.pin)?;
    if !usb_powered {
        port.pin_cnf(idx).write(|w| {
            w.set_dir(Dir::Input);
            w.set_input(InputBuf::Disconnect);
            w.set_pull(PacPull::Disabled);
            w.set_sense(Sense::Disabled);
        });
        return Some(false);
    }
    let pull = if st.active_low {
        PacPull::Pullup
    } else {
        PacPull::Pulldown
    };
    port.pin_cnf(idx).write(|w| {
        w.set_dir(Dir::Input);
        w.set_input(InputBuf::Connect);
        w.set_pull(pull);
        w.set_sense(Sense::Disabled);
    });
    cortex_m::asm::delay(640); // ~10 µs pull settle at 64 MHz
    let high = (port.in_().read().0 & (1u32 << idx)) != 0;
    port.pin_cnf(idx).write(|w| {
        w.set_dir(Dir::Input);
        w.set_input(InputBuf::Disconnect);
        w.set_pull(PacPull::Disabled);
        w.set_sense(Sense::Disabled);
    });
    Some(if st.active_low { !high } else { high })
}

/// One-shot hardware register audit of nRF52840 peripherals that can leak
/// steady-state current in System ON idle.
///
/// `raw_detail` bit layout:
/// - `bit 0`: `QSPI`
/// - `bits 1..=4`: `SPIM0..=SPIM3`
/// - `bit 5`: `SAADC`
/// - `bits 6..=7`: `UARTE0..=UARTE1`
/// - `bits 8..=9`: `TWIM0..=TWIM1`
/// - `bits 10..=17`: `GPIOTE.CONFIG[0..=7]` in `Event` mode
/// - `bit 18`: `USBD` enabled while off-VBUS
/// - `bit 19`: `POWER.DCDCEN == 0`
/// - `bit 20`: `CLOCK.HFCLKSTAT` Xtal running while off-VBUS
pub fn audit_idle_peripherals() -> IdleAuditReport {
    let mut leaks = IdleLeakFlags::NONE;
    let mut detail: u32 = 0;

    if pac::QSPI.enable().read().0 != 0 {
        leaks.set(IdleLeakFlags::QSPI | IdleLeakFlags::EXT_FLASH);
        detail |= 1 << 0;
    }
    let spims = [
        pac::SPIM0.enable().read().0,
        pac::SPIM1.enable().read().0,
        pac::SPIM2.enable().read().0,
        pac::SPIM3.enable().read().0,
    ];
    for (i, en) in spims.into_iter().enumerate() {
        if en != 0 {
            leaks.set(IdleLeakFlags::SPIM);
            detail |= 1 << (1 + i);
        }
    }
    if pac::SAADC.enable().read().0 != 0 {
        leaks.set(IdleLeakFlags::SAADC);
        detail |= 1 << 5;
    }
    if pac::UARTE0.enable().read().0 != 0 {
        leaks.set(IdleLeakFlags::UARTE);
        detail |= 1 << 6;
    }
    if pac::UARTE1.enable().read().0 != 0 {
        leaks.set(IdleLeakFlags::UARTE);
        detail |= 1 << 7;
    }
    if pac::TWIM0.enable().read().0 != 0 {
        leaks.set(IdleLeakFlags::TWIM);
        detail |= 1 << 8;
    }
    if pac::TWIM1.enable().read().0 != 0 {
        leaks.set(IdleLeakFlags::TWIM);
        detail |= 1 << 9;
    }
    let mut ch = 0usize;
    while ch < 8 {
        if (pac::GPIOTE.config(ch).read().0 & 0x3) == 1 {
            leaks.set(IdleLeakFlags::GPIO_HIGH_ACC);
            detail |= 1 << (10 + ch);
        }
        ch += 1;
    }
    let vbus = usb_vbus_present();
    if !vbus && pac::USBD.enable().read().0 != 0 {
        leaks.set(IdleLeakFlags::POWER_OR_CLOCK);
        detail |= 1 << 18;
    }
    if (pac::POWER.dcdcen().read().0 & 1) == 0 {
        leaks.set(IdleLeakFlags::POWER_OR_CLOCK);
        detail |= 1 << 19;
    }
    let hf = pac::CLOCK.hfclkstat().read().0;
    if !vbus && (hf & (1 << 16)) != 0 && (hf & 1) != 0 {
        leaks.set(IdleLeakFlags::POWER_OR_CLOCK);
        detail |= 1 << 20;
    }

    IdleAuditReport::with_raw_detail(leaks, detail)
}

/// Park an output pin driven HIGH.
pub fn park_pin_high<'d, P: Pin>(pin: Peri<'d, P>) -> Output<'d> {
    Output::new(pin, Level::High, OutputDrive::Standard)
}

/// Park an output pin driven LOW.
pub fn park_pin_low<'d, P: Pin>(pin: Peri<'d, P>) -> Output<'d> {
    Output::new(pin, Level::Low, OutputDrive::Standard)
}

/// Returns `true` when USB VBUS is detected on nRF52840 (`POWER.USBREGSTATUS`).
pub fn usb_vbus_present() -> bool {
    pac::POWER.usbregstatus().read().vbusdetect()
}

/// Disable RAM retention across all 9 nRF52840 RAM blocks before System OFF.
pub fn disable_system_off_ram_retention() {
    const RAM_RETENTION_MASK: u32 = 0x003F_0000;
    for block in 0..9 {
        pac::POWER
            .ram(block)
            .powerclr()
            .write(|w| w.0 = RAM_RETENTION_MASK);
    }
}

/// Enter nRF52840 System OFF deep sleep (~0.4 µA with RAM retention disabled). Does not return.
pub fn enter_system_off() -> ! {
    disable_system_off_ram_retention();
    embassy_nrf::power::set_system_off();
    loop {
        cortex_m::asm::wfe();
    }
}

/// Trigger a clean Cortex-M software system reset (`SCB->AIRCR.SYSRESETREQ`).
pub fn reboot() -> ! {
    cortex_m::peripheral::SCB::sys_reset()
}

/// Write `DFU_MAGIC_UF2_RESET` (`0x57`) to `POWER.GPREGRET` and reset into the UF2 bootloader.
pub fn enter_uf2_bootloader() -> ! {
    pac::POWER
        .gpregret()
        .write(|w| w.set_gpregret(DFU_MAGIC_UF2_RESET));
    reboot()
}
