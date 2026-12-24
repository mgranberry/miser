//! nRF52840 DCDC, bounded pre-Embassy `LFXO` probe, `LFRC` fallback, and optional MPSL
//! LFCLK configuration translation.

use embassy_nrf::config::{Config, DcdcConfig, HfclkSource, LfclkSource};
use embassy_nrf::interrupt::Priority;
use embassy_nrf::pac;
use embassy_nrf::pac::power::vals::Mainregstatus;
use miser::clocks::{
    plan_sleep_clocks, BoardClocks, LowFreqClockDiscovery, SleepClockPlan, XtalProbeOutcome,
};

/// Returns `true` when the nRF52840 is powered in high-voltage mode (`VDDH`,
/// `POWER.MAINREGSTATUS == High`), indicating REG0 (`DCDCEN0`) is active.
pub fn is_high_voltage_vddh() -> bool {
    pac::POWER.mainregstatus().read().mainregstatus() == Mainregstatus::High
}

/// Build a low-power `embassy_nrf::Config` with `DCDCEN` (`reg1`) enabled,
/// caller-selected `DCDCEN0` (`reg0`), and interrupt priorities placed below
/// `nrf-mpsl` / `nrf-802154` low-priority IRQs (`Priority::P4`).
pub fn init_low_power_config_with_reg0(enable_reg0: bool) -> Config {
    let mut cfg = Config::default();
    cfg.dcdc = DcdcConfig {
        reg0: enable_reg0,
        reg0_voltage: None,
        reg1: true,
    };
    cfg.time_interrupt_priority = Priority::P5;
    cfg.gpiote_interrupt_priority = Priority::P5;
    cfg
}

/// Build a low-power `embassy_nrf::Config`, enabling `DCDCEN0` (`reg0`) only
/// when `POWER.MAINREGSTATUS` reports high-voltage `VDDH` mode.
pub fn init_low_power_config() -> Config {
    init_low_power_config_with_reg0(is_high_voltage_vddh())
}

/// Map a boolean crystal selection to `embassy_nrf::config::LfclkSource`.
#[inline]
pub const fn embassy_lfclk_source_raw(uses_ext_xtal32k: bool) -> LfclkSource {
    if uses_ext_xtal32k {
        LfclkSource::ExternalXtal
    } else {
        LfclkSource::InternalRC
    }
}

/// Map an authoritative [`SleepClockPlan`] to `embassy_nrf::config::LfclkSource`.
#[inline]
pub const fn embassy_lfclk_source(plan: SleepClockPlan) -> LfclkSource {
    embassy_lfclk_source_raw(plan.uses_ext_xtal32k)
}

/// Probe the external 32.768 kHz LFCLK crystal (`LFXO` on `P0.00`/`P0.01`) with a
/// bounded timeout *before* `embassy_nrf::init` runs (`OD-195`).
///
/// `embassy_nrf::init` spins forever without a timeout when `LfclkSource::ExternalXtal`
/// is requested on a board with an absent or faulty crystal. Probing here guarantees
/// crystal-less boards fall back deterministically to `LFRC` (`InternalRC`).
pub fn probe_lfclk_xtal(timeout_ms: u16) -> XtalProbeOutcome {
    let clk = pac::CLOCK;
    let stat = clk.lfclkstat().read();
    if stat.state() && stat.src() == pac::clock::vals::Lfclksrc::Xtal {
        return XtalProbeOutcome::Oscillating;
    }
    if stat.state() {
        clk.tasks_lfclkstop().write_value(1);
        for _ in 0..1_000 {
            if !clk.lfclkstat().read().state() {
                break;
            }
            cortex_m::asm::nop();
        }
    }
    clk.lfclksrc()
        .write(|w| w.set_src(pac::clock::vals::Lfclksrc::Xtal));
    clk.events_lfclkstarted().write_value(0);
    clk.tasks_lfclkstart().write_value(1);

    let wait_ms = timeout_ms.max(1);
    for _ in 0..wait_ms {
        if clk.events_lfclkstarted().read() != 0 {
            break;
        }
        // nRF52840 boots on 64 MHz HFINT: ~64,000 cycles per millisecond.
        cortex_m::asm::delay(64_000);
    }

    if clk.events_lfclkstarted().read() != 0
        && clk.lfclkstat().read().src() == pac::clock::vals::Lfclksrc::Xtal
    {
        XtalProbeOutcome::Oscillating
    } else {
        clk.tasks_lfclkstop().write_value(1);
        clk.events_lfclkstarted().write_value(0);
        clk.lfclksrc()
            .write(|w| w.set_src(pac::clock::vals::Lfclksrc::Rc));
        XtalProbeOutcome::TimedOut
    }
}

/// Detect the active nRF52840 LFCLK source from `CLOCK.LFCLKSTAT` (`OD-195`).
pub fn detect_active_lfclk() -> XtalProbeOutcome {
    let stat = pac::CLOCK.lfclkstat().read();
    if stat.state() && stat.src() == pac::clock::vals::Lfclksrc::Xtal {
        XtalProbeOutcome::Oscillating
    } else {
        XtalProbeOutcome::TimedOut
    }
}

/// Probe [`BoardClocks`] with a bounded timeout and build a low-power
/// `embassy_nrf::Config` + authoritative [`SleepClockPlan`], keeping `HFCLK` on
/// `Internal` so MPSL remains the sole owner of HFXO (`OD-195`).
pub fn init_low_power_config_with_clocks(
    hw: BoardClocks,
    probe_timeout_ms: u16,
) -> (Config, SleepClockPlan) {
    let probe = match hw.lfclk {
        LowFreqClockDiscovery::InternalRcOnly { .. } => XtalProbeOutcome::Skipped,
        LowFreqClockDiscovery::ProbeExternalXtal32k { .. } => probe_lfclk_xtal(probe_timeout_ms),
    };
    let plan = plan_sleep_clocks(hw, probe);
    let mut cfg = init_low_power_config();
    cfg.lfclk_source = embassy_lfclk_source(plan);
    cfg.hfclk_source = HfclkSource::Internal;
    (cfg, plan)
}

/// Translate raw crystal selection + accuracy ppm into `nrf_mpsl`'s LFCLK configuration
/// (`MPSL_CLOCK_LF_SRC_XTAL` vs `MPSL_CLOCK_LF_SRC_RC` with periodic calibration).
#[cfg(feature = "mpsl")]
pub const fn mpsl_lfclk_config_raw(
    uses_ext_xtal32k: bool,
    accuracy_ppm: u16,
    skip_wait_lfclk_started: bool,
) -> nrf_mpsl::raw::mpsl_clock_lfclk_cfg_t {
    if uses_ext_xtal32k {
        nrf_mpsl::raw::mpsl_clock_lfclk_cfg_t {
            source: nrf_mpsl::raw::MPSL_CLOCK_LF_SRC_XTAL as u8,
            rc_ctiv: 0,
            rc_temp_ctiv: 0,
            accuracy_ppm,
            skip_wait_lfclk_started,
        }
    } else {
        // Nordic recommended LFRC calibration cadence: 16 * 0.25 s = 4 s interval,
        // calibrate every 2 intervals if temperature changed >= 0.5 C.
        nrf_mpsl::raw::mpsl_clock_lfclk_cfg_t {
            source: nrf_mpsl::raw::MPSL_CLOCK_LF_SRC_RC as u8,
            rc_ctiv: 16,
            rc_temp_ctiv: 2,
            accuracy_ppm,
            skip_wait_lfclk_started,
        }
    }
}

/// Translate an authoritative [`SleepClockPlan`] into `nrf_mpsl`'s LFCLK configuration.
#[cfg(feature = "mpsl")]
pub const fn mpsl_lfclk_config(
    plan: SleepClockPlan,
    skip_wait_lfclk_started: bool,
) -> nrf_mpsl::raw::mpsl_clock_lfclk_cfg_t {
    mpsl_lfclk_config_raw(
        plan.uses_ext_xtal32k,
        plan.accuracy_ppm,
        skip_wait_lfclk_started,
    )
}
