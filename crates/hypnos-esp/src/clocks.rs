//! ESP32-C3 low-power clock configuration, `TIMG0` `XTAL32K` oscillation verification,
//! `ClockTree` fallback, and 80/160 MHz PLL CPU divider scaling.

use esp_hal::clock::{
    ll::{rtc_slow_clk_config, BleLpClkConfig, ClockTree, RtcSlowClkConfig},
    ClockConfig, CpuClock,
};
use esp_hal::peripherals::LPWR;
use miser::clocks::{
    BoardClocks, CpuClockProfile, LowFreqClockDiscovery, SleepClockPlan, XtalProbeOutcome,
};

/// Verify via `TIMG0`'s RTC calibration counter whether `XTAL32K` is oscillating
/// in-band (~32.768 kHz against the 40 MHz main crystal) within `timeout_ms`.
#[cfg(feature = "xtal32k")]
pub fn verify_xtal32k_oscillating(timeout_ms: u16) -> bool {
    use esp_hal::peripherals::TIMG0;
    // 8 slow-clock cycles at 32.768 kHz = ~244 us = ~9,765 ticks of 40 MHz XTAL_CLK.
    // Accept +/- ~20% (7,800..=11,800) to reject dead/floating or 136 kHz RC clocks.
    const CAL_CYCLES: u16 = 8;
    const MIN_XTAL_TICKS: u32 = 7_800;
    const MAX_XTAL_TICKS: u32 = 11_800;

    let timg0 = TIMG0::regs();
    timg0.rtccalicfg2().reset();
    // SAFETY: `clk_sel = 2` (XTAL32K_CLK) and `CAL_CYCLES = 8` are valid hardware encodings.
    timg0.rtccalicfg().modify(|_, w| unsafe {
        w.rtc_cali_start_cycling().clear_bit();
        w.rtc_cali_clk_sel().bits(2);
        w.rtc_cali_max().bits(CAL_CYCLES);
        w.rtc_cali_start().clear_bit()
    });
    timg0
        .rtccalicfg()
        .modify(|_, w| w.rtc_cali_start().set_bit());

    let wait_us = u32::from(timeout_ms.max(1)).saturating_mul(1_000);
    let mut elapsed_us = 0u32;
    while !timg0.rtccalicfg().read().rtc_cali_rdy().bit_is_set() {
        if elapsed_us >= wait_us {
            timg0
                .rtccalicfg()
                .modify(|_, w| w.rtc_cali_start().clear_bit());
            return false;
        }
        esp_rom_sys::rom::ets_delay_us(50);
        elapsed_us = elapsed_us.saturating_add(50);
    }
    let ticks = timg0.rtccalicfg1().read().rtc_cali_value().bits();
    (MIN_XTAL_TICKS..=MAX_XTAL_TICKS).contains(&ticks)
}

/// Build a low-power ESP32-C3 [`ClockConfig`] from raw crystal & BLE LP clock flags.
pub fn low_power_clock_config_raw(uses_ext_xtal32k: bool, ble_uses_main_xtal: bool) -> ClockConfig {
    let mut cfg = ClockConfig::from(CpuClock::max());
    #[cfg(feature = "xtal32k")]
    if uses_ext_xtal32k {
        cfg.rtc_slow_clk = Some(RtcSlowClkConfig::Xtal32k);
        cfg.ble_lp_clk = Some(BleLpClkConfig::RtcSlow);
        return cfg;
    }
    let _ = uses_ext_xtal32k;
    cfg.rtc_slow_clk = Some(RtcSlowClkConfig::RcSlow);
    cfg.ble_lp_clk = Some(if ble_uses_main_xtal {
        BleLpClkConfig::Xtal
    } else {
        BleLpClkConfig::RtcSlow
    });
    cfg
}

/// Build a low-power ESP32-C3 [`ClockConfig`] for an authoritative [`SleepClockPlan`].
pub fn low_power_clock_config_for_plan(
    plan: SleepClockPlan,
    ble_uses_main_xtal: bool,
) -> ClockConfig {
    low_power_clock_config_raw(plan.uses_ext_xtal32k, ble_uses_main_xtal)
}

/// Build a low-power ESP32-C3 clock configuration using `CpuClock::max()` when active and
/// `BleLpClkConfig::Xtal` for accurate BLE modem-sleep timing without a 32.768 kHz crystal.
pub fn low_power_clock_config() -> ClockConfig {
    low_power_clock_config_raw(false, true)
}

/// Detect whether `esp-hal`'s active clock tree is running `RTC_SLOW_CLK` from an
/// oscillating external 32.768 kHz crystal (`XTAL32K`, `LPWR.CLK_CONF.ANA_CLK_RTC_SEL == 1`).
pub fn detect_clock_tree_xtal32k_raw(
    probe_timeout_ms: u16,
    hf_xtal_ble_lp_fallback: bool,
) -> XtalProbeOutcome {
    let _ = (probe_timeout_ms, hf_xtal_ble_lp_fallback);
    let tree_is_rc = ClockTree::with(|clocks| {
        matches!(
            rtc_slow_clk_config(clocks),
            Some(RtcSlowClkConfig::RcSlow | RtcSlowClkConfig::RcFast)
        )
    });
    let hw_xtal32k_selected = LPWR::regs().clk_conf().read().ana_clk_rtc_sel().bits() == 1;
    if !tree_is_rc && hw_xtal32k_selected {
        #[cfg(feature = "xtal32k")]
        if !verify_xtal32k_oscillating(probe_timeout_ms) {
            ClockTree::with(|clocks| {
                esp_hal::clock::ll::configure_rtc_slow_clk(clocks, RtcSlowClkConfig::RcSlow);
                if hf_xtal_ble_lp_fallback {
                    esp_hal::clock::ll::configure_ble_lp_clk(clocks, BleLpClkConfig::Xtal);
                }
            });
            return XtalProbeOutcome::TimedOut;
        }
        XtalProbeOutcome::Oscillating
    } else {
        XtalProbeOutcome::TimedOut
    }
}

/// Detect `XTAL32K` respecting `BoardClocks` (`InternalRcOnly` returns `Skipped`).
pub fn detect_clock_tree_xtal32k(
    hw: BoardClocks,
    probe_timeout_ms: u16,
    hf_xtal_ble_lp_fallback: bool,
) -> XtalProbeOutcome {
    if matches!(hw.lfclk, LowFreqClockDiscovery::InternalRcOnly { .. }) {
        return XtalProbeOutcome::Skipped;
    }
    detect_clock_tree_xtal32k_raw(probe_timeout_ms, hf_xtal_ble_lp_fallback)
}

/// Switch the CPU divider (`80 MHz` vs `160 MHz` on C3; `80 MHz` vs `240 MHz` on S3)
/// while keeping the 480 MHz PLL and 80 MHz APB live.
pub fn set_awake_cpu_fast(fast: bool) {
    use esp_hal::clock::ll::{
        configure_cpu_pll_div_out, cpu_pll_div_out_config, CpuPllDivOutConfig,
    };
    #[cfg(feature = "esp32s3")]
    let (divider, period_sel, freq_mhz) = if fast {
        (CpuPllDivOutConfig::_240, 2u8, 240u32)
    } else {
        (CpuPllDivOutConfig::_80, 0u8, 80u32)
    };
    #[cfg(not(feature = "esp32s3"))]
    let (divider, period_sel, freq_mhz) = if fast {
        (CpuPllDivOutConfig::_160, 1u8, 160u32)
    } else {
        (CpuPllDivOutConfig::_80, 0u8, 80u32)
    };
    ClockTree::with(|clocks| {
        if cpu_pll_div_out_config(clocks) != Some(divider) {
            // SAFETY: `period_sel` (`0` = 80 MHz, `1` = 160 MHz on C3, `2` = 240 MHz on S3)
            // is a valid `SYSTEM.cpu_per_conf.cpuperiod_sel` encoding with 480 MHz PLL live.
            esp_hal::peripherals::SYSTEM::regs()
                .cpu_per_conf()
                .modify(|_, w| unsafe { w.cpuperiod_sel().bits(period_sel) });
            configure_cpu_pll_div_out(clocks, divider);
            esp_rom_sys::rom::ets_update_cpu_frequency_rom(freq_mhz);
        }
    });
}

/// Switch the CPU divider from a [`CpuClockProfile`].
#[inline]
pub fn set_awake_cpu_speed(profile: CpuClockProfile) {
    set_awake_cpu_fast(matches!(profile, CpuClockProfile::HighMhz));
}

/// Initialize `esp-hal` with [`low_power_clock_config`].
pub fn init_low_power() -> esp_hal::peripherals::Peripherals {
    esp_hal::init(esp_hal::Config::default().with_cpu_clock(low_power_clock_config()))
}
