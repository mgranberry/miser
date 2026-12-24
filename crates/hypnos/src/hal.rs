//! Platform-agnostic hardware traits implemented by silicon crates (`hypnos-nrf`, `hypnos-esp`)
//! and board runtimes.

use miser::clocks::CpuClockProfile;
use miser::dormant::IdleAuditReport;
use miser::sleep_plan::SleepPinPlan;

/// Awake CPU clock divider / frequency tiering control.
pub trait CpuClockControl {
    fn set_cpu_clock(&mut self, profile: CpuClockProfile);
}

/// Optional async internal RC slow-clock period calibrator (returning Q19 ticks).
#[allow(async_fn_in_trait)]
pub trait RcCalibrator {
    async fn measure_rc_period_q19(&mut self) -> Option<u32>;
}

/// Terminal deep-sleep / System OFF executor with pre-sleep idle-leak audit.
pub trait DeepSleepExecutor {
    fn audit_idle(&self) -> IdleAuditReport;
    fn enter_deep_sleep(&mut self, plan: &SleepPinPlan, extra_preserved_pins: &[u8]) -> !;
}

/// Combined platform interface for CPU clock tiering, idle audits, and sleep-hold pins.
pub trait HypnosPlatform: CpuClockControl {
    fn audit_idle(&self) -> IdleAuditReport;
    fn apply_sleep_holds(&mut self, _plan: &SleepPinPlan) {}
    fn release_sleep_holds(&mut self, _plan: &SleepPinPlan) {}
}
