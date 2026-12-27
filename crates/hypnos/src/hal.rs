//! Platform-agnostic hardware traits implemented by silicon crates (`hypnos-nrf`, `hypnos-esp`)
//! and board runtimes.

use miser::clocks::CpuClockProfile;
use miser::dormant::IdleAuditReport;
use miser::handoff::{Error, PreparedSleep};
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

/// Terminal retained sleep. Complete hardware preflight before calling
/// [`PreparedSleep::enter`]. On refusal explicitly abort the preparation.
pub trait DeepSleepExecutor {
    fn audit_idle(&self) -> IdleAuditReport;
    fn enter_deep_sleep(
        &mut self,
        prepared: PreparedSleep<'_>,
        extra_preserved_pins: &[u8],
    ) -> Result<core::convert::Infallible, Error>;
}

/// Combined platform interface for CPU clock tiering, idle audits, and sleep-hold pins.
pub trait HypnosPlatform: CpuClockControl {
    fn audit_idle(&self) -> IdleAuditReport;
    fn apply_sleep_holds(&mut self, _plan: &SleepPinPlan) {}
    fn release_sleep_holds(&mut self, _plan: &SleepPinPlan) {}
}
