//! Sleep-clock discovery, tagged-state RC calibration, and active CPU clock-speed tiers.

use crate::retention::{RetentionError, RtcBlockTag, RtcRetentionSlot, RtcWordStorage};
use crate::wake_hooks::{HookSpec, WakePhase, WakeScheduler};

pub const MAX_SLEEP_CLOCK_PPM: u16 = 500;
pub const MIN_SLEEP_CLOCK_PPM: u16 = 1;
pub const RC_CAL_HOOK_ID: u8 = 0;
pub const RTC_CLOCK_PAYLOAD_WORDS: usize = 2;
pub const RTC_CLOCK_RETENTION_WORDS: usize =
    RtcRetentionSlot::<RTC_CLOCK_PAYLOAD_WORDS>::TOTAL_WORDS;
const CLOCK_RETENTION_VERSION: u8 = 1;
const CLOCK_BIT_EXT_XTAL: u32 = 1 << 19;
const CLOCK_BIT_HAS_RC_PERIOD: u32 = 1 << 17;
const CLOCK_PPM_MASK: u32 = 0x03FF;
const CLOCK_VALID_MASK: u32 = CLOCK_BIT_EXT_XTAL | CLOCK_BIT_HAS_RC_PERIOD | CLOCK_PPM_MASK;

#[inline]
pub const fn clamp_sleep_clock_ppm(ppm: u16) -> u16 {
    if ppm == 0 || ppm > MAX_SLEEP_CLOCK_PPM {
        MAX_SLEEP_CLOCK_PPM
    } else {
        ppm
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
#[repr(u8)]
pub enum CpuClockProfile {
    LowMhz = 0,
    HighMhz = 1,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LowFreqClockDiscovery {
    InternalRcOnly {
        accuracy_ppm: u16,
    },
    ProbeExternalXtal32k {
        xtal_accuracy_ppm: u16,
        rc_accuracy_ppm: u16,
    },
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct BoardClocks {
    pub lfclk: LowFreqClockDiscovery,
}

impl BoardClocks {
    pub const fn from_has_ext_xtal32k(has_ext_xtal32k: bool, xtal_ppm: u16) -> Self {
        if has_ext_xtal32k {
            Self {
                lfclk: LowFreqClockDiscovery::ProbeExternalXtal32k {
                    xtal_accuracy_ppm: xtal_ppm,
                    rc_accuracy_ppm: MAX_SLEEP_CLOCK_PPM,
                },
            }
        } else {
            Self {
                lfclk: LowFreqClockDiscovery::InternalRcOnly {
                    accuracy_ppm: MAX_SLEEP_CLOCK_PPM,
                },
            }
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum XtalProbeOutcome {
    Skipped,
    Oscillating,
    TimedOut,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct SleepClockPlan {
    pub uses_ext_xtal32k: bool,
    pub accuracy_ppm: u16,
    pub needs_rc_calibration: bool,
}

pub const fn plan_sleep_clocks(clocks: BoardClocks, probe: XtalProbeOutcome) -> SleepClockPlan {
    match (clocks.lfclk, probe) {
        (
            LowFreqClockDiscovery::ProbeExternalXtal32k {
                xtal_accuracy_ppm, ..
            },
            XtalProbeOutcome::Oscillating,
        ) => SleepClockPlan {
            uses_ext_xtal32k: true,
            accuracy_ppm: clamp_sleep_clock_ppm(xtal_accuracy_ppm),
            needs_rc_calibration: false,
        },
        (
            LowFreqClockDiscovery::ProbeExternalXtal32k {
                rc_accuracy_ppm, ..
            },
            _,
        ) => SleepClockPlan {
            uses_ext_xtal32k: false,
            accuracy_ppm: clamp_sleep_clock_ppm(rc_accuracy_ppm),
            needs_rc_calibration: true,
        },
        (LowFreqClockDiscovery::InternalRcOnly { accuracy_ppm }, _) => SleepClockPlan {
            uses_ext_xtal32k: false,
            accuracy_ppm: clamp_sleep_clock_ppm(accuracy_ppm),
            needs_rc_calibration: true,
        },
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SleepClockState {
    Xtal32k {
        accuracy_ppm: u16,
    },
    InternalRc {
        accuracy_ppm: u16,
        last_cal_period_q19: Option<u32>,
        cal_runs: u32,
    },
}

impl SleepClockState {
    pub const fn from_plan(plan: SleepClockPlan) -> Self {
        if plan.uses_ext_xtal32k {
            Self::Xtal32k {
                accuracy_ppm: clamp_sleep_clock_ppm(plan.accuracy_ppm),
            }
        } else {
            Self::InternalRc {
                accuracy_ppm: clamp_sleep_clock_ppm(plan.accuracy_ppm),
                last_cal_period_q19: None,
                cal_runs: 0,
            }
        }
    }

    pub const fn needs_rc_calibration(&self) -> bool {
        matches!(self, Self::InternalRc { .. })
    }

    pub const fn accuracy_ppm(&self) -> u16 {
        match *self {
            Self::Xtal32k { accuracy_ppm } | Self::InternalRc { accuracy_ppm, .. } => accuracy_ppm,
        }
    }

    pub fn sync_rc_cal_hook<const N: usize>(
        &self,
        sched: &mut WakeScheduler<N>,
        interval_ms: u32,
        budget_us: u32,
    ) -> bool {
        if !self.needs_rc_calibration() {
            return false;
        }
        sched.register(HookSpec {
            id: RC_CAL_HOOK_ID,
            priority: 200,
            phase: WakePhase::Overlap,
            interval_ms,
            budget_us,
            min_radio_headroom_us: 1_500,
            max_overruns: 3,
        })
    }

    pub fn record_rc_cal(&mut self, period_q19: u32) -> bool {
        if period_q19 == 0 {
            return false;
        }
        match self {
            Self::Xtal32k { .. } => false,
            Self::InternalRc {
                last_cal_period_q19,
                cal_runs,
                ..
            } => {
                *last_cal_period_q19 = Some(period_q19);
                *cal_runs = cal_runs.saturating_add(1);
                true
            }
        }
    }

    pub const fn encode_retention_payload(&self) -> [u32; RTC_CLOCK_PAYLOAD_WORDS] {
        match *self {
            Self::Xtal32k { accuracy_ppm } => {
                let ppm = clamp_sleep_clock_ppm(accuracy_ppm) as u32;
                [CLOCK_BIT_EXT_XTAL | (ppm & CLOCK_PPM_MASK), 0u32]
            }
            Self::InternalRc {
                accuracy_ppm,
                last_cal_period_q19,
                ..
            } => {
                let ppm = clamp_sleep_clock_ppm(accuracy_ppm) as u32;
                match last_cal_period_q19 {
                    Some(p) if p != 0 => [CLOCK_BIT_HAS_RC_PERIOD | (ppm & CLOCK_PPM_MASK), p],
                    _ => [ppm & CLOCK_PPM_MASK, 0u32],
                }
            }
        }
    }

    pub fn save_to_storage<S: RtcWordStorage<RTC_CLOCK_RETENTION_WORDS>>(
        &self,
        storage: &mut S,
    ) -> bool {
        let payload = self.encode_retention_payload();
        RtcRetentionSlot::<RTC_CLOCK_PAYLOAD_WORDS>::save_to(
            storage,
            RtcBlockTag::ClockPlan,
            CLOCK_RETENTION_VERSION,
            &payload,
        )
    }

    pub fn load_from_storage<S: RtcWordStorage<RTC_CLOCK_RETENTION_WORDS>>(
        storage: &S,
    ) -> Result<Self, RetentionError> {
        let words = storage.read_words();
        Self::restore_retention(&words)
    }

    pub const fn restore_retention(words: &[u32]) -> Result<Self, RetentionError> {
        let payload = match RtcRetentionSlot::<RTC_CLOCK_PAYLOAD_WORDS>::validate(
            words,
            RtcBlockTag::ClockPlan,
            CLOCK_RETENTION_VERSION,
        ) {
            Ok(p) => p,
            Err(e) => return Err(e),
        };
        let flags = payload[0];
        let period = payload[1];
        if (flags & !CLOCK_VALID_MASK) != 0 {
            return Err(RetentionError::InvalidPayload);
        }
        let raw_ppm = (flags & CLOCK_PPM_MASK) as u16;
        if raw_ppm < MIN_SLEEP_CLOCK_PPM || raw_ppm > MAX_SLEEP_CLOCK_PPM {
            return Err(RetentionError::InvalidPayload);
        }
        let ext_xtal = (flags & CLOCK_BIT_EXT_XTAL) != 0;
        let has_period = (flags & CLOCK_BIT_HAS_RC_PERIOD) != 0;

        if ext_xtal {
            if has_period || period != 0 {
                return Err(RetentionError::InvalidPayload);
            }
            Ok(Self::Xtal32k {
                accuracy_ppm: raw_ppm,
            })
        } else {
            if (has_period && period == 0) || (!has_period && period != 0) {
                return Err(RetentionError::InvalidPayload);
            }
            Ok(Self::InternalRc {
                accuracy_ppm: raw_ppm,
                last_cal_period_q19: if has_period { Some(period) } else { None },
                cal_runs: 0,
            })
        }
    }
}
