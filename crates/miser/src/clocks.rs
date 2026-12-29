//! Sleep-clock discovery, BLE sleep-clock fallback (`OD-139`), tagged-state RC calibration,
//! [`RtcClockRetention`] (`RtcStorable`), [`BleIdlePolicy`], and active CPU clock-speed tiers.

use crate::retention::{
    RetentionError, RtcBlockTag, RtcRetentionSlot, RtcStorable, RtcWordStorage,
};
use crate::rtc_margin::{RC_CALIBRATED_FLOOR_PPM, RC_STOCK_FALLBACK_PPM};
use crate::wake_hooks::{HookSpec, WakePhase, WakeScheduler};

/// Default conservative crystal accuracy in ppm when no board-specific value is provided.
pub const DEFAULT_XTAL32K_PPM: u32 = 50;

/// Oscillator stability hierarchy ordered from lowest (`Unknown`) to highest (`Xtal32k`).
///
/// Used for clock-tier phase-pull dominance (`Xtal32k > CalibratedRc > UncalibratedRc > Unknown`)
/// and fail-closed schedule recovery across deep sleep (`HYP-11`).
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
#[repr(u8)]
pub enum ClockQualityTier {
    /// Clock continuity or source is unknown; schedules fail closed to discovery/resync.
    Unknown = 0,
    /// Uncalibrated internal RC oscillator (worst-case stock fallback ppm).
    UncalibratedRc = 1,
    /// Periodically calibrated internal RC oscillator (bounded drift envelope).
    CalibratedRc = 2,
    /// External 32.768 kHz crystal (`XTAL32K` / `LFXO`).
    Xtal32k = 3,
}

impl ClockQualityTier {
    /// Decode a raw wire/retention byte into a [`ClockQualityTier`].
    #[inline]
    pub const fn from_raw(raw: u8) -> Option<Self> {
        match raw {
            0 => Some(Self::Unknown),
            1 => Some(Self::UncalibratedRc),
            2 => Some(Self::CalibratedRc),
            3 => Some(Self::Xtal32k),
            _ => None,
        }
    }

    /// Raw `u8` discriminant (`0..=3`).
    #[inline]
    pub const fn raw(self) -> u8 {
        self as u8
    }

    /// Returns `true` when the oscillator tier is known (`!= Unknown`).
    #[inline]
    pub const fn is_known(self) -> bool {
        !matches!(self, Self::Unknown)
    }

    /// Returns `true` iff `self` is strictly higher stability than `other`.
    #[inline]
    pub const fn dominates(self, other: Self) -> bool {
        (self as u8) > (other as u8)
    }

    /// Conservative default accuracy in ppm for this oscillator tier.
    #[inline]
    pub const fn default_ppm(self) -> u32 {
        match self {
            Self::Xtal32k => DEFAULT_XTAL32K_PPM,
            Self::CalibratedRc => RC_CALIBRATED_FLOOR_PPM,
            Self::UncalibratedRc | Self::Unknown => RC_STOCK_FALLBACK_PPM,
        }
    }

    /// Maximum bounded frequency-trim magnitude (`±max_ppm`) permitted for this oscillator tier.
    ///
    /// Returns `0` for [`Self::Unknown`] so unverified clocks can never learn or apply a trim.
    #[inline]
    pub const fn max_ppm(self) -> u32 {
        match self {
            Self::Unknown => 0,
            Self::Xtal32k => DEFAULT_XTAL32K_PPM,
            Self::CalibratedRc => RC_CALIBRATED_FLOOR_PPM,
            Self::UncalibratedRc => RC_STOCK_FALLBACK_PPM,
        }
    }
}

/// Maximum Bluetooth Core Specification sleep clock accuracy (SCA) in ppm.
pub const MAX_SLEEP_CLOCK_PPM: u16 = 500;
/// Minimum non-zero sleep clock accuracy (SCA) in ppm.
pub const MIN_SLEEP_CLOCK_PPM: u16 = 1;
pub const RC_CAL_HOOK_ID: u8 = 0;
pub const RTC_CLOCK_PAYLOAD_WORDS: usize = 2;
pub const RTC_CLOCK_RETENTION_WORDS: usize =
    RtcRetentionSlot::<RTC_CLOCK_PAYLOAD_WORDS>::TOTAL_WORDS;
const CLOCK_RETENTION_VERSION: u8 = 1;
const CLOCK_BIT_EXT_XTAL: u32 = 1 << 19;
const CLOCK_BIT_HF_FALLBACK: u32 = 1 << 18;
const CLOCK_BIT_HAS_RC_PERIOD: u32 = 1 << 17;
const CLOCK_PPM_MASK: u32 = 0x03FF;
const CLOCK_VALID_MASK: u32 =
    CLOCK_BIT_EXT_XTAL | CLOCK_BIT_HF_FALLBACK | CLOCK_BIT_HAS_RC_PERIOD | CLOCK_PPM_MASK;

/// Clamp a raw clock accuracy value into the legal BLE SCA range (`1..=500` ppm).
/// A zero input is treated as unspecified and fails safe to [`MAX_SLEEP_CLOCK_PPM`].
#[inline]
pub const fn clamp_sleep_clock_ppm(ppm: u16) -> u16 {
    if ppm == 0 || ppm > MAX_SLEEP_CLOCK_PPM {
        MAX_SLEEP_CLOCK_PPM
    } else {
        ppm
    }
}

/// Normalize a raw RC accuracy value without clamping values above `500 ppm`
/// (preserving measured RC drift such as `OD-139` `631 ppm` / `3145 ppm`), while
/// failing safe to [`MAX_SLEEP_CLOCK_PPM`] if `0`.
#[inline]
const fn normalize_raw_rc_ppm(ppm: u16) -> u16 {
    if ppm == 0 {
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

/// Selected RTC slow / low-frequency system clock source.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RtcSlowClockChoice {
    /// External 32.768 kHz crystal (`XTAL32K` / `LFXO`).
    ExternalXtal32k,
    /// Internal RC oscillator (`RC_SLOW` / `LFRC`).
    InternalRc,
}

/// Selected BLE modem-sleep / low-power clock source.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BleSleepClockChoice {
    /// External 32.768 kHz crystal (lowest sleep current, tightest RX window, no RC cal).
    ExternalXtal32k { accuracy_ppm: u16 },
    /// Main HF crystal divided down for BLE LP clock (e.g., ESP32 without 32 kHz XTAL,
    /// or whenever internal RC accuracy exceeds the 500 ppm BLE Core Spec SCA ceiling).
    MainXtalDivided,
    /// Internal RC oscillator with periodic calibration (`<= 500 ppm` BLE SCA, e.g. nRF52 LFRC).
    InternalRc { accuracy_ppm: u16 },
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LowFreqClockDiscovery {
    InternalRcOnly {
        /// Raw worst-case internal RC accuracy in ppm (not clamped to 500 ppm;
        /// values `> 500` force BLE onto [`BleSleepClockChoice::MainXtalDivided`]).
        accuracy_ppm: u16,
    },
    ProbeExternalXtal32k {
        xtal_accuracy_ppm: u16,
        /// Raw fallback internal RC accuracy in ppm (not clamped to 500 ppm).
        rc_accuracy_ppm: u16,
    },
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct BoardClocks {
    pub lfclk: LowFreqClockDiscovery,
    /// True if the SoC prefers dividing its main HF crystal as the BLE low-power clock
    /// whenever no external 32.768 kHz crystal is active (e.g., ESP32 `BleLpClkConfig::Xtal`).
    pub hf_xtal_ble_lp_fallback: bool,
}

impl BoardClocks {
    pub const fn from_has_ext_xtal32k(has_ext_xtal32k: bool, xtal_ppm: u16) -> Self {
        if has_ext_xtal32k {
            Self {
                lfclk: LowFreqClockDiscovery::ProbeExternalXtal32k {
                    xtal_accuracy_ppm: xtal_ppm,
                    rc_accuracy_ppm: MAX_SLEEP_CLOCK_PPM,
                },
                hf_xtal_ble_lp_fallback: false,
            }
        } else {
            Self {
                lfclk: LowFreqClockDiscovery::InternalRcOnly {
                    accuracy_ppm: MAX_SLEEP_CLOCK_PPM,
                },
                hf_xtal_ble_lp_fallback: false,
            }
        }
    }

    /// Return a copy of `self` with `hf_xtal_ble_lp_fallback` set.
    #[inline]
    pub const fn with_hf_xtal_fallback(mut self, enabled: bool) -> Self {
        self.hf_xtal_ble_lp_fallback = enabled;
        self
    }

    /// Return the unclamped fallback internal RC accuracy in ppm (defaulting `0` to `500`).
    #[inline]
    pub const fn rc_accuracy_ppm(self) -> u16 {
        match self.lfclk {
            LowFreqClockDiscovery::InternalRcOnly { accuracy_ppm } => {
                normalize_raw_rc_ppm(accuracy_ppm)
            }
            LowFreqClockDiscovery::ProbeExternalXtal32k {
                rc_accuracy_ppm, ..
            } => normalize_raw_rc_ppm(rc_accuracy_ppm),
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
    pub rtc_slow_clock: RtcSlowClockChoice,
    pub ble_sleep_clock: BleSleepClockChoice,
    /// Unclamped low-frequency clock accuracy in ppm (e.g., `631` or `3145` for measured RC).
    pub accuracy_ppm: u16,
    /// Effective BLE sleep clock accuracy in ppm (`1..=500`, per Bluetooth Core Spec SCA).
    pub ble_sca_ppm: u16,
    pub needs_rc_calibration: bool,
}

impl SleepClockPlan {
    /// Returns `true` when the external 32.768 kHz crystal is the active low-frequency clock.
    #[inline]
    pub const fn is_external_xtal(self) -> bool {
        self.uses_ext_xtal32k
    }

    /// Map this plan and calibration status to a [`ClockQualityTier`].
    #[inline]
    pub const fn clock_quality_tier(self, rc_calibrated: bool) -> ClockQualityTier {
        if self.uses_ext_xtal32k {
            ClockQualityTier::Xtal32k
        } else if rc_calibrated {
            ClockQualityTier::CalibratedRc
        } else {
            ClockQualityTier::UncalibratedRc
        }
    }

    /// Deterministic fallback plan when an external 32.768 kHz crystal fails at runtime.
    #[inline]
    pub const fn fallback_to_internal_rc(
        self,
        rc_accuracy_ppm: u16,
        hf_xtal_ble_lp_fallback: bool,
    ) -> Self {
        let raw_rc = normalize_raw_rc_ppm(rc_accuracy_ppm);
        let sca = clamp_sleep_clock_ppm(raw_rc);
        let ble_sleep_clock = if hf_xtal_ble_lp_fallback || raw_rc > MAX_SLEEP_CLOCK_PPM {
            BleSleepClockChoice::MainXtalDivided
        } else {
            BleSleepClockChoice::InternalRc { accuracy_ppm: sca }
        };
        Self {
            uses_ext_xtal32k: false,
            rtc_slow_clock: RtcSlowClockChoice::InternalRc,
            ble_sleep_clock,
            accuracy_ppm: raw_rc,
            ble_sca_ppm: sca,
            needs_rc_calibration: true,
        }
    }
}

pub const fn plan_sleep_clocks(clocks: BoardClocks, probe: XtalProbeOutcome) -> SleepClockPlan {
    match (clocks.lfclk, probe) {
        (
            LowFreqClockDiscovery::ProbeExternalXtal32k {
                xtal_accuracy_ppm, ..
            },
            XtalProbeOutcome::Oscillating,
        ) => {
            let sca = clamp_sleep_clock_ppm(xtal_accuracy_ppm);
            SleepClockPlan {
                uses_ext_xtal32k: true,
                rtc_slow_clock: RtcSlowClockChoice::ExternalXtal32k,
                ble_sleep_clock: BleSleepClockChoice::ExternalXtal32k { accuracy_ppm: sca },
                accuracy_ppm: sca,
                ble_sca_ppm: sca,
                needs_rc_calibration: false,
            }
        }
        (lfclk, _) => {
            let raw_rc = match lfclk {
                LowFreqClockDiscovery::InternalRcOnly { accuracy_ppm } => {
                    normalize_raw_rc_ppm(accuracy_ppm)
                }
                LowFreqClockDiscovery::ProbeExternalXtal32k {
                    rc_accuracy_ppm, ..
                } => normalize_raw_rc_ppm(rc_accuracy_ppm),
            };
            let sca = clamp_sleep_clock_ppm(raw_rc);
            let ble_sleep_clock = if clocks.hf_xtal_ble_lp_fallback || raw_rc > MAX_SLEEP_CLOCK_PPM
            {
                BleSleepClockChoice::MainXtalDivided
            } else {
                BleSleepClockChoice::InternalRc { accuracy_ppm: sca }
            };
            SleepClockPlan {
                uses_ext_xtal32k: false,
                rtc_slow_clock: RtcSlowClockChoice::InternalRc,
                ble_sleep_clock,
                accuracy_ppm: raw_rc,
                ble_sca_ppm: sca,
                needs_rc_calibration: true,
            }
        }
    }
}

/// Retained sleep-clock snapshot implementing [`RtcStorable`] (`TAG = CLOCK_PLAN`,
/// `VERSION = 1`, `PAYLOAD_WORDS = 2`, zero stack scratch).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct RtcClockRetention {
    pub plan: SleepClockPlan,
    /// Last calibrated Q19 RC slow-clock period (`Some` only when `plan` uses `InternalRc`).
    pub last_rc_period_q19: Option<u32>,
}

impl RtcClockRetention {
    /// Construct a retention snapshot, scrubbing any RC period when running on `ExternalXtal32k`
    /// or if `period == 0`.
    pub const fn new(plan: SleepClockPlan, last_rc_period_q19: Option<u32>) -> Self {
        let period = match (plan.uses_ext_xtal32k, last_rc_period_q19) {
            (false, Some(p)) if p != 0 => Some(p),
            _ => None,
        };
        Self {
            plan,
            last_rc_period_q19: period,
        }
    }

    /// Encode `plan` and `last_rc_period_q19` into the 2-word RTC payload.
    pub const fn encode_payload(
        plan: SleepClockPlan,
        last_rc_period_q19: Option<u32>,
    ) -> [u32; RTC_CLOCK_PAYLOAD_WORDS] {
        let ext_xtal = plan.uses_ext_xtal32k;
        let hf_fallback = matches!(plan.ble_sleep_clock, BleSleepClockChoice::MainXtalDivided);
        let (has_period, period_word) = match (ext_xtal, last_rc_period_q19) {
            (false, Some(p)) if p != 0 => (true, p),
            _ => (false, 0),
        };
        let sca = clamp_sleep_clock_ppm(plan.ble_sca_ppm) as u32;
        let w0 = if ext_xtal { CLOCK_BIT_EXT_XTAL } else { 0 }
            | if hf_fallback {
                CLOCK_BIT_HF_FALLBACK
            } else {
                0
            }
            | if has_period {
                CLOCK_BIT_HAS_RC_PERIOD
            } else {
                0
            }
            | (sca & CLOCK_PPM_MASK);
        [w0, period_word]
    }

    /// Decode and validate the 2-word RTC payload.
    pub const fn decode_payload(w0: u32, period_word: u32) -> Result<Self, RetentionError> {
        if (w0 & !CLOCK_VALID_MASK) != 0 {
            return Err(RetentionError::InvalidPayload);
        }
        let sca_raw = (w0 & CLOCK_PPM_MASK) as u16;
        if sca_raw < MIN_SLEEP_CLOCK_PPM || sca_raw > MAX_SLEEP_CLOCK_PPM {
            return Err(RetentionError::InvalidPayload);
        }
        let ext_xtal = (w0 & CLOCK_BIT_EXT_XTAL) != 0;
        let hf_fallback = (w0 & CLOCK_BIT_HF_FALLBACK) != 0;
        let has_period = (w0 & CLOCK_BIT_HAS_RC_PERIOD) != 0;

        if ext_xtal {
            if hf_fallback || has_period || period_word != 0 {
                return Err(RetentionError::InvalidPayload);
            }
            Ok(Self {
                plan: SleepClockPlan {
                    uses_ext_xtal32k: true,
                    rtc_slow_clock: RtcSlowClockChoice::ExternalXtal32k,
                    ble_sleep_clock: BleSleepClockChoice::ExternalXtal32k {
                        accuracy_ppm: sca_raw,
                    },
                    accuracy_ppm: sca_raw,
                    ble_sca_ppm: sca_raw,
                    needs_rc_calibration: false,
                },
                last_rc_period_q19: None,
            })
        } else {
            if (has_period && period_word == 0) || (!has_period && period_word != 0) {
                return Err(RetentionError::InvalidPayload);
            }
            let ble_sleep_clock = if hf_fallback {
                BleSleepClockChoice::MainXtalDivided
            } else {
                BleSleepClockChoice::InternalRc {
                    accuracy_ppm: sca_raw,
                }
            };
            Ok(Self {
                plan: SleepClockPlan {
                    uses_ext_xtal32k: false,
                    rtc_slow_clock: RtcSlowClockChoice::InternalRc,
                    ble_sleep_clock,
                    accuracy_ppm: sca_raw,
                    ble_sca_ppm: sca_raw,
                    needs_rc_calibration: true,
                },
                last_rc_period_q19: if has_period { Some(period_word) } else { None },
            })
        }
    }
}

impl RtcStorable for RtcClockRetention {
    const TAG: RtcBlockTag = RtcBlockTag::CLOCK_PLAN;
    const VERSION: u8 = CLOCK_RETENTION_VERSION;
    const PAYLOAD_WORDS: usize = RTC_CLOCK_PAYLOAD_WORDS;

    #[inline]
    fn payload_word(&self, idx: usize) -> u32 {
        let payload = Self::encode_payload(self.plan, self.last_rc_period_q19);
        match idx {
            0 => payload[0],
            1 => payload[1],
            _ => 0,
        }
    }

    fn decode_from_words(read_word: impl Fn(usize) -> u32) -> Result<Self, RetentionError> {
        Self::decode_payload(read_word(0), read_word(1))
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SleepClockState {
    Xtal32k {
        accuracy_ppm: u16,
    },
    InternalRc {
        accuracy_ppm: u16,
        ble_uses_main_xtal: bool,
        last_cal_period_q19: Option<u32>,
        cal_runs: u32,
    },
}

impl SleepClockState {
    pub const fn from_plan(plan: SleepClockPlan) -> Self {
        if plan.uses_ext_xtal32k {
            Self::Xtal32k {
                accuracy_ppm: clamp_sleep_clock_ppm(plan.ble_sca_ppm),
            }
        } else {
            Self::InternalRc {
                accuracy_ppm: normalize_raw_rc_ppm(plan.accuracy_ppm),
                ble_uses_main_xtal: matches!(
                    plan.ble_sleep_clock,
                    BleSleepClockChoice::MainXtalDivided
                ),
                last_cal_period_q19: None,
                cal_runs: 0,
            }
        }
    }

    pub const fn plan(&self) -> SleepClockPlan {
        match *self {
            Self::Xtal32k { accuracy_ppm } => {
                let sca = clamp_sleep_clock_ppm(accuracy_ppm);
                SleepClockPlan {
                    uses_ext_xtal32k: true,
                    rtc_slow_clock: RtcSlowClockChoice::ExternalXtal32k,
                    ble_sleep_clock: BleSleepClockChoice::ExternalXtal32k { accuracy_ppm: sca },
                    accuracy_ppm: sca,
                    ble_sca_ppm: sca,
                    needs_rc_calibration: false,
                }
            }
            Self::InternalRc {
                accuracy_ppm,
                ble_uses_main_xtal,
                ..
            } => {
                let raw_rc = normalize_raw_rc_ppm(accuracy_ppm);
                let sca = clamp_sleep_clock_ppm(raw_rc);
                let ble_sleep_clock = if ble_uses_main_xtal || raw_rc > MAX_SLEEP_CLOCK_PPM {
                    BleSleepClockChoice::MainXtalDivided
                } else {
                    BleSleepClockChoice::InternalRc { accuracy_ppm: sca }
                };
                SleepClockPlan {
                    uses_ext_xtal32k: false,
                    rtc_slow_clock: RtcSlowClockChoice::InternalRc,
                    ble_sleep_clock,
                    accuracy_ppm: raw_rc,
                    ble_sca_ppm: sca,
                    needs_rc_calibration: true,
                }
            }
        }
    }

    pub const fn to_retention(&self) -> RtcClockRetention {
        let last_period = match *self {
            Self::Xtal32k { .. } => None,
            Self::InternalRc {
                last_cal_period_q19,
                ..
            } => last_cal_period_q19,
        };
        RtcClockRetention::new(self.plan(), last_period)
    }

    pub const fn from_retention(ret: RtcClockRetention) -> Self {
        match ret.plan.rtc_slow_clock {
            RtcSlowClockChoice::ExternalXtal32k => Self::Xtal32k {
                accuracy_ppm: ret.plan.ble_sca_ppm,
            },
            RtcSlowClockChoice::InternalRc => Self::InternalRc {
                accuracy_ppm: ret.plan.accuracy_ppm,
                ble_uses_main_xtal: matches!(
                    ret.plan.ble_sleep_clock,
                    BleSleepClockChoice::MainXtalDivided
                ),
                last_cal_period_q19: ret.last_rc_period_q19,
                cal_runs: 0,
            },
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

    /// Current [`ClockQualityTier`] derived from the active oscillator and calibration state.
    #[inline]
    pub const fn clock_quality_tier(&self) -> ClockQualityTier {
        match *self {
            Self::Xtal32k { .. } => ClockQualityTier::Xtal32k,
            Self::InternalRc {
                last_cal_period_q19: Some(_),
                ..
            } => ClockQualityTier::CalibratedRc,
            Self::InternalRc {
                last_cal_period_q19: None,
                ..
            } => ClockQualityTier::UncalibratedRc,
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
        let ret = self.to_retention();
        RtcClockRetention::encode_payload(ret.plan, ret.last_rc_period_q19)
    }

    pub fn save_to_storage<S: RtcWordStorage<RTC_CLOCK_RETENTION_WORDS>>(
        &self,
        storage: &mut S,
    ) -> bool {
        let payload = self.encode_retention_payload();
        RtcRetentionSlot::<RTC_CLOCK_PAYLOAD_WORDS>::save_to(
            storage,
            RtcBlockTag::CLOCK_PLAN,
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
            RtcBlockTag::CLOCK_PLAN,
            CLOCK_RETENTION_VERSION,
        ) {
            Ok(p) => p,
            Err(e) => return Err(e),
        };
        match RtcClockRetention::decode_payload(payload[0], payload[1]) {
            Ok(ret) => Ok(Self::from_retention(ret)),
            Err(e) => Err(e),
        }
    }
}

/// BLE connection idle policy derived from the active [`BleSleepClockChoice`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BleIdlePolicy {
    /// Stay connected across idle sleep (e.g., nRF5x or XTAL32K boards in WarmSleep).
    StayConnected,
    /// Disconnect BLE after `idle_timeout_ms` of inactivity so RC-only boards using
    /// `MainXtalDivided` (`~3.7–3.9 mA`) can drop out of BLE modem-sleep.
    DisconnectAfterIdle { idle_timeout_ms: u32 },
}

impl BleIdlePolicy {
    /// Derive the recommended [`BleIdlePolicy`] for a [`BleSleepClockChoice`].
    #[inline]
    pub const fn for_ble_clock(clock: BleSleepClockChoice, idle_timeout_ms: u32) -> Self {
        match clock {
            BleSleepClockChoice::MainXtalDivided => Self::DisconnectAfterIdle { idle_timeout_ms },
            BleSleepClockChoice::ExternalXtal32k { .. }
            | BleSleepClockChoice::InternalRc { .. } => Self::StayConnected,
        }
    }
}

/// Action returned by [`BleCompanionController::evaluate`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BleIdleAction {
    None,
    Disconnect,
}

/// Pure, zero-allocation BLE companion idle-disconnect evaluator.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct BleCompanionController {
    last_activity_ms: u64,
    idle_timeout_ms: u32,
    disconnect_after_idle: bool,
    connected: bool,
}

impl BleCompanionController {
    /// Create a disconnected controller enforcing `policy`.
    pub const fn new(policy: BleIdlePolicy) -> Self {
        let (disconnect_after_idle, idle_timeout_ms) = match policy {
            BleIdlePolicy::StayConnected => (false, 0),
            BleIdlePolicy::DisconnectAfterIdle { idle_timeout_ms } => (true, idle_timeout_ms),
        };
        Self {
            last_activity_ms: 0,
            idle_timeout_ms,
            disconnect_after_idle,
            connected: false,
        }
    }

    #[inline]
    pub const fn policy(&self) -> BleIdlePolicy {
        if self.disconnect_after_idle {
            BleIdlePolicy::DisconnectAfterIdle {
                idle_timeout_ms: self.idle_timeout_ms,
            }
        } else {
            BleIdlePolicy::StayConnected
        }
    }

    #[inline]
    pub const fn is_connected(&self) -> bool {
        self.connected
    }

    /// Record a new BLE connection at `now_ms`.
    pub fn on_connect(&mut self, now_ms: u64) {
        self.connected = true;
        self.last_activity_ms = now_ms;
    }

    /// Refresh the last-activity timestamp when connected.
    pub fn on_activity(&mut self, now_ms: u64) {
        if self.connected {
            self.last_activity_ms = now_ms;
        }
    }

    /// Record BLE disconnection.
    pub fn on_disconnect(&mut self) {
        self.connected = false;
    }

    /// Evaluate whether the BLE link should be disconnected at `now_ms`.
    pub const fn evaluate(&self, now_ms: u64) -> BleIdleAction {
        if !self.connected || !self.disconnect_after_idle || self.idle_timeout_ms == 0 {
            return BleIdleAction::None;
        }
        if now_ms.saturating_sub(self.last_activity_ms) >= self.idle_timeout_ms as u64 {
            BleIdleAction::Disconnect
        } else {
            BleIdleAction::None
        }
    }

    /// Remaining milliseconds until idle disconnect, or `None` when disconnected or `StayConnected`.
    pub const fn time_until_disconnect_ms(&self, now_ms: u64) -> Option<u32> {
        if !self.connected || !self.disconnect_after_idle || self.idle_timeout_ms == 0 {
            return None;
        }
        let elapsed = now_ms.saturating_sub(self.last_activity_ms);
        let timeout = self.idle_timeout_ms as u64;
        if elapsed >= timeout {
            Some(0)
        } else {
            Some((timeout - elapsed) as u32)
        }
    }
}
