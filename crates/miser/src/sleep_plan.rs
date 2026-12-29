//! Hardware-agnostic power-rail, latch, charger, sleep-hold, digital wake input,
//! idle sleep tracking, adaptive poll cadence, and deep-sleep pin planning (`OD-194`).

/// Maximum number of digital wake/binary inputs stored in a [`SleepPinPlan`].
pub const MAX_DIGITAL_INPUTS: usize = 8;

/// Maximum number of deep-sleep hold pins stored in a [`SleepPinPlan`].
pub const MAX_SLEEP_HOLD_PINS: usize = 8;

/// Internal pull resistor mode for a digital input.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum InputPull {
    None,
    Up,
    Down,
}

/// Classifies whether a digital wake input remains live when subsystems are powered off.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum WakePinKind {
    /// Unconditional external wake source (user button, VBUS detect, PMU / RTC IRQ,
    /// always-on sensor IRQ) that can wake the MCU even when radio/display rails are off.
    #[default]
    UnconditionalExternal,
    /// Wake pin driven by a powered subsystem (e.g., LoRa `DIO1`, EPD `BUSY`) that
    /// can only fire while that autonomous subsystem remains powered during sleep.
    PoweredSubsystem,
}

/// Validated, conflict-free logical digital input.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ResolvedDigitalInput {
    /// Logical input index (`0..8`).
    pub id: u8,
    /// Platform GPIO number (`0..=max_pin`).
    pub pin: u8,
    /// Configured internal pull resistor (`pullups` takes precedence over `pulldowns`).
    pub pull: InputPull,
    /// When `true`, the input is active-LOW.
    pub inverted: bool,
    /// When `true`, this input may wake the device from deep sleep / System OFF.
    pub wake_enabled: bool,
    /// Distinguishes unconditional external wake pins from powered-subsystem wake pins.
    pub wake_kind: WakePinKind,
}

impl ResolvedDigitalInput {
    /// Construct an unconditional external digital input (e.g., button, VBUS, PMU IRQ).
    pub const fn unconditional(
        id: u8,
        pin: u8,
        pull: InputPull,
        inverted: bool,
        wake_enabled: bool,
    ) -> Self {
        Self {
            id,
            pin,
            pull,
            inverted,
            wake_enabled,
            wake_kind: WakePinKind::UnconditionalExternal,
        }
    }

    /// Construct a powered-subsystem digital wake input (e.g., LoRa `DIO1`, EPD `BUSY`).
    pub const fn powered_subsystem(
        id: u8,
        pin: u8,
        pull: InputPull,
        inverted: bool,
        wake_enabled: bool,
    ) -> Self {
        Self {
            id,
            pin,
            pull,
            inverted,
            wake_enabled,
            wake_kind: WakePinKind::PoweredSubsystem,
        }
    }
}

/// Validated deep-sleep hold pin.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct SleepHoldPin {
    /// Platform GPIO number (`0..=max_pin`).
    pub pin: u8,
    /// Drive level to hold during deep sleep (`true` = HIGH, `false` = LOW).
    pub high: bool,
}

/// Hardware-agnostic battery voltage measurement source.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BatterySenseSource {
    /// Sample an external ADC pin, optionally gated by a switched divider enable pin.
    ExternalPin {
        pin: u8,
        enable_pin: Option<u8>,
        enable_inverted: bool,
    },
    /// Fall back to internal `VDD` measurement when no external sense pin is configured.
    InternalVdd,
}

/// Hardware-agnostic power-latch circuit topology.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PowerLatchMode {
    /// No external power-latch circuit.
    None,
    /// Direct GPIO hold latch: `enable_pin` holds power ON and optional `button_pin`
    /// senses the power button.
    HoldPin {
        enable_pin: u8,
        button_pin: Option<u8>,
    },
    /// D-flip-flop latch (e.g. `74AHC1G79`): `data_pin` = D, `clock_pin` = CP.
    Dff { data_pin: u8, clock_pin: u8 },
}

/// Hardware-agnostic switched peripheral/display power rail.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct PowerRailConfig {
    pub pin: u8,
    pub active_low: bool,
}

/// Hardware-agnostic charger GPIO pin and polarity.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ChargerPinConfig {
    pub pin: u8,
    pub active_low: bool,
}

/// Hardware-agnostic charger control/status pins.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct ChargerConfig {
    /// Optional charger enable / high-current (`HICHG`) control output.
    pub enable: Option<ChargerPinConfig>,
    /// Optional charger status (`/CHG`) input.
    pub state: Option<ChargerPinConfig>,
}

/// Hardware-agnostic idle deep-sleep policy tracker honoring
/// `sleep_timeout_ms`, `deep_sleep_time_seconds`, and `min_wake_time_seconds`.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct IdleSleepTracker {
    idle_ms: u32,
    uptime_ms: u32,
}

impl IdleSleepTracker {
    /// Create a new idle sleep tracker starting at zero uptime and zero idle time.
    pub const fn new() -> Self {
        Self {
            idle_ms: 0,
            uptime_ms: 0,
        }
    }

    pub const fn idle_ms(&self) -> u32 {
        self.idle_ms
    }

    pub const fn uptime_ms(&self) -> u32 {
        self.uptime_ms
    }

    pub fn reset_idle(&mut self) {
        self.idle_ms = 0;
    }

    /// Advance uptime by `elapsed_ms`, reset or accumulate idle time, and return `true`
    /// when `deep_sleep_time_seconds > 0`, `sleep_timeout_ms > 0`, and both idle and
    /// `min_wake_time_seconds` thresholds have been reached.
    pub fn tick(
        &mut self,
        elapsed_ms: u32,
        stay_awake: bool,
        sleep_timeout_ms: u16,
        deep_sleep_time_seconds: u16,
        min_wake_time_seconds: u16,
    ) -> bool {
        self.uptime_ms = self.uptime_ms.saturating_add(elapsed_ms);
        if stay_awake {
            self.idle_ms = 0;
            return false;
        }
        self.idle_ms = self.idle_ms.saturating_add(elapsed_ms);
        let timeout_ms = u32::from(sleep_timeout_ms);
        let min_wake_ms = u32::from(min_wake_time_seconds).saturating_mul(1000);
        deep_sleep_time_seconds > 0
            && timeout_ms > 0
            && self.idle_ms >= timeout_ms
            && self.uptime_ms >= min_wake_ms
    }
}

/// Adaptive polling cadence that runs at `fast_ms` while `active` or within `boost_ms`
/// of the last activity, then relaxes to `slow_ms` to cut idle light-sleep wakeups.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct AdaptivePollCadence {
    fast_ms: u32,
    slow_ms: u32,
    boost_ms: u32,
    boost_rem_ms: u32,
}

impl AdaptivePollCadence {
    /// Create a cadence controller with fast, slow, and post-activity boost durations in ms.
    pub const fn new(fast_ms: u32, slow_ms: u32, boost_ms: u32) -> Self {
        Self {
            fast_ms,
            slow_ms,
            boost_ms,
            boost_rem_ms: boost_ms,
        }
    }

    /// Return the next sleep interval in ms after advancing the boost window by `elapsed_ms`.
    pub fn next_interval_ms(&mut self, active: bool, elapsed_ms: u32) -> u32 {
        if active {
            self.boost_rem_ms = self.boost_ms;
            return self.fast_ms;
        }
        self.boost_rem_ms = self.boost_rem_ms.saturating_sub(elapsed_ms);
        if self.boost_rem_ms > 0 {
            self.fast_ms
        } else {
            self.slow_ms
        }
    }
}

/// Hardware-agnostic analog comparator wake trigger (e.g., nRF52840 `LPCOMP`
/// monitoring a resistor-ladder button channel at ~0.5 µA with zero CPU polling).
#[allow(async_fn_in_trait)]
pub trait AnalogWakeTrigger {
    /// Wait asynchronously in System ON idle sleep until the analog input crosses
    /// the configured wake threshold.
    async fn wait_for_trigger(&mut self);

    /// Arm the analog comparator as a System OFF / deep-sleep wakeup source.
    fn arm_deep_sleep_wake(&mut self);
}

/// Hardware-agnostic deep-sleep / System OFF pin plan.
///
/// Captures the resolved power rail, power latch, sleep-hold pins, digital wake
/// inputs, and optional analog wake source, and computes the exact bitmask of pins
/// whose GPIO buffers/states must remain retained during sleep.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct SleepPinPlan {
    pub power_rail: Option<PowerRailConfig>,
    pub power_latch: PowerLatchMode,
    pub sleep_holds: [Option<SleepHoldPin>; MAX_SLEEP_HOLD_PINS],
    pub sleep_hold_count: u8,
    pub wake_inputs: [Option<ResolvedDigitalInput>; MAX_DIGITAL_INPUTS],
    pub wake_input_count: u8,
    pub has_analog_wake: bool,
}

impl Default for SleepPinPlan {
    fn default() -> Self {
        Self::empty()
    }
}

impl SleepPinPlan {
    /// Empty plan with no rail, no latch, no holds, and no wake sources.
    pub const fn empty() -> Self {
        Self {
            power_rail: None,
            power_latch: PowerLatchMode::None,
            sleep_holds: [None; MAX_SLEEP_HOLD_PINS],
            sleep_hold_count: 0,
            wake_inputs: [None; MAX_DIGITAL_INPUTS],
            wake_input_count: 0,
            has_analog_wake: false,
        }
    }

    /// Returns `true` when at least one `wake_inputs` slot within `0..wake_input_count`
    /// is `Some(input)` with `input.wake_enabled` and `input.pin <= max_pin`.
    pub const fn has_enabled_digital_wake_up_to(&self, max_pin: u8) -> bool {
        let count = self.wake_input_count as usize;
        let len = if count < MAX_DIGITAL_INPUTS {
            count
        } else {
            MAX_DIGITAL_INPUTS
        };
        let mut i = 0usize;
        while i < len {
            if let Some(input) = self.wake_inputs[i] {
                if input.wake_enabled && input.pin <= max_pin {
                    return true;
                }
            }
            i += 1;
        }
        false
    }

    /// Returns `true` when at least one active `wake_inputs` entry has `wake_enabled == true`.
    #[inline]
    pub const fn has_enabled_digital_wake(&self) -> bool {
        self.has_enabled_digital_wake_up_to(u8::MAX)
    }

    /// Returns `true` when at least one `wake_inputs` slot within `0..wake_input_count`
    /// is an unconditional external wake source (`pin <= max_pin`, `wake_enabled == true`,
    /// `WakePinKind::UnconditionalExternal`), or when `has_analog_wake` is `true`.
    pub const fn has_unconditional_external_wake_up_to(&self, max_pin: u8) -> bool {
        if self.has_analog_wake {
            return true;
        }
        let count = self.wake_input_count as usize;
        let len = if count < MAX_DIGITAL_INPUTS {
            count
        } else {
            MAX_DIGITAL_INPUTS
        };
        let mut i = 0usize;
        while i < len {
            if let Some(input) = self.wake_inputs[i] {
                if input.wake_enabled
                    && input.pin <= max_pin
                    && matches!(input.wake_kind, WakePinKind::UnconditionalExternal)
                {
                    return true;
                }
            }
            i += 1;
        }
        false
    }

    /// Returns `true` when at least one unconditional external digital or analog wake source is present.
    #[inline]
    pub const fn has_unconditional_external_wake(&self) -> bool {
        self.has_unconditional_external_wake_up_to(u8::MAX)
    }

    /// Returns `true` when at least one `wake_inputs` slot within `0..wake_input_count`
    /// is a powered-subsystem wake source (`pin <= max_pin`, `wake_enabled == true`,
    /// `WakePinKind::PoweredSubsystem`, e.g., LoRa `DIO1` or EPD `BUSY`).
    pub const fn has_powered_subsystem_wake_up_to(&self, max_pin: u8) -> bool {
        let count = self.wake_input_count as usize;
        let len = if count < MAX_DIGITAL_INPUTS {
            count
        } else {
            MAX_DIGITAL_INPUTS
        };
        let mut i = 0usize;
        while i < len {
            if let Some(input) = self.wake_inputs[i] {
                if input.wake_enabled
                    && input.pin <= max_pin
                    && matches!(input.wake_kind, WakePinKind::PoweredSubsystem)
                {
                    return true;
                }
            }
            i += 1;
        }
        false
    }

    /// Returns `true` when at least one powered-subsystem wake source is present.
    #[inline]
    pub const fn has_powered_subsystem_wake(&self) -> bool {
        self.has_powered_subsystem_wake_up_to(u8::MAX)
    }

    /// Returns `true` when an external power latch (`HoldPin` or `Dff`) is configured
    /// and can cleanly cut power on explicit shutdown.
    #[inline]
    pub const fn can_release_power_latch(&self) -> bool {
        !matches!(self.power_latch, PowerLatchMode::None)
    }

    /// Returns `true` when deep sleep is guaranteed to be wakeable for pins `<= max_pin`:
    /// - Refuses if a timer is armed (`timer_armed == true`) on an MCU that cannot
    ///   timer-wake from deep sleep (`timer_wake_capable == false`).
    /// - Requires at least one live wake source: an armed wake-capable timer, an
    ///   unconditional external/analog wake source, or a powered-subsystem wake pin
    ///   while `autonomous_subsys_awake == true`.
    /// - Does **not** treat `power_latch` as a wake source (use [`Self::can_release_power_latch`]
    ///   for explicit power-off shutdowns).
    #[inline]
    pub const fn can_enter_wakeable_deep_sleep_for_max_pin(
        &self,
        max_pin: u8,
        timer_wake_capable: bool,
        timer_armed: bool,
        autonomous_subsys_awake: bool,
    ) -> bool {
        if timer_armed && !timer_wake_capable {
            return false;
        }
        timer_armed
            || self.has_unconditional_external_wake_up_to(max_pin)
            || (autonomous_subsys_awake && self.has_powered_subsystem_wake_up_to(max_pin))
    }

    /// Returns `true` when deep sleep is guaranteed to be wakeable across all GPIO numbers.
    #[inline]
    pub const fn can_enter_wakeable_deep_sleep(
        &self,
        timer_wake_capable: bool,
        timer_armed: bool,
        autonomous_subsys_awake: bool,
    ) -> bool {
        self.can_enter_wakeable_deep_sleep_for_max_pin(
            u8::MAX,
            timer_wake_capable,
            timer_armed,
            autonomous_subsys_awake,
        )
    }

    /// Returns `true` when at least one unconditional external (`pin <= max_pin`, `wake_enabled`) or
    /// analog wake source is armed, or when an external power latch cuts power on shutdown.
    #[inline]
    pub const fn can_enter_deep_sleep_for_max_pin(&self, max_pin: u8) -> bool {
        self.has_unconditional_external_wake_up_to(max_pin) || self.can_release_power_latch()
    }

    /// Returns `true` when at least one unconditional external/analog wake source is present,
    /// or when an external power latch will cut power cleanly on shutdown.
    #[inline]
    pub const fn can_enter_deep_sleep(&self) -> bool {
        self.can_enter_deep_sleep_for_max_pin(u8::MAX)
    }

    /// Bounded slice of active sleep-hold entries (clamps `sleep_hold_count`).
    #[inline]
    pub fn sleep_holds(&self) -> &[Option<SleepHoldPin>] {
        let len = (self.sleep_hold_count as usize).min(MAX_SLEEP_HOLD_PINS);
        &self.sleep_holds[..len]
    }

    /// Bounded slice of active wake-input entries (clamps `wake_input_count`).
    #[inline]
    pub fn wake_inputs(&self) -> &[Option<ResolvedDigitalInput>] {
        let len = (self.wake_input_count as usize).min(MAX_DIGITAL_INPUTS);
        &self.wake_inputs[..len]
    }

    /// Returns a 64-bit mask of GPIO numbers (`0..64`) that must NOT have their
    /// pin configuration reset/disconnected when entering System OFF:
    /// armed wake inputs, sleep-hold pins, power rail, power latch pins, and any
    /// board-specified `extra_preserved_pins` (e.g., QSPI flash `CSN`).
    pub fn retained_pin_mask(&self, extra_preserved_pins: &[u8]) -> u64 {
        let mut mask = 0u64;
        let set_pin = |m: &mut u64, pin: u8| {
            if pin < 64 {
                *m |= 1u64 << pin;
            }
        };
        if let Some(rail) = self.power_rail {
            set_pin(&mut mask, rail.pin);
        }
        match self.power_latch {
            PowerLatchMode::None => {}
            PowerLatchMode::HoldPin {
                enable_pin,
                button_pin,
            } => {
                set_pin(&mut mask, enable_pin);
                if let Some(btn) = button_pin {
                    set_pin(&mut mask, btn);
                }
            }
            PowerLatchMode::Dff {
                data_pin,
                clock_pin,
            } => {
                set_pin(&mut mask, data_pin);
                set_pin(&mut mask, clock_pin);
            }
        }
        let holds = self.sleep_holds();
        let mut i = 0usize;
        while i < holds.len() {
            if let Some(hold) = holds[i] {
                set_pin(&mut mask, hold.pin);
            }
            i += 1;
        }
        let inputs = self.wake_inputs();
        let mut j = 0usize;
        while j < inputs.len() {
            if let Some(input) = inputs[j] {
                if input.wake_enabled {
                    set_pin(&mut mask, input.pin);
                }
            }
            j += 1;
        }
        let mut k = 0usize;
        while k < extra_preserved_pins.len() {
            set_pin(&mut mask, extra_preserved_pins[k]);
            k += 1;
        }
        mask
    }
}
