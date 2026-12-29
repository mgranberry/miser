//! Polarity-aware, lease-aware [`SleepPinPlanner`] that builds a validated
//! [`miser::sleep_plan::SleepPinPlan`] plus external I/O expander holds from a
//! single electrical declaration per pin.
//!
//! Eliminates three recurring hardware failure classes at the API boundary:
//! 1. **Grounded-button push-pull contention (e.g. `GPIO21`/`K1`):** input roles
//!    (`InputPullUp`, `InputPullDown`, `InputFloating`, `HiZ`) cannot attach an
//!    output drive policy or emit a `SleepHoldPin`, and duplicate MCU/expander
//!    pin declarations are rejected.
//! 2. **Active-low FET glitches (e.g. `P0.14`):** callers declare electrical
//!    polarity (`active_high: bool`) and semantic [`OutputSleepPolicy`] once;
//!    the planner derives the physical `high: bool` drive level (`Deassert` on
//!    `active_high == false` drives `HIGH`).
//! 3. **GNSS `VRTC` / subsystem backup wipes (e.g. `P0.08`):** outputs declared
//!    with [`OutputSleepPolicy::AssertWhileLeased`] remain asserted whenever
//!    their [`LeaseBit`] is present in `active_leases` passed to
//!    [`SleepPinPlanner::build`].

use miser::pins::{PinNumber, PinReservationSet};
use miser::sleep_plan::{
    InputPull, PowerLatchMode, PowerRailConfig, ResolvedDigitalInput, SleepHoldPin, SleepPinPlan,
    WakePinKind, MAX_DIGITAL_INPUTS, MAX_SLEEP_HOLD_PINS,
};

/// Maximum number of external I/O expander sleep-hold entries in [`PlannedSleepPins`].
pub const MAX_EXPANDER_HOLD_PINS: usize = 16;

/// Maximum number of distinct I/O expanders tracked by [`SleepPinPlanner`].
pub const MAX_EXPANDERS: u8 = 4;

/// Maximum number of bits per I/O expander (`0..16`, e.g. TCA9535).
pub const MAX_EXPANDER_BITS: u8 = 16;

/// Validated subsystem lease index (`0..32`) for [`LeaseMask`].
///
/// ```compile_fail
/// use hypnos::sleep_planner::LeaseBit;
/// let _forged = LeaseBit(32);
/// ```
///
/// Compiling twin:
/// ```
/// use hypnos::sleep_planner::{LeaseBit, LeaseMask};
/// assert_eq!(LeaseBit::new(32), None);
/// let gnss_vrtc = LeaseBit::new(0).unwrap();
/// let mask = LeaseMask::EMPTY.with(gnss_vrtc);
/// assert!(mask.contains(gnss_vrtc));
/// ```
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
#[repr(transparent)]
pub struct LeaseBit(u8);

impl LeaseBit {
    /// Construct a validated [`LeaseBit`] in `0..32`.
    #[inline]
    pub const fn new(bit: u8) -> Option<Self> {
        if bit < 32 {
            Some(Self(bit))
        } else {
            None
        }
    }

    #[inline]
    pub const fn raw(self) -> u8 {
        self.0
    }
}

/// 32-bit bitmask of active hardware/subsystem leases passed to [`SleepPinPlanner::build`].
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[repr(transparent)]
pub struct LeaseMask(u32);

impl LeaseMask {
    pub const EMPTY: Self = Self(0);

    #[inline]
    pub const fn with(self, bit: LeaseBit) -> Self {
        Self(self.0 | (1u32 << bit.raw()))
    }

    #[inline]
    pub const fn without(self, bit: LeaseBit) -> Self {
        Self(self.0 & !(1u32 << bit.raw()))
    }

    #[inline]
    pub const fn contains(self, bit: LeaseBit) -> bool {
        ((self.0 >> bit.raw()) & 1) != 0
    }

    #[inline]
    pub const fn union(self, other: Self) -> Self {
        Self(self.0 | other.0)
    }

    #[inline]
    pub const fn bits(self) -> u32 {
        self.0
    }
}

/// Single-declaration electrical role of a board pin.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PinElectricalRole {
    /// MCU push-pull output (`active_high == false` for active-low P-FET gates like `P0.14`).
    PushPull { active_high: bool },
    /// MCU open-drain active-low output (drives LOW when asserted, releases to HiZ when de-asserted).
    OpenDrainActiveLow,
    /// MCU digital input with internal pull-up (e.g. button to GND such as `GPIO21`/`K1`).
    InputPullUp,
    /// MCU digital input with internal pull-down (e.g. active-high external IRQ).
    InputPullDown,
    /// MCU digital input with no internal pull resistor.
    InputFloating,
    /// Explicitly disconnected / High-Z MCU pin (never driven, never a wake source).
    HiZ,
    /// External I/O expander push-pull output (e.g. TCA9535 `EX_LORA_CS`, `EX_LCD_CS`).
    ExpanderOutput { active_high: bool },
}

/// Semantic sleep behavior for an output pin (never raw `high: bool`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum OutputSleepPolicy {
    /// De-assert the output during sleep (`LOW` if `active_high`, `HIGH` if `!active_high`;
    /// `HiZ` for `OpenDrainActiveLow`).
    Deassert,
    /// Keep the output asserted during sleep (`HIGH` if `active_high`, `LOW` if `!active_high`).
    KeepAsserted,
    /// Keep asserted while `LeaseBit` is active in `active_leases`; de-assert otherwise
    /// (e.g. GNSS `VRTC` backup rail `P0.08`).
    AssertWhileLeased(LeaseBit),
    /// Release the output pin to High-Z during sleep regardless of polarity.
    ReleaseHiZ,
}

/// Resolved external I/O expander hold entry produced by [`SleepPinPlanner::build`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ExpanderHoldPin {
    pub expander: u8,
    pub bit: u8,
    /// Physical output level (`true` = HIGH, `false` = LOW), derived from `active_high` and policy.
    pub high: bool,
}

/// Error returned when declaring pins or building a [`PlannedSleepPins`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SleepPinPlanError {
    DuplicateMcuPin(u8),
    DuplicateExpanderPin {
        expander: u8,
        bit: u8,
    },
    InvalidExpanderPin {
        expander: u8,
        bit: u8,
    },
    /// A power-latch pin was `PIN_UNUSED` (`255`), which would authorize an
    /// unwakeable / un-holdable power-latch shutdown.
    InvalidLatchPin(u8),
    /// External I/O expander outputs cannot be released to High-Z via
    /// [`OutputSleepPolicy::ReleaseHiZ`] because [`ExpanderHoldPin`] models
    /// driven output levels only.
    UnsupportedExpanderHiZ {
        expander: u8,
        bit: u8,
    },
    DeclarationTableFull,
    SleepHoldCapacityExceeded,
    WakeInputCapacityExceeded,
    ExpanderHoldCapacityExceeded,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum DeclKind {
    McuOutput {
        pin: PinNumber,
        active_high: bool,
        policy: OutputSleepPolicy,
    },
    McuOpenDrain {
        pin: PinNumber,
        policy: OutputSleepPolicy,
    },
    McuInput {
        pin: PinNumber,
        pull: InputPull,
        inverted: bool,
        wake: Option<WakePinKind>,
    },
    McuHiZ {
        pin: PinNumber,
    },
    ExpanderOutput {
        expander: u8,
        bit: u8,
        active_high: bool,
        policy: OutputSleepPolicy,
    },
}

/// Role-checked single declaration for one board pin.
///
/// Private representation ensures input/HiZ pins can never carry an
/// [`OutputSleepPolicy`] and output pins can never carry a raw `high: bool`.
///
/// ```compile_fail,E0451
/// use hypnos::sleep_planner::PinDeclaration;
/// use miser::pins::PinNumber;
/// let decl = PinDeclaration::mcu_hiz(PinNumber::new(1).unwrap());
/// // Private `kind` field prevents inspecting or forging an inconsistent declaration:
/// let _ = decl.kind;
/// ```
///
/// Compiling twin:
/// ```
/// use hypnos::sleep_planner::{LeaseBit, OutputSleepPolicy, PinDeclaration, PinElectricalRole};
/// use miser::pins::PinNumber;
/// let fet = PinDeclaration::mcu_output(
///     PinNumber::new(14).unwrap(),
///     false,
///     OutputSleepPolicy::Deassert,
/// );
/// assert_eq!(fet.role(), PinElectricalRole::PushPull { active_high: false });
/// let vrtc = PinDeclaration::mcu_output(
///     PinNumber::new(8).unwrap(),
///     true,
///     OutputSleepPolicy::AssertWhileLeased(LeaseBit::new(0).unwrap()),
/// );
/// assert_eq!(vrtc.role(), PinElectricalRole::PushPull { active_high: true });
/// ```
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct PinDeclaration {
    kind: DeclKind,
}

impl PinDeclaration {
    /// Declare an MCU push-pull output with explicit polarity and semantic sleep policy.
    #[inline]
    pub const fn mcu_output(pin: PinNumber, active_high: bool, policy: OutputSleepPolicy) -> Self {
        Self {
            kind: DeclKind::McuOutput {
                pin,
                active_high,
                policy,
            },
        }
    }

    /// Declare an MCU open-drain active-low output.
    #[inline]
    pub const fn mcu_open_drain(pin: PinNumber, policy: OutputSleepPolicy) -> Self {
        Self {
            kind: DeclKind::McuOpenDrain { pin, policy },
        }
    }

    /// Declare an MCU input with internal pull-up (active-LOW, e.g. grounded button `GPIO21`/`K1`).
    #[inline]
    pub const fn mcu_input_pull_up(pin: PinNumber, wake: Option<WakePinKind>) -> Self {
        Self {
            kind: DeclKind::McuInput {
                pin,
                pull: InputPull::Up,
                inverted: true,
                wake,
            },
        }
    }

    /// Declare an MCU input with internal pull-down (active-HIGH).
    #[inline]
    pub const fn mcu_input_pull_down(pin: PinNumber, wake: Option<WakePinKind>) -> Self {
        Self {
            kind: DeclKind::McuInput {
                pin,
                pull: InputPull::Down,
                inverted: false,
                wake,
            },
        }
    }

    /// Declare a floating MCU input (no internal pull resistor).
    #[inline]
    pub const fn mcu_input_floating(
        pin: PinNumber,
        inverted: bool,
        wake: Option<WakePinKind>,
    ) -> Self {
        Self {
            kind: DeclKind::McuInput {
                pin,
                pull: InputPull::None,
                inverted,
                wake,
            },
        }
    }

    /// Declare an unused / explicitly parked High-Z MCU pin.
    #[inline]
    pub const fn mcu_hiz(pin: PinNumber) -> Self {
        Self {
            kind: DeclKind::McuHiZ { pin },
        }
    }

    /// Declare an external I/O expander push-pull output (`expander < 4`, `bit < 16`).
    #[inline]
    pub const fn expander_output(
        expander: u8,
        bit: u8,
        active_high: bool,
        policy: OutputSleepPolicy,
    ) -> Self {
        Self {
            kind: DeclKind::ExpanderOutput {
                expander,
                bit,
                active_high,
                policy,
            },
        }
    }

    /// Return the single electrical role of this pin declaration.
    pub const fn role(&self) -> PinElectricalRole {
        match self.kind {
            DeclKind::McuOutput { active_high, .. } => PinElectricalRole::PushPull { active_high },
            DeclKind::McuOpenDrain { .. } => PinElectricalRole::OpenDrainActiveLow,
            DeclKind::McuInput {
                pull: InputPull::Up,
                ..
            } => PinElectricalRole::InputPullUp,
            DeclKind::McuInput {
                pull: InputPull::Down,
                ..
            } => PinElectricalRole::InputPullDown,
            DeclKind::McuInput {
                pull: InputPull::None,
                ..
            } => PinElectricalRole::InputFloating,
            DeclKind::McuHiZ { .. } => PinElectricalRole::HiZ,
            DeclKind::ExpanderOutput { active_high, .. } => {
                PinElectricalRole::ExpanderOutput { active_high }
            }
        }
    }
}

/// Output of [`SleepPinPlanner::build`]: a validated [`SleepPinPlan`] for MCU
/// pins, resolved external expander holds, and a full 255-pin bitset of MCU
/// pins (`0..=254`) explicitly planned for High-Z.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct PlannedSleepPins {
    mcu_plan: SleepPinPlan,
    expander_holds: [Option<ExpanderHoldPin>; MAX_EXPANDER_HOLD_PINS],
    expander_hold_count: u8,
    hiz_pins: [u64; 4],
}

impl PlannedSleepPins {
    #[inline]
    pub const fn mcu_plan(&self) -> &SleepPinPlan {
        &self.mcu_plan
    }

    #[inline]
    pub fn expander_holds(&self) -> &[Option<ExpanderHoldPin>] {
        let len = (self.expander_hold_count as usize).min(MAX_EXPANDER_HOLD_PINS);
        &self.expander_holds[..len]
    }

    /// Returns `true` when `pin` (`0..=254`) is resolved to High-Z for this sleep cycle.
    #[inline]
    pub const fn is_hiz(&self, pin: PinNumber) -> bool {
        let raw = pin.raw();
        let word = (raw >> 6) as usize;
        let bit = raw & 63;
        ((self.hiz_pins[word] >> bit) & 1) != 0
    }

    /// Full 256-bit Hi-Z bitset covering all valid [`PinNumber`]s (`0..=254`).
    #[inline]
    pub const fn hiz_pins(&self) -> &[u64; 4] {
        &self.hiz_pins
    }

    /// Low 64-bit mask of MCU GPIO pins (`0..64`) resolved to High-Z for this sleep cycle.
    #[inline]
    pub const fn hiz_mask(&self) -> u64 {
        self.hiz_pins[0]
    }
}

/// Polarity-aware, lease-aware planner holding up to `N` single-declaration pins.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct SleepPinPlanner<const N: usize> {
    decls: [Option<PinDeclaration>; N],
    len: usize,
    mcu_reserved: PinReservationSet<255>,
    expander_reserved: [u16; MAX_EXPANDERS as usize],
    power_rail: Option<PowerRailConfig>,
    power_latch: PowerLatchMode,
    has_analog_wake: bool,
}

impl<const N: usize> Default for SleepPinPlanner<N> {
    fn default() -> Self {
        Self::new()
    }
}

impl<const N: usize> SleepPinPlanner<N> {
    /// Create an empty planner with no declarations.
    pub const fn new() -> Self {
        Self {
            decls: [None; N],
            len: 0,
            mcu_reserved: PinReservationSet::new(),
            expander_reserved: [0; MAX_EXPANDERS as usize],
            power_rail: None,
            power_latch: PowerLatchMode::None,
            has_analog_wake: false,
        }
    }

    #[inline]
    pub const fn len(&self) -> usize {
        self.len
    }

    #[inline]
    pub const fn is_empty(&self) -> bool {
        self.len == 0
    }

    /// Set whether an analog comparator wake source (e.g. `LPCOMP`) is armed.
    pub fn set_analog_wake(&mut self, enabled: bool) {
        self.has_analog_wake = enabled;
    }

    /// Register the board's switched power rail, rejecting duplicate MCU pin claims.
    pub fn set_power_rail(
        &mut self,
        pin: PinNumber,
        active_low: bool,
    ) -> Result<(), SleepPinPlanError> {
        if self.mcu_reserved.contains_pin(pin) {
            return Err(SleepPinPlanError::DuplicateMcuPin(pin.raw()));
        }
        let _ = self.mcu_reserved.reserve_pin(Some(pin));
        self.power_rail = Some(PowerRailConfig {
            pin: pin.raw(),
            active_low,
        });
        Ok(())
    }

    /// Register a board power-latch topology, rejecting `PIN_UNUSED` (`255`)
    /// and duplicate MCU pin claims atomically.
    pub fn set_power_latch(&mut self, latch: PowerLatchMode) -> Result<(), SleepPinPlanError> {
        match latch {
            PowerLatchMode::None => {
                self.power_latch = PowerLatchMode::None;
                Ok(())
            }
            PowerLatchMode::HoldPin {
                enable_pin,
                button_pin,
            } => {
                let Some(enable) = PinNumber::new(enable_pin) else {
                    return Err(SleepPinPlanError::InvalidLatchPin(enable_pin));
                };
                if self.mcu_reserved.contains_pin(enable) {
                    return Err(SleepPinPlanError::DuplicateMcuPin(enable_pin));
                }
                let validated_btn = match button_pin {
                    Some(btn_raw) => {
                        let Some(btn) = PinNumber::new(btn_raw) else {
                            return Err(SleepPinPlanError::InvalidLatchPin(btn_raw));
                        };
                        if btn == enable || self.mcu_reserved.contains_pin(btn) {
                            return Err(SleepPinPlanError::DuplicateMcuPin(btn_raw));
                        }
                        Some(btn)
                    }
                    None => None,
                };
                let _ = self.mcu_reserved.reserve_pin(Some(enable));
                if let Some(btn) = validated_btn {
                    let _ = self.mcu_reserved.reserve_pin(Some(btn));
                }
                self.power_latch = latch;
                Ok(())
            }
            PowerLatchMode::Dff {
                data_pin,
                clock_pin,
            } => {
                let Some(data) = PinNumber::new(data_pin) else {
                    return Err(SleepPinPlanError::InvalidLatchPin(data_pin));
                };
                let Some(clock) = PinNumber::new(clock_pin) else {
                    return Err(SleepPinPlanError::InvalidLatchPin(clock_pin));
                };
                if self.mcu_reserved.contains_pin(data) {
                    return Err(SleepPinPlanError::DuplicateMcuPin(data_pin));
                }
                if clock == data || self.mcu_reserved.contains_pin(clock) {
                    return Err(SleepPinPlanError::DuplicateMcuPin(clock_pin));
                }
                let _ = self.mcu_reserved.reserve_pin(Some(data));
                let _ = self.mcu_reserved.reserve_pin(Some(clock));
                self.power_latch = latch;
                Ok(())
            }
        }
    }

    /// Add one [`PinDeclaration`]. Fails closed without mutating `self` on duplicate
    /// pin, invalid expander index, unsupported expander Hi-Z policy, or capacity exhaustion.
    pub fn declare(&mut self, decl: PinDeclaration) -> Result<(), SleepPinPlanError> {
        if self.len >= N {
            return Err(SleepPinPlanError::DeclarationTableFull);
        }
        match decl.kind {
            DeclKind::McuOutput { pin, .. }
            | DeclKind::McuOpenDrain { pin, .. }
            | DeclKind::McuInput { pin, .. }
            | DeclKind::McuHiZ { pin } => {
                if self.mcu_reserved.contains_pin(pin) {
                    return Err(SleepPinPlanError::DuplicateMcuPin(pin.raw()));
                }
                let _ = self.mcu_reserved.reserve_pin(Some(pin));
            }
            DeclKind::ExpanderOutput {
                expander,
                bit,
                policy,
                ..
            } => {
                if expander >= MAX_EXPANDERS || bit >= MAX_EXPANDER_BITS {
                    return Err(SleepPinPlanError::InvalidExpanderPin { expander, bit });
                }
                if matches!(policy, OutputSleepPolicy::ReleaseHiZ) {
                    return Err(SleepPinPlanError::UnsupportedExpanderHiZ { expander, bit });
                }
                let mask = 1u16 << bit;
                if (self.expander_reserved[expander as usize] & mask) != 0 {
                    return Err(SleepPinPlanError::DuplicateExpanderPin { expander, bit });
                }
                self.expander_reserved[expander as usize] |= mask;
            }
        }
        self.decls[self.len] = Some(decl);
        self.len += 1;
        Ok(())
    }

    /// Resolve all declarations against `active_leases` into a validated [`PlannedSleepPins`].
    pub fn build(&self, active_leases: LeaseMask) -> Result<PlannedSleepPins, SleepPinPlanError> {
        let mut mcu_plan = SleepPinPlan::empty();
        mcu_plan.power_rail = self.power_rail;
        mcu_plan.power_latch = self.power_latch;
        mcu_plan.has_analog_wake = self.has_analog_wake;

        let mut expander_holds = [None; MAX_EXPANDER_HOLD_PINS];
        let mut expander_hold_count = 0u8;
        let mut hiz_pins = [0u64; 4];

        let mut i = 0usize;
        while i < self.len {
            let Some(decl) = self.decls[i] else {
                i += 1;
                continue;
            };
            match decl.kind {
                DeclKind::McuOutput {
                    pin,
                    active_high,
                    policy,
                } => match resolve_policy_asserted(policy, active_leases) {
                    Some(asserted) => {
                        let high = physical_level(active_high, asserted);
                        push_sleep_hold(&mut mcu_plan, pin.raw(), high)?;
                    }
                    None => set_hiz_bit(&mut hiz_pins, pin.raw()),
                },
                DeclKind::McuOpenDrain { pin, policy } => {
                    match resolve_policy_asserted(policy, active_leases) {
                        Some(true) => push_sleep_hold(&mut mcu_plan, pin.raw(), false)?,
                        Some(false) | None => set_hiz_bit(&mut hiz_pins, pin.raw()),
                    }
                }
                DeclKind::McuInput {
                    pin,
                    pull,
                    inverted,
                    wake,
                } => {
                    let (wake_enabled, wake_kind) = match wake {
                        Some(kind) => (true, kind),
                        None => (false, WakePinKind::UnconditionalExternal),
                    };
                    push_wake_input(
                        &mut mcu_plan,
                        pin.raw(),
                        pull,
                        inverted,
                        wake_enabled,
                        wake_kind,
                    )?;
                }
                DeclKind::McuHiZ { pin } => {
                    set_hiz_bit(&mut hiz_pins, pin.raw());
                }
                DeclKind::ExpanderOutput {
                    expander,
                    bit,
                    active_high,
                    policy,
                } => {
                    let Some(asserted) = resolve_policy_asserted(policy, active_leases) else {
                        return Err(SleepPinPlanError::UnsupportedExpanderHiZ { expander, bit });
                    };
                    let idx = expander_hold_count as usize;
                    if idx >= MAX_EXPANDER_HOLD_PINS {
                        return Err(SleepPinPlanError::ExpanderHoldCapacityExceeded);
                    }
                    expander_holds[idx] = Some(ExpanderHoldPin {
                        expander,
                        bit,
                        high: physical_level(active_high, asserted),
                    });
                    expander_hold_count += 1;
                }
            }
            i += 1;
        }

        Ok(PlannedSleepPins {
            mcu_plan,
            expander_holds,
            expander_hold_count,
            hiz_pins,
        })
    }
}

#[inline]
const fn resolve_policy_asserted(
    policy: OutputSleepPolicy,
    active_leases: LeaseMask,
) -> Option<bool> {
    match policy {
        OutputSleepPolicy::Deassert => Some(false),
        OutputSleepPolicy::KeepAsserted => Some(true),
        OutputSleepPolicy::AssertWhileLeased(bit) => Some(active_leases.contains(bit)),
        OutputSleepPolicy::ReleaseHiZ => None,
    }
}

#[inline]
const fn physical_level(active_high: bool, asserted: bool) -> bool {
    active_high == asserted
}

#[inline]
fn set_hiz_bit(pins: &mut [u64; 4], pin: u8) {
    let word = (pin >> 6) as usize;
    let bit = pin & 63;
    pins[word] |= 1u64 << bit;
}

fn push_sleep_hold(plan: &mut SleepPinPlan, pin: u8, high: bool) -> Result<(), SleepPinPlanError> {
    let idx = plan.sleep_hold_count as usize;
    if idx >= MAX_SLEEP_HOLD_PINS {
        return Err(SleepPinPlanError::SleepHoldCapacityExceeded);
    }
    plan.sleep_holds[idx] = Some(SleepHoldPin { pin, high });
    plan.sleep_hold_count += 1;
    Ok(())
}

fn push_wake_input(
    plan: &mut SleepPinPlan,
    pin: u8,
    pull: InputPull,
    inverted: bool,
    wake_enabled: bool,
    wake_kind: WakePinKind,
) -> Result<(), SleepPinPlanError> {
    let idx = plan.wake_input_count as usize;
    if idx >= MAX_DIGITAL_INPUTS {
        return Err(SleepPinPlanError::WakeInputCapacityExceeded);
    }
    plan.wake_inputs[idx] = Some(ResolvedDigitalInput {
        id: plan.wake_input_count,
        pin,
        pull,
        inverted,
        wake_enabled,
        wake_kind,
    });
    plan.wake_input_count += 1;
    Ok(())
}
