//! Centralized BLE/panel forced-awake ADC scavenging & quiet-window OCV battery coordinator.
//!
//! ## Which primitive should I use?
//! - **Coordinating BLE wake slots, panel-start forced-awake windows, ESP32-C3 `NoLightSleep`
//!   SAR ADC reads, decoupled switched-divider reads (`DividerGuard`), overlapped `RC_CAL`,
//!   live BLE headroom rechecks, and droop-free idle-window OCV battery sampling**:
//!   use [`ScavengeSession`] — which composes [`SleepLock`], [`LeaseSlot`], [`WakeScheduler`],
//!   [`BatterySamplerPolicy`], and [`IdleSleepTracker`] with zero duplicated shadow state.
//!
//! ```
//! use miser::scavenge::{ScavengeConfig, ScavengeSession};
//! use miser::sleep_lock::SleepLock;
//!
//! let lock = SleepLock::new();
//! let mut s = ScavengeSession::new(&lock, ScavengeConfig::DEFAULT);
//! assert!(s.enter_idle_timer(3_000).unwrap());
//! let guard = s.try_begin_battery_ocv().expect("settled quiet window");
//! assert!(s.divider_enabled() && lock.active_light_guards() == 2);
//! assert_eq!(s.finish_battery_ocv(guard, 3_950).unwrap(), Some(3_950));
//! assert!(!s.divider_enabled() && s.return_to_light_sleep());
//! assert!(s.teardown());
//! ```

use crate::battery::BatterySamplerPolicy;
use crate::lease::LeaseSlot;
use crate::sleep_lock::{SleepLock, SleepLockCapacityError, SleepLockToken};
use crate::sleep_plan::IdleSleepTracker;
use crate::wake_hooks::{HookSpec, WakePhase, WakeScheduler, MAX_AGED_PRIORITY};

pub const SCAVENGE_HOOK_WDT: u8 = 0;
pub const SCAVENGE_HOOK_BATTERY: u8 = 1;
pub const SCAVENGE_HOOK_RC_CAL: u8 = 2;

/// Coarse SoC power state observed across [`ScavengeSession`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum PowerState {
    CpuAwake = 0,
    LightSleep = 1,
    DeepSleep = 2,
}

/// Reason the CPU is currently forced awake for a scavenging cycle.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum WakeSource {
    None = 0,
    BleSlot = 1,
    PanelStart = 2,
    IdleTimer = 3,
}

/// Active SAR ADC peripheral operation holding `NoLightSleep`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum AdcTask {
    None = 0,
    Ladder = 1,
    SwitchedPin = 2,
    BatteryOcv = 3,
}

/// Reason [`ScavengeSession::try_begin_battery_ocv`] declined to start an OCV battery read.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum BatterySkipReason {
    NotAwake = 0,
    AdcBusy = 1,
    NotDue = 2,
    TightBleHeadroom = 3,
    LoadDroopHoldoff = 4,
    LockFull = 5,
}

/// Configuration for [`ScavengeSession`] (all relative durations in `u32` / `u16` / `u8`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ScavengeConfig {
    /// Duration of one settled wake/idle tick in milliseconds (clamped to `>= 1`).
    pub tick_ms: u16,
    /// Post-load settling ticks required after panel refresh / TX before OCV sampling.
    pub post_load_holdoff_ticks: u8,
    /// Base priority for `HOOK_BATTERY` (ages up to [`MAX_AGED_PRIORITY`] on headroom skip).
    pub base_batt_prio: u8,
    /// Minimum live BLE guard headroom (`us`) required for non-exempt hooks (`RC_CAL`, `BATTERY`).
    pub req_ble_headroom_us: u32,
    /// Consecutive quiet idle ticks required before `try_enter_deep_sleep()` succeeds.
    pub idle_deep_sleep_ticks: u8,
    /// EMA smoothing shift (`1..=4`) passed to [`BatterySamplerPolicy`].
    pub batt_ema_shift: u8,
}

impl ScavengeConfig {
    pub const DEFAULT: Self = Self {
        tick_ms: 1_000,
        post_load_holdoff_ticks: 1,
        base_batt_prio: 128,
        req_ble_headroom_us: 2_000,
        idle_deep_sleep_ticks: 2,
        batt_ema_shift: 2,
    };
}

/// Move-only `#[must_use]` token holding a real [`SleepLockToken`] (`NoLightSleep`) across a
/// resistor-ladder / pin SAR ADC conversion.
///
/// Reusing a consumed `AdcGuard` fails to compile (`!Clone`, move-only):
/// ```compile_fail
/// use miser::scavenge::{ScavengeConfig, ScavengeSession};
/// use miser::sleep_lock::SleepLock;
/// let lock = SleepLock::new();
/// let mut s = ScavengeSession::new(&lock, ScavengeConfig::DEFAULT);
/// s.enter_ble_slot(3_000).unwrap();
/// let g = s.begin_ladder_adc().unwrap().unwrap();
/// s.finish_ladder_adc(g, 3_000);
/// s.finish_ladder_adc(g, 3_000);
/// ```
///
/// Compiling twin:
/// ```
/// use miser::scavenge::{ScavengeConfig, ScavengeSession};
/// use miser::sleep_lock::SleepLock;
/// let lock = SleepLock::new();
/// let mut s = ScavengeSession::new(&lock, ScavengeConfig::DEFAULT);
/// s.enter_ble_slot(3_000).unwrap();
/// let g = s.begin_ladder_adc().unwrap().unwrap();
/// s.finish_ladder_adc(g, 3_000).unwrap();
/// assert!(s.teardown());
/// ```
#[must_use = "return AdcGuard to ScavengeSession::finish_ladder_adc()"]
#[derive(Debug)]
pub struct AdcGuard<'a> {
    token: SleepLockToken<'a>,
    session_id: u32,
    generation: u32,
    overlap_rc_cal: bool,
}

impl<'a> AdcGuard<'a> {
    pub const fn overlap_rc_cal(&self) -> bool {
        self.overlap_rc_cal
    }
}

/// Move-only `#[must_use]` token holding a real [`SleepLockToken`] (`NoLightSleep`) while a
/// switched voltage divider is enabled for a non-OCV pin/diagnostic read.
///
/// Decoupled from quiet-window OCV policy: [`ScavengeSession::begin_switched_adc`] mints a
/// `DividerGuard` even under heavy load so long as `NoLightSleep` is held, and its distinct type
/// prevents accidentally feeding an under-load read into [`ScavengeSession::finish_battery_ocv`].
///
/// Passing an under-load `DividerGuard` into `finish_battery_ocv` fails to compile:
/// ```compile_fail
/// use miser::scavenge::{ScavengeConfig, ScavengeSession};
/// use miser::sleep_lock::SleepLock;
/// let lock = SleepLock::new();
/// let mut s = ScavengeSession::new(&lock, ScavengeConfig::DEFAULT);
/// s.begin_panel_start(3_000).unwrap();
/// let sw = s.begin_switched_adc().unwrap().unwrap();
/// let _ = s.finish_battery_ocv(sw, 3_600);
/// ```
///
/// Compiling twin:
/// ```
/// use miser::scavenge::{ScavengeConfig, ScavengeSession};
/// use miser::sleep_lock::SleepLock;
/// let lock = SleepLock::new();
/// let mut s = ScavengeSession::new(&lock, ScavengeConfig::DEFAULT);
/// s.begin_panel_start(3_000).unwrap();
/// let g = s.begin_switched_adc().unwrap().unwrap();
/// s.finish_switched_adc(g).unwrap();
/// assert!(s.teardown());
/// ```
#[must_use = "return DividerGuard to ScavengeSession::finish_switched_adc()"]
#[derive(Debug)]
pub struct DividerGuard<'a> {
    token: SleepLockToken<'a>,
    session_id: u32,
    generation: u32,
}

/// Move-only `#[must_use]` token proving **both** `NoLightSleep` + switched battery divider AND
/// settled quiet-window OCV admission ([`ScavengeSession::try_begin_battery_ocv`]).
///
/// Must be surrendered to [`ScavengeSession::finish_battery_ocv`] or
/// [`ScavengeSession::abort_battery_ocv`].
#[must_use = "return OcvGuard to finish_battery_ocv() or abort_battery_ocv()"]
#[derive(Debug)]
pub struct OcvGuard<'a> {
    token: SleepLockToken<'a>,
    session_id: u32,
    generation: u32,
}

/// Single-owner coordinator composing [`SleepLock`], [`LeaseSlot`], [`WakeScheduler`],
/// [`BatterySamplerPolicy`], and [`IdleSleepTracker`] with zero shadow state.
///
/// # Examples
///
/// Scavenging pin ADC + decoupled switched-divider reads during panel refresh while keeping
/// OCV battery sampling strictly in settled post-load quiet windows:
/// ```
/// use miser::scavenge::{BatterySkipReason, PowerState, ScavengeConfig, ScavengeSession};
/// use miser::sleep_lock::SleepLock;
///
/// let lock = SleepLock::new();
/// let mut s = ScavengeSession::new(&lock, ScavengeConfig::DEFAULT);
///
/// // 1. Panel refresh forces CPU awake under heavy load:
/// assert!(s.begin_panel_start(3_000).unwrap());
///
/// // Pin/ladder ADC and non-OCV switched-divider reads work safely under `NoLightSleep`:
/// let ladder = s.begin_ladder_adc().unwrap().unwrap();
/// assert!(!ladder.overlap_rc_cal()); // RC_CAL suppressed while heavy load is active
/// s.finish_ladder_adc(ladder, 3_000).unwrap();
///
/// let sw = s.begin_switched_adc().unwrap().unwrap();
/// assert!(s.divider_enabled());
/// s.finish_switched_adc(sw).unwrap();
///
/// // OCV battery sampling is blocked during load and post-load droop holdoff:
/// assert_eq!(s.try_begin_battery_ocv().unwrap_err(), BatterySkipReason::LoadDroopHoldoff);
/// assert!(s.end_panel_load());
/// assert!(s.return_to_light_sleep());
///
/// // 2. After quiet idle ticks settle the battery voltage, OCV sampling & DeepSleep succeed:
/// assert!(s.tick_settled(3_000));
/// assert!(s.tick_settled(3_000));
/// assert!(s.enter_idle_timer(3_000).unwrap());
/// let ocv = s.try_begin_battery_ocv().unwrap();
/// assert_eq!(s.finish_battery_ocv(ocv, 4_010).unwrap(), Some(4_010));
/// assert!(s.return_to_light_sleep());
/// assert!(s.try_enter_deep_sleep() && s.power() == PowerState::DeepSleep);
/// assert!(s.teardown());
/// ```
#[derive(Debug)]
pub struct ScavengeSession<'a> {
    lock: &'a SleepLock,
    session_id: u32,
    adc_generation: u32,
    cfg: ScavengeConfig,
    wake_lock: LeaseSlot<SleepLockToken<'a>>,
    ble_lock: LeaseSlot<SleepLockToken<'a>>,
    load_lock: LeaseSlot<SleepLockToken<'a>>,
    external_load_active: bool,
    last_external_load_seq: u16,
    scheduler: WakeScheduler<3>,
    battery: BatterySamplerPolicy,
    idle: IdleSleepTracker,
    now_ms: u64,
    batt_deferred_this_tick: bool,
    wake_source: WakeSource,
    adc_task: AdcTask,
    divider_enabled: bool,
    ble_headroom_us: u32,
    wdt_fed: bool,
    entered_deep_sleep: bool,
}

impl<'a> ScavengeSession<'a> {
    pub fn new(lock: &'a SleepLock, mut cfg: ScavengeConfig) -> Self {
        if cfg.tick_ms == 0 {
            cfg.tick_ms = 1;
        }
        if cfg.base_batt_prio > MAX_AGED_PRIORITY {
            cfg.base_batt_prio = MAX_AGED_PRIORITY;
        }
        let tick_u32 = u32::from(cfg.tick_ms);
        let holdoff_ms = tick_u32.saturating_mul(u32::from(cfg.post_load_holdoff_ticks));

        let mut scheduler = WakeScheduler::new(0, 0);
        let _ = scheduler.register(HookSpec {
            id: SCAVENGE_HOOK_WDT,
            priority: u8::MAX,
            phase: WakePhase::PostWake,
            interval_ms: tick_u32,
            budget_us: 50,
            min_radio_headroom_us: 0,
            max_overruns: 0,
        });
        let _ = scheduler.register(HookSpec {
            id: SCAVENGE_HOOK_BATTERY,
            priority: cfg.base_batt_prio,
            phase: WakePhase::PostWake,
            interval_ms: tick_u32,
            budget_us: 250,
            min_radio_headroom_us: cfg.req_ble_headroom_us,
            max_overruns: 0,
        });
        let _ = scheduler.register(HookSpec {
            id: SCAVENGE_HOOK_RC_CAL,
            priority: 160,
            phase: WakePhase::Overlap,
            interval_ms: tick_u32,
            budget_us: 250,
            min_radio_headroom_us: cfg.req_ble_headroom_us,
            max_overruns: 0,
        });

        Self {
            lock,
            session_id: lock.allocate_session_id(),
            adc_generation: 0,
            cfg,
            wake_lock: LeaseSlot::empty(),
            ble_lock: LeaseSlot::empty(),
            load_lock: LeaseSlot::empty(),
            external_load_active: false,
            last_external_load_seq: 0,
            scheduler,
            battery: BatterySamplerPolicy::new(holdoff_ms, tick_u32, cfg.batt_ema_shift),
            idle: IdleSleepTracker::new(),
            now_ms: 0,
            batt_deferred_this_tick: false,
            wake_source: WakeSource::None,
            adc_task: AdcTask::None,
            divider_enabled: false,
            ble_headroom_us: cfg.req_ble_headroom_us.saturating_add(1),
            wdt_fed: false,
            entered_deep_sleep: false,
        }
    }

    fn next_adc_generation(&mut self) -> u32 {
        let next = self.adc_generation.wrapping_add(1);
        self.adc_generation = if next == 0 { 1 } else { next };
        self.adc_generation
    }

    fn matches_guard(
        &self,
        token: &SleepLockToken<'a>,
        session_id: u32,
        generation: u32,
        expected_task: AdcTask,
    ) -> bool {
        core::ptr::eq(token.lock(), self.lock)
            && session_id == self.session_id
            && generation == self.adc_generation
            && self.adc_task == expected_task
    }

    pub fn power(&self) -> PowerState {
        if self.entered_deep_sleep {
            PowerState::DeepSleep
        } else if self.wake_lock.is_occupied() {
            PowerState::CpuAwake
        } else {
            PowerState::LightSleep
        }
    }

    pub const fn wake_source(&self) -> WakeSource {
        self.wake_source
    }

    pub const fn adc_task(&self) -> AdcTask {
        self.adc_task
    }

    pub fn no_light_sleep_locks(&self) -> u16 {
        self.lock.active_light_guards()
    }

    pub fn no_deep_sleep_locks(&self) -> u16 {
        self.lock.active_deep_guards()
    }

    pub const fn divider_enabled(&self) -> bool {
        self.divider_enabled
    }

    pub const fn ble_connected(&self) -> bool {
        self.ble_lock.is_occupied()
    }

    pub const fn ble_headroom_us(&self) -> u32 {
        self.ble_headroom_us
    }

    pub const fn panel_load_active(&self) -> bool {
        self.load_lock.is_occupied()
    }

    pub const fn external_load_active(&self) -> bool {
        self.external_load_active
    }

    pub const fn heavy_load_active(&self) -> bool {
        self.load_lock.is_occupied() || self.external_load_active
    }

    pub fn batt_due(&self) -> bool {
        !self.entered_deep_sleep
            && !self.batt_deferred_this_tick
            && self.scheduler.is_due(SCAVENGE_HOOK_BATTERY, self.now_ms)
    }

    pub fn batt_prio(&self) -> u8 {
        self.scheduler
            .effective_priority(SCAVENGE_HOOK_BATTERY)
            .unwrap_or(self.cfg.base_batt_prio)
    }

    pub const fn wdt_fed(&self) -> bool {
        self.wdt_fed
    }

    pub fn idle_ticks(&self) -> u8 {
        let ticks = self.idle.idle_ms() / u32::from(self.cfg.tick_ms);
        let cap = u32::from(self.cfg.idle_deep_sleep_ticks);
        ticks.min(cap) as u8
    }

    pub const fn battery(&self) -> &BatterySamplerPolicy {
        &self.battery
    }

    pub const fn scheduler(&self) -> &WakeScheduler<3> {
        &self.scheduler
    }

    pub const fn can_sample_ocv(&self) -> bool {
        self.battery.can_sample(self.now_ms)
    }

    /// Remaining post-load settling ticks (`0` once settled and `!heavy_load_active`).
    pub fn droop_holdoff_ticks(&self) -> u8 {
        if self.heavy_load_active() {
            return self.cfg.post_load_holdoff_ticks;
        }
        if self.battery.droop_settled(self.now_ms) {
            return 0;
        }
        let mut probe_ticks = 1u8;
        while probe_ticks < self.cfg.post_load_holdoff_ticks {
            let probe_ms = self
                .now_ms
                .saturating_add(u64::from(self.cfg.tick_ms) * u64::from(probe_ticks));
            if self.battery.droop_settled(probe_ms) {
                return probe_ticks;
            }
            probe_ticks += 1;
        }
        self.cfg.post_load_holdoff_ticks
    }

    /// Advance one settled tick while in `LightSleep`.
    pub fn tick_settled(&mut self, refreshed_headroom_us: u32) -> bool {
        if self.power() != PowerState::LightSleep || self.adc_task != AdcTask::None {
            return false;
        }
        let step_ms = u32::from(self.cfg.tick_ms);
        self.now_ms = self.now_ms.saturating_add(u64::from(step_ms));
        self.batt_deferred_this_tick = false;
        self.ble_headroom_us = refreshed_headroom_us;
        let _ = self.scheduler.enqueue(SCAVENGE_HOOK_BATTERY);
        let stay_awake = self.ble_connected() || self.heavy_load_active();
        let timeout_ms = self
            .cfg
            .tick_ms
            .saturating_mul(u16::from(self.cfg.idle_deep_sleep_ticks));
        let _ = self.idle.tick(step_ms, stay_awake, timeout_ms, 1, 0);
        true
    }

    /// BLE connection established: acquires a linear `NoDeepSleep` lock and resets idle timer.
    pub fn on_ble_connect(&mut self) -> Result<bool, SleepLockCapacityError> {
        if self.power() != PowerState::LightSleep || self.ble_connected() {
            return Ok(false);
        }
        let tok = self.lock.acquire_linear_no_deep_sleep()?;
        let _ = self.ble_lock.install_empty(tok);
        self.idle.reset_idle();
        Ok(true)
    }

    /// BLE disconnect releases `NoDeepSleep` and immediately opens a forced-awake BLE slot.
    pub fn on_ble_disconnect_opportunity(
        &mut self,
        headroom_us: u32,
    ) -> Result<bool, SleepLockCapacityError> {
        if self.power() != PowerState::LightSleep || !self.ble_connected() {
            return Ok(false);
        }
        let wake_tok = self.lock.acquire_linear_no_light_sleep()?;
        if let Some(ble_tok) = self.ble_lock.take_for_reap() {
            ble_tok.release();
        }
        let _ = self.wake_lock.install_empty(wake_tok);
        self.wake_source = WakeSource::BleSlot;
        self.ble_headroom_us = headroom_us;
        self.wdt_fed = false;
        self.idle.reset_idle();
        Ok(true)
    }

    /// Enter a BLE advertising/connection wake slot under `NoLightSleep`.
    pub fn enter_ble_slot(&mut self, headroom_us: u32) -> Result<bool, SleepLockCapacityError> {
        if self.power() != PowerState::LightSleep || self.wake_source != WakeSource::None {
            return Ok(false);
        }
        let wake_tok = self.lock.acquire_linear_no_light_sleep()?;
        let _ = self.wake_lock.install_empty(wake_tok);
        self.wake_source = WakeSource::BleSlot;
        self.ble_headroom_us = headroom_us;
        self.wdt_fed = false;
        Ok(true)
    }

    /// Enter a panel-start / refresh forced-awake window (asserts heavy load on `SleepLock` and
    /// `BatterySamplerPolicy`).
    pub fn begin_panel_start(&mut self, headroom_us: u32) -> Result<bool, SleepLockCapacityError> {
        if self.power() != PowerState::LightSleep
            || self.wake_source != WakeSource::None
            || self.panel_load_active()
        {
            return Ok(false);
        }
        let wake_tok = self.lock.acquire_linear_no_light_sleep()?;
        let load_tok = match self.lock.acquire_linear_no_deep_sleep() {
            Ok(t) => t,
            Err(e) => {
                wake_tok.release();
                return Err(e);
            }
        };
        let _ = self.wake_lock.install_empty(wake_tok);
        let _ = self.load_lock.install_empty(load_tok);
        self.battery.note_tx_start();
        self.wake_source = WakeSource::PanelStart;
        self.ble_headroom_us = headroom_us;
        self.wdt_fed = false;
        self.idle.reset_idle();
        Ok(true)
    }

    /// Mark heavy panel/TX load finished, starting `BatterySamplerPolicy`'s post-load holdoff
    /// once no overlapping external load remains active.
    pub fn end_panel_load(&mut self) -> bool {
        if !self.panel_load_active() || self.adc_task != AdcTask::None {
            return false;
        }
        if let Some(load_tok) = self.load_lock.take_for_reap() {
            load_tok.release();
        }
        if !self.external_load_active {
            self.battery.note_tx_end(self.now_ms);
        }
        self.idle.reset_idle();
        true
    }

    /// Enter a periodic standalone idle-window wake between BLE events.
    pub fn enter_idle_timer(&mut self, headroom_us: u32) -> Result<bool, SleepLockCapacityError> {
        if self.power() != PowerState::LightSleep
            || self.wake_source != WakeSource::None
            || self.heavy_load_active()
        {
            return Ok(false);
        }
        let wake_tok = self.lock.acquire_linear_no_light_sleep()?;
        let _ = self.wake_lock.install_empty(wake_tok);
        self.wake_source = WakeSource::IdleTimer;
        self.ble_headroom_us = headroom_us;
        self.wdt_fed = false;
        Ok(true)
    }

    /// Start a resistor-ladder / pin SAR ADC read under an additional `NoLightSleep` token.
    ///
    /// Overlaps `RC_CAL` iff `!heavy_load_active()` and live BLE headroom meets `req_ble_headroom_us`.
    pub fn begin_ladder_adc(&mut self) -> Result<Option<AdcGuard<'a>>, SleepLockCapacityError> {
        if self.power() != PowerState::CpuAwake
            || self.wake_source == WakeSource::None
            || self.adc_task != AdcTask::None
        {
            return Ok(None);
        }
        let token = self.lock.acquire_linear_no_light_sleep()?;
        let generation = self.next_adc_generation();
        let overlap_rc_cal =
            !self.heavy_load_active() && self.ble_headroom_us >= self.cfg.req_ble_headroom_us;
        self.adc_task = AdcTask::Ladder;
        Ok(Some(AdcGuard {
            token,
            session_id: self.session_id,
            generation,
            overlap_rc_cal,
        }))
    }

    /// Finish the ladder ADC read, release its `NoLightSleep` token, and update live BLE headroom.
    ///
    /// Returns `Err(guard)` without mutating `self` or releasing `guard` if `guard` does not
    /// belong to this session's active ladder conversion.
    pub fn finish_ladder_adc(
        &mut self,
        guard: AdcGuard<'a>,
        live_ble_headroom_us: u32,
    ) -> Result<(), AdcGuard<'a>> {
        if !self.matches_guard(
            &guard.token,
            guard.session_id,
            guard.generation,
            AdcTask::Ladder,
        ) {
            return Err(guard);
        }
        if guard.overlap_rc_cal {
            let _ = self
                .scheduler
                .record_completion(SCAVENGE_HOOK_RC_CAL, self.now_ms, 0);
        }
        guard.token.release();
        self.adc_task = AdcTask::None;
        self.ble_headroom_us = live_ble_headroom_us;
        Ok(())
    }

    /// Acquire a switched-divider [`DividerGuard`] for a non-OCV pin/diagnostic ADC read.
    ///
    /// Decoupled from quiet-window OCV policy: requires **only** `CpuAwake` (`NoLightSleep`)
    /// and may run under heavy load without corrupting `BatterySamplerPolicy`.
    pub fn begin_switched_adc(
        &mut self,
    ) -> Result<Option<DividerGuard<'a>>, SleepLockCapacityError> {
        if self.power() != PowerState::CpuAwake
            || self.wake_source == WakeSource::None
            || self.adc_task != AdcTask::None
        {
            return Ok(None);
        }
        let token = self.lock.acquire_linear_no_light_sleep()?;
        let generation = self.next_adc_generation();
        self.adc_task = AdcTask::SwitchedPin;
        self.divider_enabled = true;
        Ok(Some(DividerGuard {
            token,
            session_id: self.session_id,
            generation,
        }))
    }

    /// Finish a non-OCV switched-divider ADC read, disabling the divider and releasing `NoLightSleep`.
    ///
    /// Returns `Err(guard)` without mutating `self` or releasing `guard` if `guard` does not
    /// belong to this session's active switched-divider conversion.
    pub fn finish_switched_adc(&mut self, guard: DividerGuard<'a>) -> Result<(), DividerGuard<'a>> {
        if !self.matches_guard(
            &guard.token,
            guard.session_id,
            guard.generation,
            AdcTask::SwitchedPin,
        ) {
            return Err(guard);
        }
        guard.token.release();
        self.adc_task = AdcTask::None;
        self.divider_enabled = false;
        Ok(())
    }

    /// Run headroom-exempt `HOOK_WDT` (`min_radio_headroom_us == 0`) even under tight BLE headroom.
    pub fn run_exempt_wdt(&mut self) -> bool {
        if self.power() != PowerState::CpuAwake || self.adc_task != AdcTask::None || self.wdt_fed {
            return false;
        }
        self.wdt_fed = true;
        let _ = self
            .scheduler
            .record_completion(SCAVENGE_HOOK_WDT, self.now_ms, 0);
        true
    }

    /// Attempt to start a quiet-window OCV battery sample under `NoLightSleep` + [`OcvGuard`].
    ///
    /// - Tight BLE headroom defers and ages `HOOK_BATTERY` priority (`<= 254`) via `WakeScheduler`.
    /// - Active load or post-load droop holdoff defers via `BatterySamplerPolicy` without enabling `batt_en`.
    pub fn try_begin_battery_ocv(&mut self) -> Result<OcvGuard<'a>, BatterySkipReason> {
        if self.power() != PowerState::CpuAwake {
            return Err(BatterySkipReason::NotAwake);
        }
        if self.adc_task != AdcTask::None {
            return Err(BatterySkipReason::AdcBusy);
        }
        if !self.batt_due() {
            return Err(BatterySkipReason::NotDue);
        }
        if self.ble_headroom_us < self.cfg.req_ble_headroom_us {
            let _ = self
                .scheduler
                .record_headroom_skip(SCAVENGE_HOOK_BATTERY, self.now_ms);
            self.batt_deferred_this_tick = true;
            return Err(BatterySkipReason::TightBleHeadroom);
        }
        if !self.battery.can_sample(self.now_ms) {
            self.batt_deferred_this_tick = true;
            return Err(BatterySkipReason::LoadDroopHoldoff);
        }
        let token = self
            .lock
            .acquire_linear_no_light_sleep()
            .map_err(|_| BatterySkipReason::LockFull)?;
        let generation = self.next_adc_generation();
        let _ = self
            .scheduler
            .record_completion(SCAVENGE_HOOK_BATTERY, self.now_ms, 0);
        self.adc_task = AdcTask::BatteryOcv;
        self.divider_enabled = true;
        Ok(OcvGuard {
            token,
            session_id: self.session_id,
            generation,
        })
    }

    /// Abort an in-flight OCV battery sample cleanly: disables `batt_en`, releases `NoLightSleep`,
    /// and re-queues `HOOK_BATTERY` so it retries on the next clean window.
    ///
    /// Returns `Err(guard)` without mutating `self` if `guard` does not match this session.
    pub fn abort_battery_ocv(&mut self, guard: OcvGuard<'a>) -> Result<(), OcvGuard<'a>> {
        if !self.matches_guard(
            &guard.token,
            guard.session_id,
            guard.generation,
            AdcTask::BatteryOcv,
        ) {
            return Err(guard);
        }
        guard.token.release();
        self.adc_task = AdcTask::None;
        self.divider_enabled = false;
        self.batt_deferred_this_tick = false;
        let _ = self.scheduler.enqueue(SCAVENGE_HOOK_BATTERY);
        Ok(())
    }

    /// Finish a settled OCV battery sample: disables `batt_en`, releases `NoLightSleep`, and
    /// feeds `raw_mv` through `BatterySamplerPolicy` (median-of-3 + rounded integer EMA).
    ///
    /// Returns `Err(guard)` without mutating `self` if `guard` does not match this session.
    pub fn finish_battery_ocv(
        &mut self,
        guard: OcvGuard<'a>,
        raw_mv: u16,
    ) -> Result<Option<u16>, OcvGuard<'a>> {
        if !self.matches_guard(
            &guard.token,
            guard.session_id,
            guard.generation,
            AdcTask::BatteryOcv,
        ) {
            return Err(guard);
        }
        guard.token.release();
        self.adc_task = AdcTask::None;
        self.divider_enabled = false;
        self.batt_deferred_this_tick = true;
        Ok(self.battery.record_sample(self.now_ms, raw_mv))
    }

    /// Synchronize load state published atomically by a sibling cooperative task (e.g. EPD
    /// refresh or radio TX task updating `(load_active, load_seq)` across `u16::MAX -> 0`).
    ///
    /// Properly composes overlapping panel and external loads: neither source can prematurely
    /// clear the other in `BatterySamplerPolicy`, `heavy_load_active()` stays `true` while
    /// either is active (blocking `RC_CAL` overlap, idle accumulation, and deep sleep), and
    /// post-load droop holdoff starts only once the final overlapping load ends.
    pub fn sync_external_load(&mut self, load_active: bool, load_seq: u16) {
        let seq_advanced = load_seq != self.last_external_load_seq;
        let ext_ended =
            (self.external_load_active && !load_active) || (!load_active && seq_advanced);
        self.last_external_load_seq = load_seq;
        self.external_load_active = load_active;
        if load_active {
            self.battery.note_tx_start();
            self.idle.reset_idle();
        } else if ext_ended && !self.panel_load_active() {
            self.battery.note_tx_end(self.now_ms);
            self.idle.reset_idle();
        }
    }

    /// Complete the forced-awake cycle, releasing this session's outer `NoLightSleep` token.
    ///
    /// Safe under cooperative concurrency: checks this session's own `adc_task`, `divider_enabled`,
    /// and `wake_lock` rather than requiring global `lock.active_light_guards() == 1`, so sibling
    /// tasks holding concurrent `SleepGuard`s on `&SleepLock` never block session cleanup (while
    /// `lock.can_light_sleep()` / `try_enter_deep_sleep()` remain inhibited until siblings finish).
    pub fn return_to_light_sleep(&mut self) -> bool {
        if self.power() != PowerState::CpuAwake
            || self.adc_task != AdcTask::None
            || self.divider_enabled
            || !self.wake_lock.is_occupied()
        {
            return false;
        }
        if let Some(wake_tok) = self.wake_lock.take_for_reap() {
            wake_tok.release();
        }
        self.wake_source = WakeSource::None;
        true
    }

    /// Admit timed `< 1 uA` `DeepSleep` iff `LightSleep`, `lock.can_deep_sleep()`, divider off,
    /// and `idle_ticks() >= idle_deep_sleep_ticks`.
    pub fn try_enter_deep_sleep(&mut self) -> bool {
        if self.power() != PowerState::LightSleep
            || self.adc_task != AdcTask::None
            || self.divider_enabled
            || !self.lock.can_deep_sleep()
            || self.ble_connected()
            || self.heavy_load_active()
            || self.idle_ticks() < self.cfg.idle_deep_sleep_ticks
        {
            return false;
        }
        self.entered_deep_sleep = true;
        self.wake_source = WakeSource::None;
        true
    }

    /// Release any held linear `SleepLockToken`s on explicit reset/teardown.
    ///
    /// Refuses (`false`, non-mutating) while an outstanding ADC conversion guard is still live,
    /// preventing logical state reset while a caller holds `AdcGuard` / `DividerGuard` / `OcvGuard`.
    #[must_use]
    pub fn teardown(&mut self) -> bool {
        if self.adc_task != AdcTask::None || self.divider_enabled {
            return false;
        }
        if let Some(tok) = self.wake_lock.take_for_reap() {
            tok.release();
        }
        if let Some(tok) = self.ble_lock.take_for_reap() {
            tok.release();
        }
        if let Some(tok) = self.load_lock.take_for_reap() {
            tok.release();
        }
        self.external_load_active = false;
        self.wake_source = WakeSource::None;
        self.entered_deep_sleep = false;
        true
    }
}
