//! Two-stage adaptive radio poll cadence (`RadioCadence`) and transport-level
//! high-energy radio wakelock trait (`RadioEnergyController`).
//!
//! - **Idle**: slow parent poll / CSL / sleep cadence.
//! - **Active**: fast poll / high-energy RX during active commands or transfers.
//! - **Grace**: keeps fast cadence for `grace_ms` after transfer completion so
//!   follow-up queries don't hit a slow-poll stall, then relaxes to Idle.

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct RadioCadenceConfig {
    pub idle_poll_ms: u32,
    pub active_poll_ms: u32,
    pub grace_ms: u32,
}

impl Default for RadioCadenceConfig {
    fn default() -> Self {
        Self {
            idle_poll_ms: 3_000,
            active_poll_ms: 15,
            grace_ms: 2_000,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RadioCadenceState {
    Idle,
    Active,
    Grace { until_ms: u64 },
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct RadioCadence {
    config: RadioCadenceConfig,
    state: RadioCadenceState,
}

impl RadioCadence {
    pub const fn new(config: RadioCadenceConfig) -> Self {
        Self {
            config,
            state: RadioCadenceState::Idle,
        }
    }

    pub const fn state(&self) -> RadioCadenceState {
        self.state
    }

    /// Returns the millisecond deadline at which [`RadioCadenceState::Grace`]
    /// relaxes to [`RadioCadenceState::Idle`], if currently in grace.
    pub const fn grace_deadline_ms(&self) -> Option<u64> {
        match self.state {
            RadioCadenceState::Grace { until_ms } => Some(until_ms),
            RadioCadenceState::Idle | RadioCadenceState::Active => None,
        }
    }

    /// Evaluates whether the radio should remain in high-energy mode at
    /// `now_ms`, automatically relaxing expired [`RadioCadenceState::Grace`]
    /// to [`RadioCadenceState::Idle`].
    pub fn is_high_energy(&mut self, now_ms: u64) -> bool {
        let _ = self.poll_interval_ms(now_ms);
        !matches!(self.state, RadioCadenceState::Idle)
    }

    /// Evaluates the desired poll period at `now_ms`, automatically relaxing
    /// from [`RadioCadenceState::Grace`] to [`RadioCadenceState::Idle`] once
    /// `now_ms >= until_ms`.
    pub fn poll_interval_ms(&mut self, now_ms: u64) -> u32 {
        if let RadioCadenceState::Grace { until_ms } = self.state {
            if now_ms >= until_ms {
                self.state = RadioCadenceState::Idle;
            }
        }
        match self.state {
            RadioCadenceState::Idle => self.config.idle_poll_ms,
            RadioCadenceState::Active | RadioCadenceState::Grace { .. } => {
                self.config.active_poll_ms
            }
        }
    }

    /// Records inbound command/transfer activity; enters fast poll immediately.
    pub fn on_activity(&mut self, now_ms: u64, upload_active: bool) -> u32 {
        self.state = if upload_active {
            RadioCadenceState::Active
        } else {
            RadioCadenceState::Grace {
                until_ms: now_ms.saturating_add(u64::from(self.config.grace_ms)),
            }
        };
        self.config.active_poll_ms
    }

    /// Enters the post-transfer grace window (e.g., after transfer completion).
    pub fn on_transfer_done(&mut self, now_ms: u64) -> u32 {
        if self.config.grace_ms == 0 {
            self.state = RadioCadenceState::Idle;
            self.config.idle_poll_ms
        } else {
            self.state = RadioCadenceState::Grace {
                until_ms: now_ms.saturating_add(u64::from(self.config.grace_ms)),
            };
            self.config.active_poll_ms
        }
    }

    /// Immediately relaxes to slow idle poll before a blocking maintenance or
    /// display-refresh phase where the radio does not need to stay active.
    pub fn on_refresh_start(&mut self) -> u32 {
        self.state = RadioCadenceState::Idle;
        self.config.idle_poll_ms
    }

    /// Immediately relaxes to slow idle poll (e.g., after clean link teardown).
    pub fn on_disconnect(&mut self) -> u32 {
        self.state = RadioCadenceState::Idle;
        self.config.idle_poll_ms
    }
}

/// Transport-level high-energy radio state controller (e.g., Thread active
/// `rx_on_when_idle` wakelock or LoRa/Wi-Fi continuous-RX hold). Kept separate
/// from payload sinks so drivers never own radio power state.
pub trait RadioEnergyController {
    /// Transitions the radio between high-energy active mode (`true`) and
    /// low-power sleepy/CSL mode (`false`).
    fn set_high_energy(&mut self, active: bool);
}

impl RadioEnergyController for () {
    fn set_high_energy(&mut self, _active: bool) {}
}
