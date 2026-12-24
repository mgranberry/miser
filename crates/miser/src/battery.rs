//! Idle-OCV battery sampling policy and NOR flash voltage safety checks (`#![no_std]`, integer-only).
//!
//! Resists high-current load voltage droop (LoRa PA TX, EPD refresh) via active-load + post-load
//! settling holdoff (`sync_load_state` across `u16::MAX -> 0` wraparound), minimum sampling
//! interval, rotating 3-sample median filter (`window_idx` decoupled from `window_len` so sample
//! 4+ rotates across all 3 slots), and rounded integer EMA (`1 / 2^ema_alpha_shift`).

/// Supported primary and rechargeable cell chemistries.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum BatteryChemistry {
    LiIon = 0,
    LiFePO4 = 1,
    LiMnO2 = 2,
    Alkaline = 3,
}

impl BatteryChemistry {
    pub const fn from_u8(v: u8) -> Option<Self> {
        match v {
            0 => Some(Self::LiIon),
            1 => Some(Self::LiFePO4),
            2 => Some(Self::LiMnO2),
            3 => Some(Self::Alkaline),
            _ => None,
        }
    }

    pub const fn min_flash_write_mv(self) -> u16 {
        match self {
            Self::LiIon => 3_300,
            Self::LiFePO4 => 2_900,
            Self::LiMnO2 => 2_600,
            Self::Alkaline => 2_400,
        }
    }
}

pub const fn is_battery_safe_for_flash_write(chemistry: BatteryChemistry, mv: u16) -> bool {
    mv >= chemistry.min_flash_write_mv()
}

/// Idle-OCV battery sampling policy resisting high-current TX / refresh voltage droop.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct BatterySamplerPolicy {
    post_tx_holdoff_ms: u64,
    min_interval_ms: u64,
    ema_alpha_shift: u8,
    tx_active: bool,
    last_tx_seq: u16,
    last_tx_end_ms: u64,
    has_tx: bool,
    last_sample_ms: Option<u64>,
    recent_mv: [u16; 3],
    window_len: u8,
    window_idx: u8,
    ema_mv: Option<u16>,
}

impl BatterySamplerPolicy {
    pub const fn new(post_tx_holdoff_ms: u64, min_interval_ms: u64, ema_alpha_shift: u8) -> Self {
        let shift = if ema_alpha_shift < 1 {
            1
        } else if ema_alpha_shift > 4 {
            4
        } else {
            ema_alpha_shift
        };
        Self {
            post_tx_holdoff_ms,
            min_interval_ms,
            ema_alpha_shift: shift,
            tx_active: false,
            last_tx_seq: 0,
            last_tx_end_ms: 0,
            has_tx: false,
            last_sample_ms: None,
            recent_mv: [0; 3],
            window_len: 0,
            window_idx: 0,
            ema_mv: None,
        }
    }

    pub const fn post_tx_holdoff_ms(&self) -> u64 {
        self.post_tx_holdoff_ms
    }

    pub const fn min_interval_ms(&self) -> u64 {
        self.min_interval_ms
    }

    pub const fn ema_alpha_shift(&self) -> u8 {
        self.ema_alpha_shift
    }

    pub fn note_tx_start(&mut self) {
        self.tx_active = true;
    }

    pub fn note_tx_end(&mut self, now_ms: u64) {
        self.tx_active = false;
        if !self.has_tx || now_ms >= self.last_tx_end_ms {
            self.last_tx_end_ms = now_ms;
        }
        self.has_tx = true;
    }

    pub fn sync_load_state(&mut self, load_active: bool, load_seq: u16, now_ms: u64) {
        let seq_advanced = load_seq != self.last_tx_seq;
        self.last_tx_seq = load_seq;
        let ended_now = (self.tx_active && !load_active) || (!load_active && seq_advanced);
        self.tx_active = load_active;
        if ended_now {
            self.note_tx_end(now_ms);
        }
    }

    pub const fn can_sample(&self, now_ms: u64) -> bool {
        if self.tx_active {
            return false;
        }
        if self.has_tx && now_ms < self.last_tx_end_ms.saturating_add(self.post_tx_holdoff_ms) {
            return false;
        }
        match self.last_sample_ms {
            Some(prev) => now_ms >= prev.saturating_add(self.min_interval_ms),
            None => true,
        }
    }

    pub const fn ema_mv(&self) -> Option<u16> {
        self.ema_mv
    }

    pub fn record_sample(&mut self, now_ms: u64, raw_mv: u16) -> Option<u16> {
        if !self.can_sample(now_ms) {
            return None;
        }
        self.last_sample_ms = Some(now_ms);
        let idx = self.window_idx as usize;
        self.recent_mv[idx] = raw_mv;
        self.window_idx = ((idx + 1) % 3) as u8;
        if self.window_len < 3 {
            self.window_len += 1;
        }

        let med = match self.window_len {
            1 => self.recent_mv[0],
            2 => (u32::from(self.recent_mv[0]) + u32::from(self.recent_mv[1])).div_ceil(2) as u16,
            _ => median3_u16(self.recent_mv[0], self.recent_mv[1], self.recent_mv[2]),
        };

        let next_ema = match self.ema_mv {
            None => med as u32,
            Some(prev) => {
                let shift = self.ema_alpha_shift as u32;
                let weight = (1u32 << shift) - 1;
                let round = 1u32 << (shift - 1);
                (((prev as u32) * weight) + (med as u32) + round) >> shift
            }
        } as u16;
        self.ema_mv = Some(next_ema);
        Some(next_ema)
    }

    pub fn reset(&mut self) {
        self.tx_active = false;
        self.last_tx_seq = 0;
        self.last_tx_end_ms = 0;
        self.has_tx = false;
        self.last_sample_ms = None;
        self.recent_mv = [0; 3];
        self.window_len = 0;
        self.window_idx = 0;
        self.ema_mv = None;
    }
}

pub const fn median3_u16(a: u16, b: u16, c: u16) -> u16 {
    if (a <= b && b <= c) || (c <= b && b <= a) {
        b
    } else if (b <= a && a <= c) || (c <= a && a <= b) {
        a
    } else {
        c
    }
}
