//! Quiet-wake piggyback hook scheduler for packing periodic/deferred jobs into
//! existing forced-awake slots (`Overlap` + `PostWake`, aging `< 255`, headroom safety margin).

pub const MAX_AGED_PRIORITY: u8 = u8::MAX - 1;

#[cfg(all(target_has_atomic = "32", not(all(test, loom))))]
use core::sync::atomic::{AtomicU32, Ordering};
#[cfg(all(target_has_atomic = "32", all(test, loom)))]
use loom::sync::atomic::{AtomicU32, Ordering};

/// Compact 32-slot bitmask queue for deferring hook IDs (`id < 32`) to the next wake.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct WakeQueue {
    pending: u32,
}

impl WakeQueue {
    pub const fn new() -> Self {
        Self { pending: 0 }
    }

    pub fn enqueue(&mut self, id: u8) -> bool {
        if id >= 32 {
            return false;
        }
        self.pending |= 1u32 << id;
        true
    }

    pub fn take_mask(&mut self) -> u32 {
        let mask = self.pending;
        self.pending = 0;
        mask
    }

    pub const fn is_empty(&self) -> bool {
        self.pending == 0
    }
}

/// ISR- and cross-task-safe lock-free 32-slot bitmask queue (`fetch_or` / `swap(0)`).
#[cfg(target_has_atomic = "32")]
#[derive(Debug)]
pub struct AtomicWakeQueue {
    pending: AtomicU32,
}

#[cfg(all(target_has_atomic = "32", not(all(test, loom))))]
impl Default for AtomicWakeQueue {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(target_has_atomic = "32")]
impl AtomicWakeQueue {
    #[cfg(not(all(test, loom)))]
    pub const fn new() -> Self {
        Self {
            pending: AtomicU32::new(0),
        }
    }

    #[cfg(all(test, loom))]
    pub fn new() -> Self {
        Self {
            pending: AtomicU32::new(0),
        }
    }

    pub fn enqueue(&self, id: u8) -> bool {
        if id >= 32 {
            return false;
        }
        self.pending.fetch_or(1u32 << id, Ordering::AcqRel);
        true
    }

    pub fn take_mask(&self) -> u32 {
        self.pending.swap(0, Ordering::AcqRel)
    }

    pub fn is_empty(&self) -> bool {
        self.pending.load(Ordering::Acquire) == 0
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum WakePhase {
    Overlap = 0,
    PostWake = 1,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct HookSpec {
    pub id: u8,
    pub priority: u8,
    pub phase: WakePhase,
    pub interval_ms: u32,
    pub budget_us: u32,
    pub min_radio_headroom_us: u32,
    pub max_overruns: u8,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum HookOutcome {
    Completed,
    Deferred,
    Error,
    Overran,
    Suspended,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct HookStats {
    pub runs: u32,
    pub overruns: u16,
    pub consecutive_overruns: u8,
    pub skipped_headroom: u16,
    pub skipped_budget: u16,
    pub deferred: u16,
    pub suspended: bool,
    pub max_elapsed_us: u32,
}

impl HookStats {
    pub const EMPTY: Self = Self {
        runs: 0,
        overruns: 0,
        consecutive_overruns: 0,
        skipped_headroom: 0,
        skipped_budget: 0,
        deferred: 0,
        suspended: false,
        max_elapsed_us: 0,
    };
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct HookList<const N: usize> {
    ids: [u8; N],
    len: usize,
}

impl<const N: usize> Default for HookList<N> {
    fn default() -> Self {
        Self::new()
    }
}

impl<const N: usize> HookList<N> {
    pub const fn new() -> Self {
        Self {
            ids: [0; N],
            len: 0,
        }
    }

    pub const fn len(&self) -> usize {
        self.len
    }

    pub const fn is_empty(&self) -> bool {
        self.len == 0
    }

    pub fn push(&mut self, id: u8) -> bool {
        if self.len >= N {
            return false;
        }
        self.ids[self.len] = id;
        self.len += 1;
        true
    }

    pub fn get(&self, idx: usize) -> Option<u8> {
        if idx < self.len {
            Some(self.ids[idx])
        } else {
            None
        }
    }

    pub fn as_slice(&self) -> &[u8] {
        &self.ids[..self.len]
    }

    pub fn contains(&self, id: u8) -> bool {
        let mut i = 0;
        while i < self.len {
            if self.ids[i] == id {
                return true;
            }
            i += 1;
        }
        false
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct WakePlan<const N: usize> {
    pub overlap: HookList<N>,
    pub post_wake: HookList<N>,
    pub planned_post_wake_us: u32,
    pub skipped_budget: u8,
    pub skipped_headroom: u8,
    pub skipped_suspended: u8,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Slot {
    spec: HookSpec,
    stats: HookStats,
    last_run_ms: Option<u64>,
    age: u8,
    queued: bool,
}

impl Slot {
    const fn effective_priority(&self) -> u8 {
        if self.spec.priority == u8::MAX {
            u8::MAX
        } else {
            let aged = self.spec.priority.saturating_add(self.age);
            if aged > MAX_AGED_PRIORITY {
                MAX_AGED_PRIORITY
            } else {
                aged
            }
        }
    }

    const fn is_due_raw(&self, now_ms: u64, queued_mask: u32, early_window_ms: u32) -> bool {
        if self.queued || (self.spec.id < 32 && ((queued_mask & (1u32 << self.spec.id)) != 0)) {
            return true;
        }
        if self.spec.interval_ms == 0 {
            return false;
        }
        let threshold = self.spec.interval_ms.saturating_sub(early_window_ms) as u64;
        match self.last_run_ms {
            None => true,
            Some(prev) => now_ms.saturating_sub(prev) >= threshold,
        }
    }
}

/// Single source of truth for minimum headroom required to launch a hook (`0` when `min_headroom_us == 0`).
pub const fn required_headroom_for_budget(
    min_headroom_us: u32,
    budget_us: u32,
    safety_margin_us: u32,
) -> u32 {
    if min_headroom_us == 0 {
        return 0;
    }
    let with_margin = budget_us.saturating_add(safety_margin_us);
    if min_headroom_us >= with_margin {
        min_headroom_us
    } else {
        with_margin
    }
}

const fn has_headroom(
    spec: HookSpec,
    safety_margin_us: u32,
    radio_headroom_us: Option<u32>,
) -> bool {
    let req =
        required_headroom_for_budget(spec.min_radio_headroom_us, spec.budget_us, safety_margin_us);
    if req == 0 {
        return true;
    }
    match radio_headroom_us {
        Some(avail) => avail >= req,
        None => true,
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct WakeScheduler<const N: usize> {
    slots: [Option<Slot>; N],
    len: usize,
    per_wake_budget_us: u32,
    radio_headroom_margin_us: u32,
}

impl<const N: usize> WakeScheduler<N> {
    pub const fn new(per_wake_budget_us: u32, radio_headroom_margin_us: u32) -> Self {
        Self {
            slots: [None; N],
            len: 0,
            per_wake_budget_us,
            radio_headroom_margin_us,
        }
    }

    pub const fn len(&self) -> usize {
        self.len
    }

    pub const fn is_empty(&self) -> bool {
        self.len == 0
    }

    fn find_index(&self, id: u8) -> Option<usize> {
        let mut i = 0;
        while i < self.len {
            if let Some(ref s) = self.slots[i] {
                if s.spec.id == id {
                    return Some(i);
                }
            }
            i += 1;
        }
        None
    }

    pub fn register(&mut self, spec: HookSpec) -> bool {
        if self.len >= N || self.find_index(spec.id).is_some() {
            return false;
        }
        let mut insert_at = self.len;
        while insert_at > 0 {
            let prev_prio = match self.slots[insert_at - 1] {
                Some(ref s) => s.effective_priority(),
                None => 0,
            };
            if prev_prio >= spec.priority {
                break;
            }
            self.slots[insert_at] = self.slots[insert_at - 1];
            insert_at -= 1;
        }
        self.slots[insert_at] = Some(Slot {
            spec,
            stats: HookStats::EMPTY,
            last_run_ms: None,
            age: 0,
            queued: false,
        });
        self.len += 1;
        true
    }

    pub fn unregister(&mut self, id: u8) -> bool {
        let Some(idx) = self.find_index(id) else {
            return false;
        };
        let mut i = idx;
        while i + 1 < self.len {
            self.slots[i] = self.slots[i + 1];
            i += 1;
        }
        self.len -= 1;
        self.slots[self.len] = None;
        true
    }

    pub fn enqueue(&mut self, id: u8) -> bool {
        let Some(idx) = self.find_index(id) else {
            return false;
        };
        if let Some(ref mut s) = self.slots[idx] {
            s.queued = true;
            return true;
        }
        false
    }

    pub fn drain_mask(&mut self, mut mask: u32) {
        while mask != 0 {
            let id = mask.trailing_zeros() as u8;
            let _ = self.enqueue(id);
            mask &= mask - 1;
        }
    }

    pub fn drain_queue(&mut self, queue: &mut WakeQueue) {
        self.drain_mask(queue.take_mask());
    }

    #[cfg(target_has_atomic = "32")]
    pub fn drain_atomic_queue(&mut self, queue: &AtomicWakeQueue) {
        self.drain_mask(queue.take_mask());
    }

    pub fn unsuspend(&mut self, id: u8) -> bool {
        let Some(idx) = self.find_index(id) else {
            return false;
        };
        if let Some(ref mut s) = self.slots[idx] {
            s.stats.suspended = false;
            s.stats.consecutive_overruns = 0;
            return true;
        }
        false
    }

    pub fn required_headroom_us(&self, id: u8) -> u32 {
        let Some(idx) = self.find_index(id) else {
            return 0;
        };
        match self.slots[idx] {
            Some(ref s) => required_headroom_for_budget(
                s.spec.min_radio_headroom_us,
                s.spec.budget_us,
                self.radio_headroom_margin_us,
            ),
            None => 0,
        }
    }

    pub fn next_due_ms(&self, now_ms: u64) -> Option<u64> {
        let mut earliest: Option<u64> = None;
        let mut i = 0;
        while i < self.len {
            if let Some(ref s) = self.slots[i] {
                if !s.stats.suspended {
                    let due = if s.queued {
                        Some(now_ms)
                    } else if s.spec.interval_ms > 0 {
                        Some(match s.last_run_ms {
                            None => now_ms,
                            Some(prev) => prev.saturating_add(s.spec.interval_ms as u64),
                        })
                    } else {
                        None
                    };
                    if let Some(d) = due {
                        earliest = Some(match earliest {
                            Some(cur) if cur <= d => cur,
                            _ => d,
                        });
                    }
                }
            }
            i += 1;
        }
        earliest
    }

    /// Earliest due timestamp (`ms`) among non-suspended hooks whose required radio headroom
    /// still fits before `deadline_ms` (if `Some`), preventing a headroom-blocked queued hook
    /// from masking a runnable periodic hook (such as RC calibration).
    pub fn next_runnable_due_ms(&self, now_ms: u64, deadline_ms: Option<u64>) -> Option<u64> {
        let mut earliest: Option<u64> = None;
        let mut i = 0;
        while i < self.len {
            if let Some(ref s) = self.slots[i] {
                if !s.stats.suspended {
                    let due = if s.queued {
                        Some(now_ms)
                    } else if s.spec.interval_ms > 0 {
                        Some(match s.last_run_ms {
                            None => now_ms,
                            Some(prev) => prev.saturating_add(s.spec.interval_ms as u64),
                        })
                    } else {
                        None
                    };
                    if let Some(d) = due {
                        let fits_deadline = match deadline_ms {
                            Some(dl) => {
                                if d >= dl {
                                    false
                                } else {
                                    let req_us = self.required_headroom_us(s.spec.id) as u64;
                                    let avail_us = dl.saturating_sub(d).saturating_mul(1_000);
                                    req_us == 0 || avail_us >= req_us
                                }
                            }
                            None => true,
                        };
                        if fits_deadline {
                            earliest = Some(match earliest {
                                Some(cur) if cur <= d => cur,
                                _ => d,
                            });
                        }
                    }
                }
            }
            i += 1;
        }
        earliest
    }

    pub fn plan_wake(
        &mut self,
        now_ms: u64,
        queued_mask: u32,
        radio_headroom_us: Option<u32>,
    ) -> WakePlan<N> {
        self.plan_opportunistic(now_ms, queued_mask, radio_headroom_us, 0)
    }

    pub fn plan_opportunistic(
        &mut self,
        now_ms: u64,
        queued_mask: u32,
        radio_headroom_us: Option<u32>,
        early_window_ms: u32,
    ) -> WakePlan<N> {
        let mut plan = WakePlan {
            overlap: HookList::new(),
            post_wake: HookList::new(),
            planned_post_wake_us: 0,
            skipped_budget: 0,
            skipped_headroom: 0,
            skipped_suspended: 0,
        };
        if self.len == 0 {
            return plan;
        }

        let safe_headroom_us =
            radio_headroom_us.map(|h| h.saturating_sub(self.radio_headroom_margin_us));
        let margin_us = self.radio_headroom_margin_us;
        let wake_budget_us = self.per_wake_budget_us;

        let mut idx = 0;
        while idx < self.len {
            let Some(mut slot) = self.slots[idx] else {
                idx += 1;
                continue;
            };
            if !slot.is_due_raw(now_ms, queued_mask, early_window_ms) {
                idx += 1;
                continue;
            }
            let strictly_due = slot.is_due_raw(now_ms, queued_mask, 0);
            if slot.stats.suspended {
                if strictly_due {
                    plan.skipped_suspended = plan.skipped_suspended.saturating_add(1);
                }
                idx += 1;
                continue;
            }

            match slot.spec.phase {
                WakePhase::Overlap => {
                    if !has_headroom(slot.spec, margin_us, radio_headroom_us) {
                        if strictly_due {
                            slot.stats.skipped_headroom =
                                slot.stats.skipped_headroom.saturating_add(1);
                            slot.age = slot.age.saturating_add(1);
                            self.slots[idx] = Some(slot);
                            self.bubble_up(idx);
                            plan.skipped_headroom = plan.skipped_headroom.saturating_add(1);
                        }
                    } else {
                        let _ = plan.overlap.push(slot.spec.id);
                    }
                }
                WakePhase::PostWake => {
                    let exempt = slot.spec.min_radio_headroom_us == 0;
                    let next_post_us = plan
                        .planned_post_wake_us
                        .saturating_add(slot.spec.budget_us);
                    let headroom_ok = exempt
                        || (has_headroom(slot.spec, margin_us, radio_headroom_us)
                            && match safe_headroom_us {
                                Some(safe_us) => next_post_us <= safe_us,
                                None => true,
                            });
                    let budget_ok = wake_budget_us == 0 || next_post_us <= wake_budget_us;

                    if !(headroom_ok && budget_ok) {
                        if strictly_due {
                            if !headroom_ok {
                                slot.stats.skipped_headroom =
                                    slot.stats.skipped_headroom.saturating_add(1);
                                plan.skipped_headroom = plan.skipped_headroom.saturating_add(1);
                            } else {
                                slot.stats.skipped_budget =
                                    slot.stats.skipped_budget.saturating_add(1);
                                plan.skipped_budget = plan.skipped_budget.saturating_add(1);
                            }
                            slot.age = slot.age.saturating_add(1);
                            self.slots[idx] = Some(slot);
                            self.bubble_up(idx);
                        }
                    } else {
                        let _ = plan.post_wake.push(slot.spec.id);
                        plan.planned_post_wake_us = next_post_us;
                    }
                }
            }
            idx += 1;
        }

        plan
    }

    pub fn record_completion(&mut self, id: u8, now_ms: u64, elapsed_us: u32) -> HookOutcome {
        self.record_completion_with_status(id, now_ms, elapsed_us, true)
    }

    pub fn record_completion_with_status(
        &mut self,
        id: u8,
        now_ms: u64,
        elapsed_us: u32,
        completed: bool,
    ) -> HookOutcome {
        let Some(idx) = self.find_index(id) else {
            return HookOutcome::Error;
        };
        let Some(mut slot) = self.slots[idx] else {
            return HookOutcome::Error;
        };

        slot.stats.runs = slot.stats.runs.saturating_add(1);
        if elapsed_us > slot.stats.max_elapsed_us {
            slot.stats.max_elapsed_us = elapsed_us;
        }

        let mut reset_age = false;
        if completed {
            slot.last_run_ms = Some(now_ms);
            slot.queued = false;
            if slot.age > 0 {
                slot.age = 0;
                reset_age = true;
            }
        } else {
            slot.stats.deferred = slot.stats.deferred.saturating_add(1);
        }

        let over_budget = slot.spec.budget_us > 0 && elapsed_us > slot.spec.budget_us;
        let outcome = if over_budget {
            slot.stats.overruns = slot.stats.overruns.saturating_add(1);
            slot.stats.consecutive_overruns = slot.stats.consecutive_overruns.saturating_add(1);
            if slot.spec.max_overruns > 0
                && slot.stats.consecutive_overruns >= slot.spec.max_overruns
            {
                slot.stats.suspended = true;
                HookOutcome::Suspended
            } else {
                HookOutcome::Overran
            }
        } else {
            slot.stats.consecutive_overruns = 0;
            if completed {
                HookOutcome::Completed
            } else {
                HookOutcome::Deferred
            }
        };

        self.slots[idx] = Some(slot);
        if reset_age {
            self.bubble_down(idx);
        }
        outcome
    }

    fn bubble_up(&mut self, mut idx: usize) {
        while idx > 0 {
            let cur = match self.slots[idx] {
                Some(ref s) => s.effective_priority(),
                None => 0,
            };
            let prev = match self.slots[idx - 1] {
                Some(ref s) => s.effective_priority(),
                None => 0,
            };
            if cur <= prev {
                break;
            }
            self.slots.swap(idx, idx - 1);
            idx -= 1;
        }
    }

    fn bubble_down(&mut self, mut idx: usize) {
        while idx + 1 < self.len {
            let cur = match self.slots[idx] {
                Some(ref s) => s.effective_priority(),
                None => 0,
            };
            let next = match self.slots[idx + 1] {
                Some(ref s) => s.effective_priority(),
                None => 0,
            };
            if cur >= next {
                break;
            }
            self.slots.swap(idx, idx + 1);
            idx += 1;
        }
    }

    pub fn stats(&self, id: u8) -> Option<HookStats> {
        let idx = self.find_index(id)?;
        self.slots[idx].map(|s| s.stats)
    }

    pub fn reset(&mut self) {
        self.slots = [None; N];
        self.len = 0;
    }
}
