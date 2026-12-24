//! Async forced-awake `Overlap` + `PostWake` scheduler runner over [`miser::wake_hooks`]
//! and [`miser::sleep_lock::SleepLock`].

use core::future::Future;

use embassy_futures::join::join;
use embassy_futures::select::{select, Either};
use embassy_time::{Duration, Instant, Timer};
use miser::sleep_lock::SleepLock;
use miser::wake_hooks::{HookSpec, WakePlan, WakeQueue, WakeScheduler};

/// Outcome summary of one forced-awake execution cycle.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct WakeCycleReport<const N: usize, Out> {
    pub mandatory_output: Out,
    pub plan: WakePlan<N>,
    pub overlap_executed: u8,
    pub overlap_deferred: u8,
    pub post_wake_executed: u8,
    pub post_wake_deferred: u8,
}

/// Async Embassy runner packing periodic/deferred jobs into existing forced-awake slots.
pub struct HypnosRunner<const N: usize> {
    scheduler: WakeScheduler<N>,
    queue: WakeQueue,
}

impl<const N: usize> HypnosRunner<N> {
    pub const fn new(per_wake_budget_us: u32, radio_headroom_margin_us: u32) -> Self {
        Self {
            scheduler: WakeScheduler::new(per_wake_budget_us, radio_headroom_margin_us),
            queue: WakeQueue::new(),
        }
    }

    pub fn register(&mut self, spec: HookSpec) -> bool {
        self.scheduler.register(spec)
    }

    pub fn unregister(&mut self, id: u8) -> bool {
        self.scheduler.unregister(id)
    }

    pub fn defer(&mut self, id: u8) -> bool {
        self.queue.enqueue(id)
    }

    pub const fn scheduler(&self) -> &WakeScheduler<N> {
        &self.scheduler
    }

    pub fn scheduler_mut(&mut self) -> &mut WakeScheduler<N> {
        &mut self.scheduler
    }

    /// Remaining headroom in microseconds until `next_deadline` (`Some(0)` if already passed).
    pub fn headroom_until(now: Instant, next_deadline: Option<Instant>) -> Option<u32> {
        let deadline = next_deadline?;
        if now >= deadline {
            return Some(0);
        }
        let delta_us = deadline.duration_since(now).as_micros();
        Some(delta_us.min(u64::from(u32::MAX)) as u32)
    }

    /// Run a forced-awake cycle under a `SleepLock::acquire_no_light_sleep()` guard.
    ///
    /// - Launches planned `Overlap` hooks concurrently with `mandatory` via [`join`],
    ///   re-checking live headroom before subsequent `Overlap` hooks (`idx > 0`).
    /// - Re-checks live headroom before every planned `PostWake` hook, cleanly deferring
    ///   hooks whose required headroom is no longer available.
    /// - Always releases the `SleepLock` guard when returning or when the future is dropped.
    pub async fn run_forced_wake<Mandatory, Out, HookFn, HookFut>(
        &mut self,
        lock: &SleepLock,
        next_radio_deadline: Option<Instant>,
        early_window_ms: u32,
        mandatory: Mandatory,
        mut run_hook: HookFn,
    ) -> WakeCycleReport<N, Out>
    where
        Mandatory: Future<Output = Out>,
        HookFn: FnMut(u8) -> HookFut,
        HookFut: Future<Output = bool>,
    {
        let _light_guard = lock.acquire_no_light_sleep();
        let now = Instant::now();
        let now_ms = now.as_millis();
        self.scheduler.drain_queue(&mut self.queue);
        let headroom = Self::headroom_until(now, next_radio_deadline);
        let plan = self
            .scheduler
            .plan_opportunistic(now_ms, 0, headroom, early_window_ms);

        let mut overlap_req = [0u32; N];
        for (slot, &id) in plan.overlap.as_slice().iter().enumerate() {
            if slot < N {
                overlap_req[slot] = self.scheduler.required_headroom_us(id);
            }
        }

        let mut overlap_results = [(0u8, 0u32, false); N];
        let overlap_count = plan.overlap.len();
        let overlap_fut = async {
            let mut recorded = 0usize;
            for (idx, &id) in plan.overlap.as_slice().iter().enumerate() {
                let start = Instant::now();
                if idx > 0 && idx < N && overlap_req[idx] > 0 {
                    let avail = Self::headroom_until(start, next_radio_deadline);
                    if matches!(avail, Some(h) if h < overlap_req[idx]) {
                        overlap_results[recorded] = (id, 0, false);
                        recorded += 1;
                        continue;
                    }
                }
                let completed = run_hook(id).await;
                let elapsed_us = start.elapsed().as_micros().min(u64::from(u32::MAX)) as u32;
                if recorded < N {
                    overlap_results[recorded] = (id, elapsed_us, completed);
                    recorded += 1;
                }
            }
            recorded
        };

        let (mandatory_output, overlap_recorded) = join(mandatory, overlap_fut).await;
        let finish_ms = Instant::now().as_millis();
        let mut overlap_executed: u8 = 0;
        let mut overlap_deferred: u8 = 0;
        for &(id, elapsed_us, completed) in &overlap_results[..overlap_recorded.min(overlap_count)]
        {
            let _ = self
                .scheduler
                .record_completion_with_status(id, finish_ms, elapsed_us, completed);
            if completed {
                overlap_executed = overlap_executed.saturating_add(1);
            } else {
                overlap_deferred = overlap_deferred.saturating_add(1);
            }
        }

        let mut post_wake_executed: u8 = 0;
        let mut post_wake_deferred: u8 = 0;
        for &id in plan.post_wake.as_slice() {
            let check_now = Instant::now();
            let req = self.scheduler.required_headroom_us(id);
            let avail = Self::headroom_until(check_now, next_radio_deadline);
            let still_safe = match avail {
                Some(h) if req > 0 => h >= req,
                _ => true,
            };
            if !still_safe {
                let _ = self.scheduler.record_completion_with_status(
                    id,
                    check_now.as_millis(),
                    0,
                    false,
                );
                post_wake_deferred = post_wake_deferred.saturating_add(1);
                continue;
            }
            let completed = run_hook(id).await;
            let elapsed_us = check_now.elapsed().as_micros().min(u64::from(u32::MAX)) as u32;
            let _ = self.scheduler.record_completion_with_status(
                id,
                Instant::now().as_millis(),
                elapsed_us,
                completed,
            );
            if completed {
                post_wake_executed = post_wake_executed.saturating_add(1);
            } else {
                post_wake_deferred = post_wake_deferred.saturating_add(1);
            }
        }

        WakeCycleReport {
            mandatory_output,
            plan,
            overlap_executed,
            overlap_deferred,
            post_wake_executed,
            post_wake_deferred,
        }
    }

    /// Sleep until the earliest due hook or `max_sleep`, whichever comes first.
    pub async fn sleep_until_next_due(&self, max_sleep: Duration) {
        let now_ms = Instant::now().as_millis();
        let wait = match self.scheduler.next_due_ms(now_ms) {
            Some(due_ms) if due_ms <= now_ms => return,
            Some(due_ms) => Duration::from_millis(due_ms - now_ms).min(max_sleep),
            None => max_sleep,
        };
        Timer::after(wait).await;
    }

    /// Wait until `lock.can_deep_sleep()` becomes `true` or `timeout` elapses.
    /// Returns `true` if deep sleep became permitted before timeout.
    pub async fn wait_for_deep_sleep_window(lock: &SleepLock, timeout: Duration) -> bool {
        matches!(
            select(lock.wait_can_deep_sleep(), Timer::after(timeout)).await,
            Either::First(())
        )
    }
}
