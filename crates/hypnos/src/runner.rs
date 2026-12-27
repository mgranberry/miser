//! Async forced-awake `Overlap` + `PostWake` scheduler runner over [`miser::wake_hooks`]
//! and [`miser::sleep_lock::SleepLock`].

use core::future::Future;

use embassy_futures::join::join;
use embassy_futures::select::{select, Either};
use embassy_time::{Duration, Instant, Timer};
use miser::handoff::WakeAccess;
use miser::sleep_lock::{SleepLock, SleepLockCapacityError};
use miser::wake_hooks::{HookSpec, WakePlan, WakeQueue, WakeScheduler};

/// Outcome summary of one standalone maintenance wake cycle (no mandatory radio/app work).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct StandaloneWakeReport<const N: usize> {
    pub plan: WakePlan<N>,
    pub executed: u8,
    pub deferred: u8,
}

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

    fn hook_headroom_ok(&self, id: u8, now: Instant, next_radio_deadline: Option<Instant>) -> bool {
        let req = self.scheduler.required_headroom_us(id);
        if req == 0 {
            return true;
        }
        Self::headroom_until(now, next_radio_deadline).is_none_or(|avail| avail >= req)
    }

    fn record_overlap_outcomes(&mut self, results: &[(u8, u32, bool)], finish_ms: u64) -> (u8, u8) {
        let mut executed: u8 = 0;
        let mut deferred: u8 = 0;
        for &(id, elapsed_us, completed) in results {
            let _ = self
                .scheduler
                .record_completion_with_status(id, finish_ms, elapsed_us, completed);
            if completed {
                executed = executed.saturating_add(1);
            } else {
                deferred = deferred.saturating_add(1);
            }
        }
        (executed, deferred)
    }

    async fn run_headroom_checked_hook<HookFn, HookFut>(
        &mut self,
        id: u8,
        next_radio_deadline: Option<Instant>,
        run_hook: &mut HookFn,
    ) -> bool
    where
        HookFn: FnMut(u8) -> HookFut,
        HookFut: Future<Output = bool>,
    {
        let check_now = Instant::now();
        if !self.hook_headroom_ok(id, check_now, next_radio_deadline) {
            let _ =
                self.scheduler
                    .record_completion_with_status(id, check_now.as_millis(), 0, false);
            return false;
        }
        let completed = run_hook(id).await;
        let elapsed_us = check_now.elapsed().as_micros().min(u64::from(u32::MAX)) as u32;
        let _ = self.scheduler.record_completion_with_status(
            id,
            Instant::now().as_millis(),
            elapsed_us,
            completed,
        );
        completed
    }

    fn overlap_required_headrooms(&self, ids: &[u8]) -> [u32; N] {
        let mut reqs = [0u32; N];
        for (slot, &id) in ids.iter().enumerate().take(N) {
            reqs[slot] = self.scheduler.required_headroom_us(id);
        }
        reqs
    }

    async fn run_overlap_hooks<HookFn, HookFut>(
        ids: &[u8],
        overlap_req: &[u32; N],
        next_radio_deadline: Option<Instant>,
        results: &mut [(u8, u32, bool); N],
        run_hook: &mut HookFn,
    ) -> usize
    where
        HookFn: FnMut(u8) -> HookFut,
        HookFut: Future<Output = bool>,
    {
        let mut recorded = 0usize;
        for (idx, &id) in ids.iter().enumerate() {
            let start = Instant::now();
            let req = overlap_req.get(idx).copied().unwrap_or(0);
            let headroom_short = idx > 0
                && req > 0
                && matches!(Self::headroom_until(start, next_radio_deadline), Some(h) if h < req);
            if headroom_short {
                results[recorded] = (id, 0, false);
                recorded += 1;
                continue;
            }
            let completed = run_hook(id).await;
            let elapsed_us = start.elapsed().as_micros().min(u64::from(u32::MAX)) as u32;
            if recorded < N {
                results[recorded] = (id, elapsed_us, completed);
                recorded += 1;
            }
        }
        recorded
    }

    async fn run_sequential_hooks<HookFn, HookFut>(
        &mut self,
        ids: &[u8],
        next_radio_deadline: Option<Instant>,
        run_hook: &mut HookFn,
    ) -> (u8, u8)
    where
        HookFn: FnMut(u8) -> HookFut,
        HookFut: Future<Output = bool>,
    {
        let mut executed: u8 = 0;
        let mut deferred: u8 = 0;
        for &id in ids {
            if self
                .run_headroom_checked_hook(id, next_radio_deadline, run_hook)
                .await
            {
                executed = executed.saturating_add(1);
            } else {
                deferred = deferred.saturating_add(1);
            }
        }
        (executed, deferred)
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
        access: &WakeAccess<'_>,
        next_radio_deadline: Option<Instant>,
        early_window_ms: u32,
        mandatory: Mandatory,
        mut run_hook: HookFn,
    ) -> Result<WakeCycleReport<N, Out>, SleepLockCapacityError>
    where
        Mandatory: Future<Output = Out>,
        HookFn: FnMut(u8) -> HookFut,
        HookFut: Future<Output = bool>,
    {
        let _light_guard = access.lock().acquire_no_light_sleep()?;
        let now = Instant::now();
        self.scheduler.drain_queue(&mut self.queue);
        let headroom = Self::headroom_until(now, next_radio_deadline);
        let plan = self
            .scheduler
            .plan_opportunistic(now.as_millis(), 0, headroom, early_window_ms);

        let overlap_req = self.overlap_required_headrooms(plan.overlap.as_slice());
        let mut overlap_results = [(0u8, 0u32, false); N];
        let overlap_fut = Self::run_overlap_hooks(
            plan.overlap.as_slice(),
            &overlap_req,
            next_radio_deadline,
            &mut overlap_results,
            &mut run_hook,
        );

        let (mandatory_output, overlap_recorded) = join(mandatory, overlap_fut).await;
        let finish_ms = Instant::now().as_millis();
        let recorded = overlap_recorded.min(plan.overlap.len());
        let (overlap_executed, overlap_deferred) =
            self.record_overlap_outcomes(&overlap_results[..recorded], finish_ms);
        let (post_wake_executed, post_wake_deferred) = self
            .run_sequential_hooks(
                plan.post_wake.as_slice(),
                next_radio_deadline,
                &mut run_hook,
            )
            .await;

        Ok(WakeCycleReport {
            mandatory_output,
            plan,
            overlap_executed,
            overlap_deferred,
            post_wake_executed,
            post_wake_deferred,
        })
    }

    /// Run all due or queued maintenance hooks in a standalone wake cycle (without mandatory
    /// radio/app work) under a `SleepLock::acquire_no_light_sleep()` guard.
    ///
    /// - Drains `WakeQueue` and plans hooks via `WakeScheduler::plan_opportunistic` against
    ///   live `headroom_until(now, next_radio_deadline)`.
    /// - Re-checks live headroom before every hook (both `Overlap` and `PostWake` phases) so
    ///   maintenance never encroaches on an upcoming radio/app deadline.
    /// - Records exact `elapsed_us` and completion status back into `WakeScheduler` (preserving
    ///   overrun suspension) and releases `SleepLock` on return or future drop.
    pub async fn run_standalone_due<HookFn, HookFut>(
        &mut self,
        access: &WakeAccess<'_>,
        next_radio_deadline: Option<Instant>,
        early_window_ms: u32,
        mut run_hook: HookFn,
    ) -> Result<StandaloneWakeReport<N>, SleepLockCapacityError>
    where
        HookFn: FnMut(u8) -> HookFut,
        HookFut: Future<Output = bool>,
    {
        let _light_guard = access.lock().acquire_no_light_sleep()?;
        let now = Instant::now();
        self.scheduler.drain_queue(&mut self.queue);
        let headroom = Self::headroom_until(now, next_radio_deadline);
        let plan = self
            .scheduler
            .plan_opportunistic(now.as_millis(), 0, headroom, early_window_ms);

        let (ov_exec, ov_def) = self
            .run_sequential_hooks(plan.overlap.as_slice(), next_radio_deadline, &mut run_hook)
            .await;
        let (pw_exec, pw_def) = self
            .run_sequential_hooks(
                plan.post_wake.as_slice(),
                next_radio_deadline,
                &mut run_hook,
            )
            .await;

        Ok(StandaloneWakeReport {
            plan,
            executed: ov_exec.saturating_add(pw_exec),
            deferred: ov_def.saturating_add(pw_def),
        })
    }

    /// Sleep until `deadline`, waking early to service any due maintenance hooks (`RC_CAL_HOOK_ID`,
    /// idle-OCV battery sampling, deferred flash commits, etc.) via [`Self::run_standalone_due`]
    /// while strictly preserving headroom for `deadline`.
    ///
    /// If a wake makes zero forward progress (e.g. every due hook is headroom-deferred), sleeps
    /// directly to `deadline` to guarantee zero busy-spinning.
    /// Returns `(total_executed, total_deferred)` across all standalone wakes before `deadline`.
    pub async fn sleep_and_service_until<HookFn, HookFut>(
        &mut self,
        access: &WakeAccess<'_>,
        deadline: Instant,
        early_window_ms: u32,
        mut run_hook: HookFn,
    ) -> Result<(u16, u16), SleepLockCapacityError>
    where
        HookFn: FnMut(u8) -> HookFut,
        HookFut: Future<Output = bool>,
    {
        let mut total_executed: u16 = 0;
        let mut total_deferred: u16 = 0;
        loop {
            let now = Instant::now();
            if now >= deadline {
                break;
            }
            let rem = deadline.duration_since(now);
            let now_ms = now.as_millis();
            let dl_ms = deadline.as_millis();
            match self.scheduler.next_runnable_due_ms(now_ms, Some(dl_ms)) {
                Some(due_ms) if due_ms > now_ms => {
                    Timer::after(Duration::from_millis(due_ms - now_ms).min(rem)).await;
                }
                Some(_) => {}
                None => {
                    Timer::after(rem).await;
                    break;
                }
            }
            if Instant::now() >= deadline {
                break;
            }
            let rep = self
                .run_standalone_due(access, Some(deadline), early_window_ms, &mut run_hook)
                .await?;
            total_executed = total_executed.saturating_add(u16::from(rep.executed));
            total_deferred = total_deferred.saturating_add(u16::from(rep.deferred));
            if rep.executed == 0 {
                // Avoid busy-spinning when remaining hooks are headroom-deferred or failed.
                let now_after = Instant::now();
                if now_after < deadline {
                    Timer::after(deadline.duration_since(now_after)).await;
                }
                break;
            }
        }
        Ok((total_executed, total_deferred))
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
