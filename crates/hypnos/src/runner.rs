//! Async forced-awake `Overlap` + `PostWake` scheduler runner over [`miser::wake_hooks`]
//! and [`miser::sleep_lock::SleepLock`].

use core::future::Future;

use embassy_futures::join::join;
use embassy_futures::select::{select, select3, Either, Either3};
use embassy_time::{Duration, Instant, Timer};
use miser::battery::BatterySamplerPolicy;
use miser::handoff::WakeAccess;
use miser::sleep_lock::{SleepLock, SleepLockCapacityError};
use miser::wake_hooks::{HookSpec, WakePlan, WakeQueue, WakeScheduler};

#[derive(Clone, Copy)]
enum OverlapStatus {
    HeadroomSkipped,
    Ran(bool),
}

/// Cancellation-safe RAII guard ensuring a switched battery divider turns off on return or drop.
struct DividerCleanup<F: FnMut(bool)> {
    set_divider: F,
}

impl<F: FnMut(bool)> DividerCleanup<F> {
    fn enable(set_divider: F) -> Self {
        // Arm cleanup before the pin can change, including on unwind.
        let mut guard = Self { set_divider };
        (guard.set_divider)(true);
        guard
    }
}

impl<F: FnMut(bool)> Drop for DividerCleanup<F> {
    fn drop(&mut self) {
        (self.set_divider)(false);
    }
}

/// Reason [`wait_for_wake_or_opportunity`] woke from idle light-sleep.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum WakeTrigger {
    /// Scheduled poll/maintenance deadline (`next_poll_at`) elapsed.
    Scheduled,
    /// External input edge or command signal (e.g. button GPIO edge, VBUS change, `CMD_POWER_OFF`).
    ExternalInput,
    /// Opportunistic radio/BLE wake slot (`WAKE_OPPORTUNITY` signal) — use `early_window_ms > 0`.
    RadioOpportunity,
}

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

    /// Drain a bitmask of hook IDs enqueued by sibling cooperative tasks or ISRs
    /// (for example via `miser::wake_hooks::AtomicWakeQueue::take_mask()`).
    pub fn drain_external_mask(&mut self, mask: u32) {
        self.scheduler.drain_mask(mask);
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

    fn hook_headroom_ok(&self, id: u8, avail_headroom_us: Option<u32>) -> bool {
        let req = self.scheduler.required_headroom_us(id);
        if req == 0 {
            return true;
        }
        avail_headroom_us.is_none_or(|avail| avail >= req)
    }

    fn record_overlap_outcomes(
        &mut self,
        results: &[(u8, u32, OverlapStatus)],
        finish_ms: u64,
    ) -> (u8, u8) {
        let mut executed: u8 = 0;
        let mut deferred: u8 = 0;
        for &(id, elapsed_us, status) in results {
            match status {
                OverlapStatus::HeadroomSkipped => {
                    let _ = self.scheduler.record_headroom_skip(id, finish_ms);
                    deferred = deferred.saturating_add(1);
                }
                OverlapStatus::Ran(completed) => {
                    let _ = self
                        .scheduler
                        .record_completion_with_status(id, finish_ms, elapsed_us, completed);
                    if completed {
                        executed = executed.saturating_add(1);
                    } else {
                        deferred = deferred.saturating_add(1);
                    }
                }
            }
        }
        (executed, deferred)
    }

    async fn run_headroom_checked_hook<HeadroomFn, HookFn, HookFut>(
        &mut self,
        id: u8,
        live_headroom_us: &mut HeadroomFn,
        run_hook: &mut HookFn,
    ) -> bool
    where
        HeadroomFn: FnMut() -> Option<u32>,
        HookFn: FnMut(u8) -> HookFut,
        HookFut: Future<Output = bool>,
    {
        let check_now = Instant::now();
        if !self.hook_headroom_ok(id, live_headroom_us()) {
            let _ = self
                .scheduler
                .record_headroom_skip(id, check_now.as_millis());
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

    async fn run_overlap_hooks<HeadroomFn, HookFn, HookFut>(
        ids: &[u8],
        overlap_req: &[u32; N],
        live_headroom_us: &mut HeadroomFn,
        results: &mut [(u8, u32, OverlapStatus); N],
        run_hook: &mut HookFn,
    ) -> usize
    where
        HeadroomFn: FnMut() -> Option<u32>,
        HookFn: FnMut(u8) -> HookFut,
        HookFut: Future<Output = bool>,
    {
        let mut recorded = 0usize;
        for (idx, &id) in ids.iter().enumerate() {
            let start = Instant::now();
            let req = overlap_req.get(idx).copied().unwrap_or(0);
            // Mandatory work can consume headroom even before the first overlap hook.
            let headroom_short = req > 0 && matches!(live_headroom_us(), Some(h) if h < req);
            if headroom_short {
                if recorded < N {
                    results[recorded] = (id, 0, OverlapStatus::HeadroomSkipped);
                    recorded += 1;
                }
                continue;
            }
            let completed = run_hook(id).await;
            let elapsed_us = start.elapsed().as_micros().min(u64::from(u32::MAX)) as u32;
            if recorded < N {
                results[recorded] = (id, elapsed_us, OverlapStatus::Ran(completed));
                recorded += 1;
            }
        }
        recorded
    }

    async fn run_sequential_hooks<HeadroomFn, HookFn, HookFut>(
        &mut self,
        ids: &[u8],
        live_headroom_us: &mut HeadroomFn,
        run_hook: &mut HookFn,
    ) -> (u8, u8)
    where
        HeadroomFn: FnMut() -> Option<u32>,
        HookFn: FnMut(u8) -> HookFut,
        HookFut: Future<Output = bool>,
    {
        let mut executed: u8 = 0;
        let mut deferred: u8 = 0;
        for &id in ids {
            if self
                .run_headroom_checked_hook(id, live_headroom_us, run_hook)
                .await
            {
                executed = executed.saturating_add(1);
            } else {
                deferred = deferred.saturating_add(1);
            }
        }
        (executed, deferred)
    }

    /// Run a forced-awake cycle querying live radio/BLE guard headroom dynamically
    /// (e.g. `esp_radio::ble::od_until_guard_us()`) before planning and before each hook.
    ///
    /// Mid-wake headroom skips age the skipped hook's priority (`<= 254`) via
    /// [`WakeScheduler::record_headroom_skip`] without inflating `HookStats::runs`.
    pub async fn run_forced_wake_live<Mandatory, Out, HeadroomFn, HookFn, HookFut>(
        &mut self,
        access: &WakeAccess<'_>,
        mut live_headroom_us: HeadroomFn,
        early_window_ms: u32,
        mandatory: Mandatory,
        mut run_hook: HookFn,
    ) -> Result<WakeCycleReport<N, Out>, SleepLockCapacityError>
    where
        Mandatory: Future<Output = Out>,
        HeadroomFn: FnMut() -> Option<u32>,
        HookFn: FnMut(u8) -> HookFut,
        HookFut: Future<Output = bool>,
    {
        let _light_guard = access.lock().acquire_no_light_sleep()?;
        let now = Instant::now();
        self.scheduler.drain_queue(&mut self.queue);
        let headroom = live_headroom_us();
        let plan = self
            .scheduler
            .plan_opportunistic(now.as_millis(), 0, headroom, early_window_ms);

        let overlap_req = self.overlap_required_headrooms(plan.overlap.as_slice());
        let mut overlap_results = [(0u8, 0u32, OverlapStatus::Ran(false)); N];
        let (mandatory_output, overlap_recorded) = {
            let overlap_fut = Self::run_overlap_hooks(
                plan.overlap.as_slice(),
                &overlap_req,
                &mut live_headroom_us,
                &mut overlap_results,
                &mut run_hook,
            );
            join(mandatory, overlap_fut).await
        };
        let finish_ms = Instant::now().as_millis();
        let recorded = overlap_recorded.min(plan.overlap.len());
        let (overlap_executed, overlap_deferred) =
            self.record_overlap_outcomes(&overlap_results[..recorded], finish_ms);
        let (post_wake_executed, post_wake_deferred) = self
            .run_sequential_hooks(
                plan.post_wake.as_slice(),
                &mut live_headroom_us,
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

    /// Run a forced-awake cycle against a fixed `next_radio_deadline` under `NoLightSleep`.
    pub async fn run_forced_wake<Mandatory, Out, HookFn, HookFut>(
        &mut self,
        access: &WakeAccess<'_>,
        next_radio_deadline: Option<Instant>,
        early_window_ms: u32,
        mandatory: Mandatory,
        run_hook: HookFn,
    ) -> Result<WakeCycleReport<N, Out>, SleepLockCapacityError>
    where
        Mandatory: Future<Output = Out>,
        HookFn: FnMut(u8) -> HookFut,
        HookFut: Future<Output = bool>,
    {
        self.run_forced_wake_live(
            access,
            || Self::headroom_until(Instant::now(), next_radio_deadline),
            early_window_ms,
            mandatory,
            run_hook,
        )
        .await
    }

    /// Run all due or queued maintenance hooks in a standalone wake cycle querying live
    /// radio/BLE guard headroom before planning and before every hook.
    pub async fn run_standalone_due_live<HeadroomFn, HookFn, HookFut>(
        &mut self,
        access: &WakeAccess<'_>,
        mut live_headroom_us: HeadroomFn,
        early_window_ms: u32,
        mut run_hook: HookFn,
    ) -> Result<StandaloneWakeReport<N>, SleepLockCapacityError>
    where
        HeadroomFn: FnMut() -> Option<u32>,
        HookFn: FnMut(u8) -> HookFut,
        HookFut: Future<Output = bool>,
    {
        let _light_guard = access.lock().acquire_no_light_sleep()?;
        let now = Instant::now();
        self.scheduler.drain_queue(&mut self.queue);
        let headroom = live_headroom_us();
        let plan = self
            .scheduler
            .plan_opportunistic(now.as_millis(), 0, headroom, early_window_ms);

        let (ov_exec, ov_def) = self
            .run_sequential_hooks(
                plan.overlap.as_slice(),
                &mut live_headroom_us,
                &mut run_hook,
            )
            .await;
        let (pw_exec, pw_def) = self
            .run_sequential_hooks(
                plan.post_wake.as_slice(),
                &mut live_headroom_us,
                &mut run_hook,
            )
            .await;

        Ok(StandaloneWakeReport {
            plan,
            executed: ov_exec.saturating_add(pw_exec),
            deferred: ov_def.saturating_add(pw_def),
        })
    }

    /// Run all due or queued maintenance hooks against a fixed `next_radio_deadline`.
    pub async fn run_standalone_due<HookFn, HookFut>(
        &mut self,
        access: &WakeAccess<'_>,
        next_radio_deadline: Option<Instant>,
        early_window_ms: u32,
        run_hook: HookFn,
    ) -> Result<StandaloneWakeReport<N>, SleepLockCapacityError>
    where
        HookFn: FnMut(u8) -> HookFut,
        HookFut: Future<Output = bool>,
    {
        self.run_standalone_due_live(
            access,
            || Self::headroom_until(Instant::now(), next_radio_deadline),
            early_window_ms,
            run_hook,
        )
        .await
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
}

/// Wait until `next_poll_at` elapses, an external input/button/VBUS edge fires, OR a
/// BLE/radio opportunistic wake signal arrives (`WAKE_OPPORTUNITY.wait()`).
///
/// Returns [`WakeTrigger::RadioOpportunity`] when woken by the radio opportunity signal so
/// the caller can pass a non-zero `early_window_ms` to [`HypnosRunner::run_forced_wake_live`] /
/// [`HypnosRunner::run_standalone_due_live`].
pub async fn wait_for_wake_or_opportunity<InputFut, OppFut>(
    next_poll_at: Instant,
    input_wake: InputFut,
    radio_opportunity: OppFut,
) -> WakeTrigger
where
    InputFut: Future<Output = ()>,
    OppFut: Future<Output = ()>,
{
    match select3(Timer::at(next_poll_at), input_wake, radio_opportunity).await {
        Either3::First(()) => WakeTrigger::Scheduled,
        Either3::Second(()) => WakeTrigger::ExternalInput,
        Either3::Third(()) => WakeTrigger::RadioOpportunity,
    }
}

/// Wait until `lock.can_deep_sleep()` becomes `true` or `timeout` elapses.
/// Returns `true` if deep sleep became permitted before timeout.
pub async fn wait_for_deep_sleep_window(lock: &SleepLock, timeout: Duration) -> bool {
    matches!(
        select(lock.wait_can_deep_sleep(), Timer::after(timeout)).await,
        Either::First(())
    )
}

/// Run `mandatory` (e.g. EPD panel initialization, preheat, or BUSY wait) while
/// cooperatively stuffing `scavenge_step` (e.g. resistor-ladder button-press SAR ADC
/// sampling) into `mandatory`'s `.await` idle stalls — **without blocking `LightSleep`
/// between ADC reads**.
///
/// - Holds `NoDeepSleep` across `mandatory` so SRAM and timers stay alive, while leaving
///   `LightSleep` **enabled** during `mandatory`'s waits and `poll_interval` sleeps.
/// - Acquires `NoLightSleep` **strictly around each `scavenge_step().await`** so auto
///   light-sleep (e.g. ESP32-C3) cannot power down the APB/SAR ADC domain mid-conversion,
///   dropping `NoLightSleep` immediately before sleeping `poll_interval`.
/// - Stops the instant `mandatory` completes (via [`select`]) so total wait time is
///   never extended.
pub async fn scavenge_while_awake<Mandatory, Out, StepFn, StepFut>(
    access: &WakeAccess<'_>,
    poll_interval: Duration,
    mandatory: Mandatory,
    mut scavenge_step: StepFn,
) -> Result<(Out, u16), SleepLockCapacityError>
where
    Mandatory: Future<Output = Out>,
    StepFn: FnMut() -> StepFut,
    StepFut: Future<Output = ()>,
{
    let _deep_guard = access.lock().acquire_no_deep_sleep()?;
    let mut samples: u16 = 0;
    let mut loop_err: Option<SleepLockCapacityError> = None;
    let scavenge_loop = async {
        loop {
            let adc_guard = match access.lock().acquire_no_light_sleep() {
                Ok(g) => g,
                Err(e) => {
                    loop_err = Some(e);
                    return;
                }
            };
            scavenge_step().await;
            drop(adc_guard);
            samples = samples.saturating_add(1);
            if poll_interval.as_ticks() == 0 {
                core::future::pending::<()>().await;
            } else {
                Timer::after(poll_interval).await;
            }
        }
    };
    match select(mandatory, scavenge_loop).await {
        Either::First(out) => Ok((out, samples)),
        Either::Second(()) => Err(loop_err.unwrap_or(SleepLockCapacityError::LightCounterFull)),
    }
}

/// Run an async SAR ADC read under a `SleepLock::acquire_no_light_sleep()` guard so
/// auto light-sleep (e.g. ESP32-C3) cannot power down the APB/ADC domain mid-conversion.
pub async fn run_adc_guarded<Fut, Out>(
    access: &WakeAccess<'_>,
    read_adc: Fut,
) -> Result<Out, SleepLockCapacityError>
where
    Fut: Future<Output = Out>,
{
    let _adc_guard = access.lock().acquire_no_light_sleep()?;
    Ok(read_adc.await)
}

/// Run an async switched-divider SAR ADC read under `SleepLock::acquire_no_light_sleep()`.
///
/// Decoupled from quiet-window OCV policy: requires only `NoLightSleep` so the APB/ADC domain
/// stays powered across `settle_delay` and `read_adc`, while RAII `Drop` guarantees
/// `set_divider(false)` runs unconditionally on return or future cancellation (no `RefCell`
/// needed at call sites). The setter must tolerate off after partial enable and must not panic.
pub async fn run_divider_adc_guarded<Div, Fut, Out>(
    access: &WakeAccess<'_>,
    settle_delay: Duration,
    set_divider: Div,
    read_adc: Fut,
) -> Result<Out, SleepLockCapacityError>
where
    Div: FnMut(bool),
    Fut: Future<Output = Out>,
{
    let _adc_guard = access.lock().acquire_no_light_sleep()?;
    let _divider = DividerCleanup::enable(set_divider);
    if settle_delay.as_ticks() > 0 {
        Timer::after(settle_delay).await;
    }
    Ok(read_adc.await)
}

/// Perform a droop-gated, cancellation-safe idle-OCV battery sample under `NoLightSleep`.
///
/// Revalidates live `(load_active, load_seq)` via `read_load` **before** enabling the divider,
/// **after** `settle_delay`, and **after** `read_mv.await`:
/// - Rejects without touching `set_divider` or `SleepLock` if a load or holdoff is active up front.
/// - If any sibling TX/EPD load starts (or starts and finishes, advancing `load_seq`, including
///   across `u16::MAX -> 0` wrap) during divider settling or ADC conversion, syncs `sampler` and
///   discards the contaminated reading without updating EMA or successful-sample cadence.
/// - Cancelling the future at any `.await` calls `set_divider(false)` via `DividerCleanup` and
///   releases `NoLightSleep`. Load synchronization persists, but no sample is recorded.
///   The setter must tolerate off after partial enable and must not panic.
pub async fn run_battery_ocv_guarded<LoadFn, Div, Fut>(
    access: &WakeAccess<'_>,
    sampler: &mut BatterySamplerPolicy,
    read_load: LoadFn,
    settle_delay: Duration,
    set_divider: Div,
    read_mv: Fut,
) -> Result<Option<u16>, SleepLockCapacityError>
where
    LoadFn: Fn() -> (bool, u16),
    Div: FnMut(bool),
    Fut: Future<Output = Option<u16>>,
{
    let start_ms = Instant::now().as_millis();
    let (active_before, seq_before) = read_load();
    sampler.sync_load_state(active_before, seq_before, start_ms);
    if !sampler.can_sample(start_ms) {
        return Ok(None);
    }

    let _adc_guard = access.lock().acquire_no_light_sleep()?;
    let _divider = DividerCleanup::enable(set_divider);
    if settle_delay.as_ticks() > 0 {
        Timer::after(settle_delay).await;
    }

    let mid_ms = Instant::now().as_millis();
    let (active_mid, seq_mid) = read_load();
    let mid_contaminated = active_mid || seq_mid != seq_before;
    sampler.sync_load_state(active_mid, seq_mid, mid_ms);
    if mid_contaminated || !sampler.can_sample(mid_ms) {
        return Ok(None);
    }

    let Some(mv) = read_mv.await else {
        return Ok(None);
    };

    let end_ms = Instant::now().as_millis();
    let (active_after, seq_after) = read_load();
    let end_contaminated = active_after || seq_after != seq_before;
    sampler.sync_load_state(active_after, seq_after, end_ms);
    if end_contaminated || !sampler.can_sample(end_ms) {
        return Ok(None);
    }

    Ok(sampler.record_sample(end_ms, mv))
}
