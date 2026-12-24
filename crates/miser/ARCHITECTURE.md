# `miser` Crate Architecture & Ownership Registry

Layer 0 zero-dependency `#![no_std]`, zero-heap, `#![forbid(unsafe_code)]` MCU power-hygiene, peripheral dormancy, cooperative sleep-locking, sleep-pin planning, forced-awake wake-packing, torn-write-safe RTC retention, RC oscillator drift estimation, and rollback-safe NOR storage kernel shared across `rodie` (`od-device`), `lora-mesh` (`meshanthrope-device`, `mesh-sim`), and [`hypnos`](../hypnos/ARCHITECTURE.md).

Follows the [workspace guardrails](../../AGENTS.md) and [crate guardrails](AGENTS.md).

**Single source of truth** — Every pure `#![no_std]` power-hygiene state machine lives here once with zero protocol or HAL coupling: streaming CRC-16/CCITT-FALSE and checked TLV cursors originate solely in [`src/tlv.rs`](src/tlv.rs); `"MHB1"` boot-streak transitions and `"MHCF"` A/B slot selection originate solely in [`src/storage.rs`](src/storage.rs) (`step_boot_streak`, `select_active_slot`, `plan_slot_commit`); forced-awake headroom safety math originates solely in [`src/wake_hooks.rs`](src/wake_hooks.rs) (`required_headroom_for_budget`); fence-separated RTC torn-write framing originates solely in [`src/retention.rs`](src/retention.rs) (`RtcRetentionSlot::write_committed` / `save_to`); deep-sleep pin plans, latch/rail/charger config types, idle sleep tracking, and adaptive polling originate solely in [`src/sleep_plan.rs`](src/sleep_plan.rs).

## Ownership & Responsibility Registry

| Responsibility / Resource | Authoritative Module & Symbol | Owned State | Writers | Callers / Readers / External Effects |
| --- | --- | --- | --- | --- |
| Crate root, `#![no_std]` / `#![forbid(unsafe_code)]` gate & integration tests | [`src/lib.rs`](src/lib.rs) | Stateless module root | None | Exposes all 13 public modules to `hypnos`, `hypnos-nrf`, `hypnos-esp`, `od-device`, `meshanthrope-device`, and `mesh-sim` |
| O(1) 256-pin GPIO uniqueness bitset | [`src/pins.rs`](src/pins.rs) (`PIN_UNUSED`, `PinError`, `PinReservationSet`) | `(lo: u128, hi: u128, len)` | `reserve`, `clear` | Hardware config decoders (`"MHC1"`, OpenDisplay FlexTLV); ignores `PIN_UNUSED = 0xFF` and rejects duplicate pins in O(1) |
| Zero-`unsafe` RAII exclusive peripheral/bus/slot leases | [`src/lease.rs`](src/lease.rs) (`ExclusiveOwner`, `OwnerLease`, `LocalExclusiveOwner`, `LocalOwnerLease`, `PortableExclusiveOwner`, `PortableOwnerLease`, `AtomicSlotGuard`, `AtomicSlotLease`) | `Cell<Option<T>>` (single-task), `(value: T, leased: bool)` (`&mut` `Send + Sync`), or `AtomicU32` `(gen << 1) \| locked` | `try_lease` / `try_acquire` & `Drop` on move-only `#[must_use]` guards | Prevents concurrent SPI/QSPI/flash/OTA/scratch aliasing at compile time and across ISR/tasks without `UnsafeCell` |
| Dormant peripheral guards (`OD-192`), checked rail gates & idle-leak audit | [`src/dormant.rs`](src/dormant.rs) (`PeripheralDormancy`, `DormantPeripheral`, `ActivePeripheral`, `RailGateError`, `RailPowerGate`, `IdleLeakFlags`, `IdleAuditReport`, `audit_idle_peripherals`, `IdleAuditReport::with_raw_detail`) | `Option<(P, H)>` + `sleeping: bool`; non-`Clone` `RailPowerGate` `(active_users, active_high)`; `IdleLeakFlags(u16)` (`GPIO_HIGH_ACC = 1 << 14`, `POWER_OR_CLOCK = 1 << 15`) + `raw_detail: u32` | `new`, `wake`, `ActivePeripheral::drop`, `into_inner`, `RailPowerGate::{acquire, release, reset}` | Forces peripherals asleep on construction, re-sleeps unconditionally on `ActivePeripheral` drop (or wakes before HAL drop when `WAKE_ON_DROP = true`), and audits `< 1 µA` sleep entry |
| Two-level cooperative RAII sleep lock (`Light` vs `Deep`) | [`src/sleep_lock.rs`](src/sleep_lock.rs) (`SleepLevel`, `SleepLock`, `SleepGuard`) | `Cell<Counts>` (`no_light`, `no_deep`) + `RefCell<Option<Waker>>` | `acquire_no_deep_sleep`, `acquire_no_light_sleep`, `wait_can_deep_sleep`, `SleepGuard::drop` | `SleepLevel::Deep` inhibits Deep Sleep while allowing MCU Light Sleep; `SleepLevel::Light` inhibits all sleep |
| Power-rail/latch/charger config types, sleep pin plan, idle tracker & adaptive cadence | [`src/sleep_plan.rs`](src/sleep_plan.rs) (`MAX_DIGITAL_INPUTS`, `MAX_SLEEP_HOLD_PINS`, `InputPull`, `ResolvedDigitalInput`, `SleepHoldPin`, `BatterySenseSource`, `PowerLatchMode`, `PowerRailConfig`, `ChargerPinConfig`, `ChargerConfig`, `IdleSleepTracker`, `AdaptivePollCadence`, `AnalogWakeTrigger`, `SleepPinPlan`) | `IdleSleepTracker { idle_ms, uptime_ms }`; `AdaptivePollCadence { fast_ms, slow_ms, boost_ms, boost_rem_ms }`; `SleepPinPlan` fixed arrays + counts | `IdleSleepTracker::tick`, `AdaptivePollCadence::next_interval_ms` | Shared by `hypnos`, `hypnos-nrf`, `hypnos-esp`, and `od-device`; `sleep_holds()` / `wake_inputs()` clamp out-of-range public counts so `retained_pin_mask` never panics |
| Idle-OCV battery sampling & flash-write chemistry thresholds | [`src/battery.rs`](src/battery.rs) (`BatteryChemistry`, `is_battery_safe_for_flash_write`, `BatterySamplerPolicy`, `median3_u16`) | Active-load + post-TX holdoff state, decoupled 3-slot rotating median ring `(window_len, window_idx)`, rounded integer EMA | `note_tx_start`, `note_tx_end`, `sync_load_state`, `record_sample`, `reset` | Rejects load-droop ADC samples across `u16::MAX -> 0` sequence wraparound and gates risky NOR flash writes |
| Move-only `NonZeroU32` generation-token claim window | [`src/claim_window.rs`](src/claim_window.rs) (`ClaimToken`, `ClaimWindow`) | `generation: u32`, `active: Option<NonZeroU32>` | `begin`, `complete`, `cancel`, `reset` | Fences stale async completions across cancellation and rollover; wrapped by `hypnos::claim::SharedClaimWindow` |
| 2-bit packed RC oscillator drift estimator & staged guard tracker | [`src/rtc_margin.rs`](src/rtc_margin.rs) (`Coverage`, `Confidence`, `RtcPolicy`, `RtcEstimate`, `RtcMarginEstimator`, `CalibratedGuardState`, `RC_CALIBRATED_FLOOR_PPM`, `RC_STOCK_FALLBACK_PPM`, `RTC_MARGIN_PAYLOAD_WORDS`) | Two 8-byte `u64` 2-bit saturating bin epochs, `FastEnvelope`, `CalibratedGuardState` | `observe_at`, `observe`, `decode_retention_payload`, `record_staged`, `sync`, `reset` | Tightens calibrated internal RC sleep-wake guard bands to `< 1%` (`5,000 ppm` floor) and fails closed to `70,000 ppm` |
| Fence-separated torn-write-safe RTC retention framing (`OD-195`) | [`src/retention.rs`](src/retention.rs) (`RTC_RETENTION_MAGIC`, `RTC_MARGIN_RETENTION_WORDS`, `RtcBlockTag`, `RetentionError`, `encode_header`, `encode_header_with_magic`, `checksum_slot`, `RtcWordStorage`, `RtcRetentionSlot`, `RtcMarginRetention`) | Caller-owned `[u32; N + 2]` retained SRAM / `RTC_FAST` word bank | `write_committed`, `save_to` (`invalidate -> fence -> payload+csum -> fence -> commit`) | Const-generic `MAGIC` supports downstream namespaces (`0x4D52`, `0x4F44`); rejects every torn cut and single-bit flip |
| Forced-awake `Overlap`/`PostWake` hook packer & lock-free ISR wake queue | [`src/wake_hooks.rs`](src/wake_hooks.rs) (`MAX_AGED_PRIORITY`, `WakeQueue`, `AtomicWakeQueue`, `WakePhase`, `HookSpec`, `HookOutcome`, `HookStats`, `HookList`, `WakePlan`, `WakeScheduler`, `required_headroom_for_budget`) | Priority-sorted `[Option<Slot>; N]`, `per_wake_budget_us`, `radio_headroom_margin_us`, `AtomicU32` bitmask | `register`, `unregister`, `enqueue`, `drain_mask`, `drain_queue`, `drain_atomic_queue`, `plan_wake`, `plan_opportunistic`, `record_completion`, `record_completion_with_status`, `unsuspend`, `reset` | Driven by `hypnos::runner::HypnosRunner` and `mesh-sim`; caps aging at `254` and enforces `per_wake_budget_us` even on exempt hooks |
| Sleep-clock discovery, RC-cal hook gating & active CPU tiers | [`src/clocks.rs`](src/clocks.rs) (`CpuClockProfile`, `LowFreqClockDiscovery`, `BoardClocks`, `XtalProbeOutcome`, `SleepClockPlan`, `SleepClockState`, `plan_sleep_clocks`, `clamp_sleep_clock_ppm`, `RC_CAL_HOOK_ID`, `RTC_CLOCK_RETENTION_WORDS`) | Tagged sum type `Xtal32k` vs `InternalRc { last_cal_period_q19, cal_runs }` | `sync_rc_cal_hook`, `record_rc_cal`, `save_to_storage` | Gates `Overlap` RC calibration strictly on `InternalRc` targets, rejects `period_q19 == 0`, validates retained flags |
| Streaming CRC-16/CCITT-FALSE & atomic preflight TLV cursors | [`src/tlv.rs`](src/tlv.rs) (`TlvError`, `crc16_ccitt_false`, `crc16_ccitt_false_update`, `TlvReader`, `TlvWriter`) | Stateless streaming CRC & caller-borrowed slice cursor `(buf, pos)` | `TlvReader::next_tlv`, `TlvWriter::write_tlv` | Preflights full tag+len+value capacity before mutating `buf` or advancing `pos` |
| 3-sector NOR `"MHCF"` A/B config store & `"MHB1"` word-stride `BootLog` | [`src/storage.rs`](src/storage.rs) (`WordProgram`, `NorFlashRegion`, `InMemoryNorFlash`, `SlotHeader`, `step_boot_streak`, `compute_boot_streak_words`, `BootLog`, `FailedSectors`, `SlotSummary`, `ConfigLoadChoice`, `SlotSelection`, `select_active_slot`, `plan_slot_commit`, `PersistentConfigStore`) | `BootLog`, `failed_sectors`, `committed_this_boot` + 3 NOR sectors (`A`, `B`, `BootLog`) | `record_boot_start`, `load_active`, `mark_boot_healthy`, `commit_config` | Enforces NOR `1 -> 0` bit physics, 64 B chunked CRC probing, payload-before-header writes, and crash-loop rollback (`>= 3`) / defaults (`>= 6`) |
| Bounded CBMC (`cargo kani`) formal verification suite | [`src/kani_proofs.rs`](src/kani_proofs.rs) | 12 `#[kani::proof]` harnesses | None | Verified via `cargo kani -Z unstable-options -p miser --output-format terse --harness-timeout 30s -j4` |

## Architecture Diagram

```mermaid
flowchart TB
    Tlv["tlv.rs (CRC-16/CCITT-FALSE + TlvReader/TlvWriter)"]
    Pins["pins.rs (O(1) 256-bit PinReservationSet)"]
    Bat["battery.rs (BatterySamplerPolicy + BatteryChemistry)"]
    Store["storage.rs (3-sector MHCF A/B + MHB1 BootLog)"]
    RtcM["rtc_margin.rs (2-bit packed RtcMarginEstimator)"]
    Ret["retention.rs (fenced RtcRetentionSlot<N, MAGIC>)"]
    Wake["wake_hooks.rs (WakeScheduler + WakeQueue)"]
    Clk["clocks.rs (BoardClocks + SleepClockState + CpuClockProfile)"]
    Plan["sleep_plan.rs (SleepPinPlan + IdleSleepTracker + AdaptivePollCadence)"]
    Guards["lease.rs + dormant.rs + sleep_lock.rs + claim_window.rs"]

    Hypnos["hypnos / hypnos-nrf / hypnos-esp / od-device / meshanthrope-device / mesh-sim"]

    Store --> Tlv
    Store --> Bat
    Ret --> RtcM
    Clk --> Ret
    Clk --> Wake
    Hypnos --> Store
    Hypnos --> Clk
    Hypnos --> Plan
    Hypnos --> Guards
    Hypnos --> Pins
```

## Stateful Flow Lifecycles

| Component | Lifecycle Transitions | Failure / Rollback / Torn-Write Guarantee |
| --- | --- | --- |
| `RtcRetentionSlot<N, MAGIC>` ([`src/retention.rs`](src/retention.rs)) | `write_word(0, 0) -> fence -> write_word(1..=N, payload) -> write_word(N+1, csum) -> fence -> write_word(0, header) -> fence` | Any cut at step `1..=(N + 2)` leaves `words[0] == 0` and fails closed with `Err(RetentionError::EmptyOrTorn)` |
| `WakeScheduler<N>` ([`src/wake_hooks.rs`](src/wake_hooks.rs)) | `register` -> `plan_wake` / `plan_opportunistic` -> `record_completion` / `record_completion_with_status` -> `unsuspend` / `reset` | Headroom-exempt hooks still obey `per_wake_budget_us`; aging saturates at `254`; non-consecutive overruns reset streak |
| `BatterySamplerPolicy` ([`src/battery.rs`](src/battery.rs)) | `sync_load_state` -> `can_sample` -> `record_sample` -> `reset` | Blocks sampling during load and `post_tx_holdoff_ms` across `u16::MAX -> 0` wraparound; rotates `window_idx` independently of `window_len` |
| `SleepPinPlan` / `IdleSleepTracker` / `AdaptivePollCadence` ([`src/sleep_plan.rs`](src/sleep_plan.rs)) | `empty()` -> populate -> `sleep_holds()`/`wake_inputs()`/`retained_pin_mask()`; `tick()` / `next_interval_ms()` | Count accessors clamp to array bounds; pins `>= 64` ignored cleanly; tracker resets `idle_ms` on `stay_awake` and uses saturating arithmetic |
| `PersistentConfigStore` ([`src/storage.rs`](src/storage.rs)) | `open` -> `record_boot_start` -> `load_active` -> `mark_boot_healthy` -> `commit_config` | Streams 64 B CRC chunks; scrubs buffer on `CompiledDefaults`; payload programmed before `"MHCF"` header; fails closed at `u32::MAX` |

## Invariants & Verification Evidence

| Invariant | Enforcement Mechanism | Evidence | Gaps |
| --- | --- | --- | --- |
| `#![no_std]`, zero heap, `#![forbid(unsafe_code)]`, empty `[dependencies]` | Crate attributes in [`src/lib.rs`](src/lib.rs) + [`Cargo.toml`](Cargo.toml) | `cargo clippy --workspace --all-targets -- -D warnings`, `cargo test --workspace` | None |
| Move-only `!Clone` `#[must_use]` RAII guards, generation rollover & atomic concurrency | Private struct fields + `#[must_use]` + omitted `Clone`/`Copy` + `AtomicU32` CAS/bitmask | `16/16` doctests (`8 compile_fail` + `8 compiling twins`) + `proof_leases_and_claim_window_fencing`, `proof_claim_window_u32_max_rollover_and_atomic_slot_guard`, `proof_dormancy_rail_gate_and_pin_uniqueness`, `proof_sleep_lock_nested_light_and_deep_guards`, and `3/3` Loom interleaving proofs (`loom_tests` in [`src/lib.rs`](src/lib.rs)) | Data-bearing `UnsafeCell` atomic `ExclusiveOwner<T>` remains in `od-device` (`miser` keeps `#![forbid(unsafe_code)]`) |
| `RtcMarginEstimator` 19-word retention bijection, ppm bounds & `CalibratedGuardState` generation fencing | 2-bit packed epochs + `[5_000, 70_000]` clamping + generation promotion in [`src/rtc_margin.rs`](src/rtc_margin.rs) | `proof_rtc_margin_estimator_bounds_retention_and_calibrated_guard` + unit test | None |
| 5-sample battery ring rotation, holdoff across `u16::MAX -> 0`, rounded-EMA deadband | Decoupled `window_idx`/`window_len` + `sync_load_state` in [`src/battery.rs`](src/battery.rs) | `proof_battery_sampler_rotation_holdoff_and_ema_bounds` + unit test | None |
| `WakeScheduler` safety-margin parity, exempt budget, aging `< 255`, overrun suspension | `required_headroom_for_budget`, `MAX_AGED_PRIORITY = 254` in [`src/wake_hooks.rs`](src/wake_hooks.rs) | `proof_wake_scheduler_headroom_exempt_budget_aging_and_overruns` + Loom `AtomicWakeQueue` proof + unit test | None |
| Real torn-write prefix rejection (`1..=N+2`), 128-bit single-bit-flip detection, strict clock flags | `write_committed`, `checksum_slot`, `CLOCK_VALID_MASK` in [`src/retention.rs`](src/retention.rs) & [`src/clocks.rs`](src/clocks.rs) | `proof_rtc_retention_real_torn_writes_bitflips_and_clock_flags` + unit test | Silicon `RTC_FAST`/`.uninit` brownout behavior verified per MCU in `hypnos-*` |
| `const`-specialized TLV preflight non-mutation, NOR `"MHCF"`/`"MHB1"` torn-commit safety (`reserved == 0` trailer) & boot-log rollover | `TlvWriter`, `WordProgram`, `SlotHeader::decode`, `PersistentConfigStore`, `BootLog` in [`src/tlv.rs`](src/tlv.rs) & [`src/storage.rs`](src/storage.rs) | `proof_tlv_preflight_and_nor_storage_rollback`, `proof_persistent_config_store_real_torn_commits_and_boot_log_rollover` + unit test | Async NOR storage wrapper lives in `hypnos::flash` (verified in lockstep) |
| `SleepPinPlan` count clamping, enabled-wake validation & exact retained mask, `IdleSleepTracker`, `AdaptivePollCadence` | Clamped slice accessors, `can_enter_deep_sleep_for_max_pin`, & saturating arithmetic in [`src/sleep_plan.rs`](src/sleep_plan.rs) | `proof_sleep_pin_plan_clamping_and_retained_mask` (exact bitmask oracle) + `proof_idle_sleep_tracker_and_adaptive_cadence` + unit test | `SleepPinPlan` fields remain `pub` for cross-crate struct literals; invariant checks are enforced by accessors rather than a private constructor |
