# `hypnos` Crate Architecture & Ownership Registry

Layer 1 chip-agnostic `#![no_std]`, zero-heap, `#![forbid(unsafe_code)]` Embassy async runtime shim over [`miser`](../miser/ARCHITECTURE.md).

Follows the [workspace guardrails](../../AGENTS.md) and [crate guardrails](AGENTS.md).

**Single source of truth** — Scheduling policy, headroom math, sleep locks, claim tokens, and `"MHCF"`/`"MHB1"` boot-streak/slot-selection rules originate solely in [`miser`](../miser/ARCHITECTURE.md); `hypnos` adds only Embassy async executors, `embedded-storage` adapters, and platform trait contracts.

## Ownership & Responsibility Registry

| Responsibility / Resource | Authoritative Module & Symbol | Owned State | Writers | Callers / Readers / External Effects |
| --- | --- | --- | --- | --- |
| Crate root | [`src/lib.rs`](src/lib.rs) | Stateless module root | None | Re-exports `miser` and exposes `claim`, `flash`, `hal`, `runner`, `sleep_planner`, `spi_cs` |
| Host async test suite | [`src/tests.rs`](src/tests.rs) | `#[cfg(test)]` test module | None | Verified via `cargo test -p hypnos` |
| Platform hardware contracts | [`src/hal.rs`](src/hal.rs) (`CpuClockControl`, `RcCalibrator`, `DeepSleepExecutor`, `HypnosPlatform`) | Trait contracts (stateless) | Implemented by `hypnos-nrf`, `hypnos-esp`, and board crates | Decouples clock tiering, RC measurement, idle audits, and sleep-hold pins from silicon; `DeepSleepExecutor::enter_deep_sleep` is type-gated on [`PreparedSleep`](../../HANDOFF.md) containing the checked permit and bound plan and timer |
| Mutex-guarded claim window | [`src/claim.rs`](src/claim.rs) (`SharedClaimWindow`) | `Mutex<M, RefCell<ClaimWindow>>` | `begin`, `complete`, `cancel`, `reset` | Coordinates move-only `ClaimToken` issuance/fencing across Embassy tasks |
| Forced-awake, live-headroom & SAR-ADC scavenging async runner | [`src/runner.rs`](src/runner.rs) (`WakeCycleReport`, `StandaloneWakeReport`, `HypnosRunner`, `scavenge_while_awake`, `run_adc_guarded`, `run_divider_adc_guarded`, `run_battery_ocv_guarded`, `wait_for_wake_or_opportunity`, `wait_for_deep_sleep_window`) | `WakeScheduler<N>`, `WakeQueue` | `register`, `unregister`, `defer`, `drain_external_mask`, `run_forced_wake`, `run_forced_wake_live`, `run_standalone_due`, `run_standalone_due_live`, `sleep_and_service_until`, `scavenge_while_awake`, `run_adc_guarded`, `run_divider_adc_guarded`, `run_battery_ocv_guarded` | Fails closed on `SleepLock::acquire_no_light_sleep()?`; `scavenge_while_awake` leaves `LightSleep` enabled during mandatory waits and gates `NoLightSleep` strictly around each SAR ADC read; `run_divider_adc_guarded` supports under-load switched divider reads; `run_battery_ocv_guarded` enforces quiet-window `BatterySamplerPolicy` OCV |
| Sync & async NOR flash adapters + async `"MHCF"`/`"MHB1"` store & borrow-bound linear `AsyncFlashWriteTx<'a, F>` | [`src/flash.rs`](src/flash.rs) (`SyncNorFlashAdapter`, `AsyncNorFlashRegion`, `AsyncNorFlashAdapter`, `AsyncPersistentConfigStore`, `AsyncFlashWriteTx`) | Validated `base_offset` + `BootLog` cursor `(next_slot, streak)`, `failed_sectors`, `committed_this_boot` | `open`, `record_boot_start`, `load_active`, `mark_boot_healthy`, `begin_commit`, `AsyncFlashWriteTx::{write_payload, commit_after_payload, abort_and_quarantine}`, `commit_config`, `commit_config_typed` | Bridges `embedded-storage` / `embedded-storage-async` with 4-byte `0xFF`-padded writes, reuses `miser::storage` decision functions & typed `SectorIdx`/`SlotGeneration`, borrow-binds `&'a mut` store+flash for transaction lifetime, and keeps linear drop-bomb armed across `.await` suspension points |
| Polarity-aware, lease-aware sleep pin planner | [`src/sleep_planner.rs`](src/sleep_planner.rs) (`LeaseBit`, `LeaseMask`, `PinElectricalRole`, `OutputSleepPolicy`, `PinDeclaration`, `ExpanderHoldPin`, `PlannedSleepPins`, `SleepPinPlanError`, `SleepPinPlanner`) | Single-declaration `[Option<PinDeclaration>; N]` + `PinReservationSet<255>` + `[u16; 4]` expander bitmask | `set_analog_wake`, `set_power_rail`, `set_power_latch`, `declare`, `build` | Eliminates grounded-button push-pull contention (`GPIO21`/`K1`), active-low FET glitches (`P0.14`), and GNSS `VRTC` wipes (`P0.08`) by deriving physical levels from `(active_high, OutputSleepPolicy, active_leases)` |
| Exclusive shared-SPI CS guard & atomic I/O expander shadow | [`src/spi_cs.rs`](src/spi_cs.rs) (`ExpanderPin`, `ExpanderBus`, `ExpanderError`, `CsError`, `ExpanderShadow`, `SharedSpiCsGuard`) | Owned bus `B`, `[u8; N]` output shadow, `[u8; N]` `cs_mask`, `CsState` (`Idle \| Active \| BusFault`) | `ExpanderShadow::{init, set_pin, acquire_cs, recover_all_cs_high}`, `SharedSpiCsGuard::release` | Enforces all-CS-high init invariant, physical bus binding (`release()` takes no external bus), single-CS mutual exclusion (static borrow + runtime state + linear drop-bomb), and fail-closed `BusFault` latching on both acquire and release I2C errors |
| Bounded CBMC (`cargo kani`) formal verification suite | [`src/kani_proofs.rs`](src/kani_proofs.rs) | 4 `#[kani::proof]` harnesses | None | Verified via `cargo kani -Z unstable-options -p hypnos --output-format terse --harness-timeout 30s -j4` |

## Architecture Diagram

```mermaid
flowchart LR
    Miser["miser (Layer 0 zero-dep state machines)"]
    Embassy["embassy-time / embassy-sync / embassy-futures / embedded-storage(-async)"]

    subgraph Hypnos["hypnos (Layer 1)"]
        Hal["hal.rs (CpuClockControl, RcCalibrator, DeepSleepExecutor, HypnosPlatform)"]
        Claim["claim.rs (SharedClaimWindow<M>)"]
        Runner["runner.rs (HypnosRunner<N>)"]
        Flash["flash.rs (Sync/Async adapters + AsyncPersistentConfigStore)"]
        Planner["sleep_planner.rs (SleepPinPlanner<N>)"]
        SpiCs["spi_cs.rs (ExpanderShadow<B, N> + SharedSpiCsGuard)"]
    end

    Layer2["hypnos-nrf / hypnos-esp / board runtimes"]

    Runner -->|WakeAccess| Miser
    Runner --> Embassy
    Claim --> Miser
    Claim --> Embassy
    Flash --> Miser
    Flash --> Embassy
    Hal --> Miser
    Layer2 --> Hypnos
```

## Stateful Flow Lifecycles

| Component | Lifecycle Transitions | Failure / Rollback Guarantee |
| --- | --- | --- |
| `HypnosRunner::run_forced_wake` ([`src/runner.rs`](src/runner.rs)) | Borrow recovered `WakeAccess` -> acquire `SleepGuard(Light)` -> drain `WakeQueue` -> `plan_opportunistic` -> `join(mandatory, overlap)` (rechecking headroom for `idx > 0`) -> record `overlap_executed` / `overlap_deferred` -> headroom-check & run each `PostWake` -> drop guard | Future cancellation drops `_light_guard` immediately; shrunk headroom defers remaining hooks with `completed = false` |
| `HypnosRunner::run_standalone_due` & `sleep_and_service_until` ([`src/runner.rs`](src/runner.rs)) | Sleep via `sleep_until_next_due` -> acquire `SleepGuard(Light)` -> drain `WakeQueue` -> `plan_opportunistic` -> headroom-check & run each due hook -> drop guard -> stop spinning if `executed == 0` | Future cancellation drops `_light_guard` immediately; headroom-deferred hooks sleep directly to `deadline` without busy-spinning |
| `AsyncPersistentConfigStore` ([`src/flash.rs`](src/flash.rs)) | `open` -> `record_boot_start` -> `load_active` -> `mark_boot_healthy` -> `commit_config` | Payload programmed before `"MHCF"` header, readback CRC verified, single commit per healthy boot |
| `SharedClaimWindow<M>` ([`src/claim.rs`](src/claim.rs)) | `begin()` -> `is_current(&tok)` -> `complete(tok)` / `cancel()` / `reset()` | Cancelled/reused tokens fail `complete()` without clearing the active claim |

## Invariants & Verification Evidence

| Invariant | Enforcement Mechanism | Evidence | Gaps |
| --- | --- | --- | --- |
| `#![no_std]`, zero heap, `#![forbid(unsafe_code)]`, chip-agnostic | Crate attributes in [`src/lib.rs`](src/lib.rs) + [`Cargo.toml`](Cargo.toml) | `cargo clippy -p hypnos --all-targets -- -D warnings` | None |
| `run_forced_wake` releases `SleepLock` on completion and future cancellation | Lexical `_light_guard` RAII drop | Host test `hypnos_runner_executes_overlap_and_post_wake_and_releases_sleep_lock` | `join(mandatory, overlap_fut)` runs `Overlap` hooks sequentially, does not preempt a slow `Overlap` hook when `mandatory` finishes, and attributes cooperative `mandatory` poll wall-clock time to `Overlap` `elapsed_us`; not yet wired into `rodie` / `lora-mesh` board loops |
| `AsyncPersistentConfigStore` enforces rollback, torn-write safety & lockstep parity with `PersistentConfigStore` | Reuses `miser::storage::{select_active_slot, plan_slot_commit, step_boot_streak, SlotHeader}` | Host tests `sync_and_async_nor_flash_adapters_preserve_neighbors_and_rollback` and `sync_and_async_config_stores_stay_in_lockstep_across_every_torn_cut_and_crash_loop` | Supports `ERASE_SIZE == 4096` and `WRITE_SIZE in {1, 2, 4}` only (not 8 B / 16 B internal flash controllers such as `nRF54L` / `STM32H7`) |
| `SyncNorFlashAdapter` / `AsyncNorFlashAdapter` validate geometry, alignment, bounds & batch aligned writes | `valid_geometry`, `checked_offset_addr`, `RefCell<F>` (`SyncNorFlashAdapter`), `AlignedChunk` | Kani proofs `proof_aligned_chunk_bounds_nor_preservation_and_max_three_writes` & `proof_flash_adapter_geometry_and_checked_addr_overflow_fencing` + host tests in [`src/tests.rs`](src/tests.rs) | `SyncNorFlashAdapter::read` returns `Err(VerifyFailed)` only on re-entrant `RefCell` borrow |
| `SleepPinPlanner` polarity/lease resolution, open-drain HiZ, full `0..=254` HiZ bitset, `PIN_UNUSED` latch rejection, `ExpanderOutput` `ReleaseHiZ` rejection, duplicate-pin non-mutation & grounded-button push-pull exclusion | Private-field `PinDeclaration`, `PinReservationSet<255>`, `PinNumber::new` latch validation, `UnsupportedExpanderHiZ`, `LeaseMask`, `[u64; 4]` `hiz_pins`, `physical_level` in [`src/sleep_planner.rs`](src/sleep_planner.rs) | Kani proof `proof_sleep_pin_planner_polarity_leases_and_no_button_contention` (`5/5` covers), 2 `compile_fail` + 2 compiling twin doctests, and unit test | None |
| `ExpanderShadow<B, N>` + `SharedSpiCsGuard` all-CS-high init, physical bus binding, single-CS mutual exclusion & fail-closed `BusFault` latching on ambiguous acquire/release I2C errors | Owned `bus: B`, private-constructor `init`, CS-mask protection in `set_pin`, move-only linear drop-bomb `SharedSpiCsGuard`, `BusFault` latching (blocks `acquire_cs` and `set_pin`) + `recover_all_cs_high` in [`src/spi_cs.rs`](src/spi_cs.rs) | Kani proof `proof_expander_shadow_all_cs_high_mutual_exclusion_and_i2c_rollback` (`7/7` covers), 5 `compile_fail` + 3 compiling twin doctests, and unit + drop-bomb panic tests | Release builds without `debug_assertions` rely on `CsState::Active` runtime fencing + `recover_all_cs_high` if a guard is leaked via `core::mem::forget` |
| Relational & temporal `"MHCF"`/`"MHB1"` flash + `DeepSleepExecutor` permit/audit gating (`HYP-09`) | Alloy `6.2.0` inductive temporal model [`formal/alloy/hypnos_flash_and_sleep.als`](../../formal/alloy/hypnos_flash_and_sleep.als) locked to [`src/hal.rs`](src/hal.rs), [`src/flash.rs`](src/flash.rs), and [`src/kani_proofs.rs`](src/kani_proofs.rs) via [`tools/verify_alloy.py`](../../tools/verify_alloy.py) | `python3 tools/verify_alloy.py` (`9/9` checks `UNSAT`, `9/9` witnesses `SAT`, `12/12` negative mutants killed, Rust ↔ Alloy & Kani 1-to-1 sync verified) | Models chip-agnostic `DeepSleepExecutor` & async flash delegation; silicon register sequences remain verified in `hypnos-nrf` / `hypnos-esp` |

The runner rechecks live radio headroom before the first overlap hook and each subsequent non-exempt hook because mandatory work can consume the planned budget.

All hook execution paths borrow `WakeAccess` from the recovered device. The boot-bound lock and owner borrows exclude terminal preparation during work. The board owns the schema and must keep raw owners private.

Both Hypnos switched-divider helpers arm cleanup under `NoLightSleep` before calling `set_divider(true)`. On return, cancellation or unwind, cleanup calls `set_divider(false)` once before releasing the lock. Panic abort skips destructors.
