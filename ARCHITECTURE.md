# `miser` Workspace Architecture & Ownership Registry

4-crate layered `#![no_std]` MCU power-hygiene workspace shared across `rodie` (`od-device`, `od-nrf`, `od-esp32`) and `lora-mesh` (`meshanthrope-device`, `mesh-sim`).

Follows the [workspace guardrails](AGENTS.md#2-anti-apotheosis--self-maintaining-architecturemd-registry).

**Single source of truth** — All pure `#![no_std]` state machines live strictly in [`crates/miser`](crates/miser/ARCHITECTURE.md) (Layer 0, empty `[dependencies]`, `#![forbid(unsafe_code)]`). Chip-agnostic Embassy async orchestration and `embedded-storage` adapters live strictly in [`crates/hypnos`](crates/hypnos/ARCHITECTURE.md) (Layer 1, `#![forbid(unsafe_code)]`). Silicon PAC registers, errata, volatile `RTC_FAST`, and radio-coex timeslots live strictly in [`crates/hypnos-nrf`](crates/hypnos-nrf/ARCHITECTURE.md) and [`crates/hypnos-esp`](crates/hypnos-esp/ARCHITECTURE.md) (Layer 2).

## Ownership & Responsibility Registry

`miser::timer::DeadlineSlot<K>` (and `ArmedTimerGuard<Id>`), `miser::lease::{LeaseSlot<L>, WindowLease<K, L>, WindowSpan}`, `miser::table::{BoundedTable, BoundedSet}`, `miser::handoff::{SleepHold, VolatileState}`, and `miser::scavenge::ScavengeSession` (`AdcGuard`, `DividerGuard`, `OcvGuard`) own volatile deadlines, timed resource leases, priority-isolated tables, structural sleep-hold folding, and centralized BLE/panel forced-awake SAR ADC scavenging + quiet-window OCV battery sampling. See `formal/quint/*.qnt`, `crates/miser/tests/*_itf_conformance.rs`, and `crates/miser/src/kani_proofs/primitives.rs`.

Layer 0 also owns guarded radio slot selection, contiguous sequence watermarks, and niche-packed optional millisecond deadlines. The [crate registry](crates/miser/ARCHITECTURE.md) records the caller contracts and focused Kani harnesses.

| Layer | Workspace Crate | Authoritative Docs | Safety & Dependency Boundary | Primary Downstream Consumers |
| --- | --- | --- | --- | --- |
| Layer 0 | `crates/miser` | [`crates/miser/ARCHITECTURE.md`](crates/miser/ARCHITECTURE.md) | `#![no_std]`, `#![forbid(unsafe_code)]`, zero dependencies | `hypnos`, `hypnos-nrf`, `hypnos-esp`, `rodie/crates/od-device`, `lora-mesh/crates/meshanthrope-device`, `lora-mesh/crates/mesh-sim` |
| Layer 1 | `crates/hypnos` | [`crates/hypnos/ARCHITECTURE.md`](crates/hypnos/ARCHITECTURE.md) | `#![no_std]`, `#![forbid(unsafe_code)]`, chip-agnostic Embassy shim | `hypnos-nrf`, `hypnos-esp`, future Embassy firmware crates |
| Layer 2 | `crates/hypnos-nrf` | [`crates/hypnos-nrf/ARCHITECTURE.md`](crates/hypnos-nrf/ARCHITECTURE.md) | `#![no_std]`, `thumbv7em-none-eabihf`, targeted `unsafe` with `// SAFETY:` | `rodie/devices/od-nrf` (and future Meshanthrope nRF52840 boards) |
| Layer 2 | `crates/hypnos-esp` | [`crates/hypnos-esp/ARCHITECTURE.md`](crates/hypnos-esp/ARCHITECTURE.md) | `#![no_std]`, `riscv32imc-unknown-none-elf` (`esp32c3`) / `xtensa-esp32s3-none-elf` (`esp32s3`), targeted `unsafe` with `// SAFETY:` | `rodie/devices/od-esp32` and future Meshanthrope ESP32-S3 boards |

## Architecture Diagram

```mermaid
flowchart TB
    Miser["crates/miser (Layer 0: pure zero-dep #![no_std] + #![forbid(unsafe_code)])"]
    Hypnos["crates/hypnos (Layer 1: chip-agnostic Embassy shim + #![forbid(unsafe_code)])"]
    Nrf["crates/hypnos-nrf (Layer 2: nRF52840 PAC / Errata 122 / MPSL)"]
    Esp["crates/hypnos-esp (Layer 2: ESP32-C3 RTC_FAST / TIMG0 / PLL / esp-rtos)"]

    Rodie["rodie (od-device / od-nrf / od-esp32)"]
    Mesh["lora-mesh (meshanthrope-device / mesh-sim)"]

    Hypnos --> Miser
    Nrf --> Hypnos
    Nrf --> Miser
    Esp --> Hypnos
    Esp --> Miser
    Rodie --> Miser
    Rodie --> Nrf
    Rodie --> Esp
    Mesh --> Miser
```

## Stateful Flow Lifecycles

| Boundary | Lifecycle Owner | Contract |
| --- | --- | --- |
| [Sleep handoff](HANDOFF.md) | Miser binds one sleep lock at boot and owns the consumed bank and recovery evidence. Hypnos requires awake access for work. Silicon consumes the terminal preparation. | Recovery precedes application work. Failed staging cannot publish. Shutdown needs unanimous consent to loss. |
| Host & simulator power hygiene | [`crates/miser`](crates/miser/ARCHITECTURE.md) | Pure state machines (`RtcRetentionSlot`, `WakeScheduler`, `BatterySamplerPolicy`, `SleepPinPlan`, `PersistentConfigStore`, `RadioCadence`, `ActiveWindowTracker`) execute identically on host, sim, and MCUs |
| Async forced-awake & standalone maintenance execution + NOR storage | [`crates/hypnos`](crates/hypnos/ARCHITECTURE.md) | `HypnosRunner` acquires `SleepGuard(Light)`, runs `Overlap` concurrently with mandatory work (`run_forced_wake` / `run_forced_wake_live`), services standalone periodic/deferred hooks between radio deadlines (`run_standalone_due` / `run_standalone_due_live`, `sleep_and_service_until`), re-checks live headroom starting with the first overlap hook (aging skipped hooks via `record_headroom_skip`), and exports `scavenge_while_awake` (leaving `LightSleep` enabled during mandatory waits and gating `NoLightSleep` strictly around each SAR ADC read), `run_adc_guarded`, `run_divider_adc_guarded`, `run_battery_ocv_guarded`, `wait_for_wake_or_opportunity`, and `wait_for_deep_sleep_window`; `AsyncPersistentConfigStore` delegates slot/streak math to `miser::storage` |
| Silicon sleep / clock / errata adapters | [`crates/hypnos-nrf`](crates/hypnos-nrf/ARCHITECTURE.md), [`crates/hypnos-esp`](crates/hypnos-esp/ARCHITECTURE.md) | Thin PAC wrappers translating `miser` plans into register sequences (`LFXO`/`TIMG0`, `DPM`/`0x4002_9054`, `pad_hold`, `rtc_fastmem_pd_en`) |

## Invariants & Verification Evidence

| Invariant | Enforcement Mechanism | Evidence | Gaps |
| --- | --- | --- | --- |
| `crates/miser` has zero deps and `miser` + `hypnos` forbid `unsafe` | [`crates/miser/Cargo.toml`](crates/miser/Cargo.toml), `#![forbid(unsafe_code)]` | `cargo test --workspace`, `cargo test --workspace --doc`, `cargo clippy --workspace --all-targets -- -D warnings` | None |
| Layer 0 & Layer 1 formal soundness (`52/52` Kani proofs including `miser::math` restoring-div & `HYP-11` O(1) clock-tier slot advance, clamped residual retention, exact bounded `ppm_trim` with fail-closed non-exact fractional underflow-lift rejection, 18-word v3 `RtcStorable` roundtrip, NIST SP 800-90B RCT+APT `NistHealthMonitor` / `VerifiedCrypto<E>`, `SleepPinPlanner` polarity/lease resolution, and `ExpanderShadow<N>` / `SharedSpiCsGuard` mutual exclusion + I2C rollback `< 30 s` (`48` `miser` + `4` `hypnos`) + `6/6` Quint specs (TLC + Apalache + `22/22` mutants + zero-wildcard ITF replay `>= 90%` line coverage) + `3` Loom interleaving proofs + `9/9` Alloy `6.2.0` checks) | [`crates/miser/src/kani_proofs/mod.rs`](crates/miser/src/kani_proofs/mod.rs), [`crates/hypnos/src/kani_proofs.rs`](crates/hypnos/src/kani_proofs.rs), Quint suite [`formal/quint/`](formal/quint/deadline_slot.qnt) + [`tools/verify_quint.py`](tools/verify_quint.py) + [`tools/check_quint_coverage.py`](tools/check_quint_coverage.py), Loom suite in [`crates/miser/src/loom_tests.rs`](crates/miser/src/loom_tests.rs), Alloy model [`formal/alloy/hypnos_flash_and_sleep.als`](formal/alloy/hypnos_flash_and_sleep.als) + [`tools/verify_alloy.py`](tools/verify_alloy.py) | `cargo kani -Z unstable-options -p miser -p hypnos --output-format terse --harness-timeout 30s -j4`, `python3 tools/verify_quint.py`, `python3 tools/check_quint_coverage.py`, `RUSTFLAGS="--cfg loom" cargo test -p miser --lib loom_tests`, and `python3 tools/verify_alloy.py` (`9/9` `UNSAT`, `9/9` `SAT` witnesses, `12/12` mutants killed) | Data-bearing `UnsafeCell` atomic `ExclusiveOwner<T>` stays in `rodie/crates/od-device` (Layer 0 uses `#![forbid(unsafe_code)]` `AtomicSlotGuard` + `AtomicWakeQueue`) |
| Bare-metal Layer 2 cross-compilation | Standalone manifests under `crates/hypnos-nrf` and `crates/hypnos-esp` | `cargo check` on `thumbv7em-none-eabihf` (`nrf52840`, `nrf52840,mpsl`) and `riscv32imc-unknown-none-elf` (`esp32c3`, `esp32c3,rtos`, `esp32c3,rtos,xtal32k`) | `xtensa-esp32s3-none-elf` toolchain not installed on this host; CI/CD deferred |
| Docs & module registration stay in sync across all 4 crates | [`tools/check_architecture_docs.py`](tools/check_architecture_docs.py) | `python3 tools/check_architecture_docs.py` | None |

## Sleep handoff

```mermaid
flowchart LR
    Boot --> Consume --> Validate
    Validate -->|complete| Restore
    Validate -->|absent or invalid| RecoverLost
    Restore -->|success| Ready
    RecoverLost -->|success| Ready
    Ready -->|audit and stage| Prepared
    Prepared -->|abort| Ready
    Prepared -->|publish| Sleep --> Boot
    Ready -->|all consent| Shutdown --> Boot
```

## Architectural Review & Known Cross-Repo Follow-Ups

1. **Remaining Parallel State Machines Across `miser`, `rodie/crates/od-device`, and `lora-mesh/crates/meshanthrope-core`:**
   - **`DormantPeripheral` & `IdleLeakFlags`:** `od-device::power::dormant` still keeps its zero-sized `PeripheralDormancy` trait and 9-bit `Display`-formatted `IdleLeakFlags` with bit positions distinct from `miser::dormant::IdleLeakFlags(u16)` (requiring `POWER_OR_CLOCK` + `raw_detail` translation in `od-nrf` / `od-esp32`). Widening `IdleLeakFlags` to a unified `u32` taxonomy across `miser`, `od-device`, and `meshanthrope-device` requires updating `meshanthrope-device` Kani proofs and `od-device` `Display` tests together.
   - **`SleepClockPlan` / `BoardClocks` / `RtcClockRetention`:** `od-device::power::clocks` carries BLE/FlexTLV extensions (`BleSleepClockChoice::MainXtalDivided`, `hf_xtal_ble_lp_fallback`, `reserved_pins`, `probe_timeout_ms`, two-phase `resolve_boot_clocks`, and `InternalRcClock` owning `CalibratedGuardState` with `CLOCK_BIT_HF_FALLBACK` in RTC RAM) that are not yet merged into `miser::clocks`.
   - **`PersistentConfigStore` & Bond Sectors:** `miser::storage` / `hypnos::flash` use `"MHCF"`/`"MHB1"` headers and `0xFC` healthy boot words (`WRITE_SIZE <= 4`, `ERASE_SIZE == 4096`), whereas `od-device::storage` uses `"ODCF"`/`"ODB1"`, dual payload+header CRCs, `0x00` healthy boot words, FlexTLV validation, and adjacent BLE bond sectors (`NrfFlashRegion`, `EspFlashRegion` + `OfflineEraseFlash`). Supporting 8 B / 16 B write granules (`nRF54L`, `STM32H7`) and const-generic slot/boot magic is needed before unifying both stores.
   - **`WakeScheduler`, `RtcMarginEstimator`, `BatterySamplerPolicy`, `ClaimWindow` & `ExclusiveOwner`:** `od-device` still retains its local copies (`u32` ms timestamps, deadline-bearing `ClaimWindow` with `ClaimGeneration`, and Loom-tested `AtomicU8` `ExclusiveOwner`), and `meshanthrope-core` retains zero-dep copies of `rtc_margin.rs` and `power.rs` due to `verify_formal_sync.py`'s empty-`[dependencies]` rule on `meshanthrope-core` (guarded by bit-for-bit parity tests in `meshanthrope-device`).
2. **Layer 1 `hypnos` Runtime Adoption & Cooperative `join` Semantics:**
   - `HypnosRunner`, `SharedClaimWindow`, `AsyncPersistentConfigStore`, and `hal::*` are host-tested in `crates/hypnos` but not yet wired into `rodie` board tasks (`nrf52`, `xteink-x4`) or `lora-mesh` (`SimDevice` / future `devices/meshanthrope-*`).
   - Inside `HypnosRunner::run_forced_wake`, `embassy_futures::join::join(mandatory, overlap_fut)` polls `Overlap` hooks sequentially, keeps `SleepLevel::Light` held until *both* futures finish (a slow `Overlap` hook is not preempted when `mandatory` completes), and measures wall-clock `start.elapsed()` across cooperative `mandatory` poll interleavings (which can over-attribute `mandatory` CPU bursts to an `Overlap` hook's `budget_us`). Dropping `run_forced_wake` mid-flight safely releases `SleepLock`, but drained `WakeQueue` bits stay queued in `WakeScheduler` without recording partial `Overlap` completions.
3. **Layer 2 (`hypnos-nrf` / `hypnos-esp`) Silicon Scope & Raw-Pin Ownership:**
   - **`hypnos-esp` Multi-Chip Portability:** `clocks.rs` and `sleep.rs` currently encode `ESP32-C3` register layouts (`SYSTEM.cpu_per_conf` 80/160 MHz PLL divider, 40 MHz XTAL `TIMG0` tick window `7_800..=11_800`, `ESP32C3_MAX_PIN = 21`, `LPWR.pad_hold`/`dig_pad_hold`, and `FUNC_OUT_SEL = 0x80`). Supporting `ESP32-S3` (`lora-mesh` target), `ESP32-C6`, or 26/32 MHz XTAL variants requires per-chip `#[cfg(feature = ...)]` clock/IOMUX modules.
   - **Raw Pin-Number PAC Helpers:** `hypnos-nrf::gpio` and `hypnos-esp::sleep` expose pin-number helpers (`drive_pin_level`, `disconnect_unused_gpio_buffers`, `qspi_flash_deep_power_down`, `set_pin_pad_hold`) that write PAC registers directly without consuming HAL `Peri<'d, Pin>` tokens; callers must enforce pin exclusivity via `PinReservationSet` and `SleepPinPlan`.
   - **Toolchain & CI/CD Gaps:** `nrf-mpsl-sys` bindgen requires `BINDGEN_EXTRA_CLANG_ARGS="-ffreestanding"` on hosts without `arm-none-eabi` sysroot headers (`newlib`), and automated multi-repo CI/CD across `miser`, `rodie`, and `lora-mesh` is not yet configured.

Both Hypnos switched-divider helpers arm cleanup under `NoLightSleep` before calling `set_divider(true)`. On return, cancellation or unwind, cleanup calls `set_divider(false)` once before releasing the lock. Panic abort skips destructors.
