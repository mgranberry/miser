# `miser` & `hypnos`

> **Hoard every microamp.** A 4-crate `#![no_std]` embedded power-hygiene workspace shared across `rodie` (OpenDisplay e-paper firmware) and `meshanthrope` (solar/battery LoRa mesh firmware & simulator).

---

## Workspace Layout

| Layer | Crate | Safety | Purpose |
| :--- | :--- | :--- | :--- |
| **Layer 0** | [`crates/miser`](crates/miser/ARCHITECTURE.md) | `#![no_std]`, zero heap, `#![forbid(unsafe_code)]`, **zero deps** | Pure state machines: `DormantPeripheral`, `RailPowerGate`, `SleepLock`, `SleepPinPlan`, `IdleSleepTracker`, `AdaptivePollCadence`, `WakeScheduler`, `AtomicWakeQueue`, `BoardClocks`/`SleepClockState`, `RtcMarginEstimator`, `RtcRetentionSlot`, `BatterySamplerPolicy`, `PersistentConfigStore`, `TlvReader`/`TlvWriter`, `PinReservationSet`, `ExclusiveOwner`, `AtomicSlotGuard`, `ClaimWindow`. |
| **Layer 1** | [`crates/hypnos`](crates/hypnos/ARCHITECTURE.md) | `#![no_std]`, zero heap, `#![forbid(unsafe_code)]`, chip-agnostic | Embassy async runtime shim: `HypnosRunner` (`Overlap` + `PostWake` forced-awake loop), `SharedClaimWindow`, platform traits (`CpuClockControl`, `RcCalibrator`, `DeepSleepExecutor`, `HypnosPlatform`), and `SyncNorFlashAdapter` / `AsyncNorFlashAdapter` / `AsyncPersistentConfigStore`. |
| **Layer 2** | [`crates/hypnos-nrf`](crates/hypnos-nrf/ARCHITECTURE.md) | `#![no_std]`, targeted `unsafe` (`// SAFETY:`) | Nordic `nRF52840`: VDDH/DCDC, bounded `LFXO` probe, `LFRC` fallback, MPSL LFCLK translation, GPIO/System OFF, QSPI `0xB9` DPD, `DormantQspi` (Errata 122), `DormantSaadc`, `LPCOMP`, `SharedHfclk`, `TimeslotFlash`. |
| **Layer 2** | [`crates/hypnos-esp`](crates/hypnos-esp/ARCHITECTURE.md) | `#![no_std]`, targeted `unsafe` (`// SAFETY:`) | Espressif `ESP32-C3`: `EspRtcFastWords`, `TIMG0` `XTAL32K` probe, PLL 80/160 MHz CPU scaling, `UsbWakeLock`, `esp-rtos` auto light-sleep, pad-hold, timed deep sleep keeping `RTC_FAST` powered, `WakeLock`-guarded SAR ADC, `TSENS`. |

See [`ARCHITECTURE.md`](ARCHITECTURE.md) for the ownership registry and [`AGENTS.md`](AGENTS.md) for engineering and formal verification guardrails.

---

## Sleep integration

See the [sleep and recovery contract](HANDOFF.md) before upgrading. Hypnos wake hooks require recovered `WakeAccess`. Retained sleep consumes `PreparedSleep`. System OFF and latch shutdown consume `PreparedShutdown`. Raw System OFF and latch release helpers are private.

## Verification Commands

```bash
# Host workspace tests, doctests (compile_fail + twins), and strict Clippy
cargo test --workspace
cargo test --workspace --doc
cargo clippy --workspace --all-targets -- -D warnings

cargo test --workspace --all-features
python3 tools/verify_alloy.py

# Architecture registry & local markdown link drift gate (root + all 4 crates)
python3 tools/check_architecture_docs.py

# Bounded CBMC formal verification suite (Layer 0 + Layer 1, 27 harnesses, <30s hard limit)
cargo kani -Z unstable-options -p miser -p hypnos --output-format terse --harness-timeout 30s -j4

# Exhaustive Loom atomic concurrency interleaving suite (AtomicSlotGuard + AtomicWakeQueue)
RUSTFLAGS="--cfg loom" cargo test -p miser --lib loom_tests --release

# Bare-metal Layer 2 cross-compilation
cargo check --manifest-path crates/hypnos-nrf/Cargo.toml --target thumbv7em-none-eabihf --features nrf52840
cargo check --manifest-path crates/hypnos-nrf/Cargo.toml --target thumbv7em-none-eabihf --features nrf52840,mpsl
# On hosts without gcc-arm-none-eabi / newlib, pass BINDGEN_EXTRA_CLANG_ARGS="-ffreestanding" for nrf-mpsl-sys / nrf-sdc-sys:
BINDGEN_EXTRA_CLANG_ARGS="-ffreestanding" cargo check --manifest-path crates/hypnos-nrf/Cargo.toml --target thumbv7em-none-eabihf --features nrf52840,mpsl
cargo +nightly check --manifest-path crates/hypnos-esp/Cargo.toml --target riscv32imc-unknown-none-elf -Z build-std=core,alloc --features esp32c3
cargo +nightly check --manifest-path crates/hypnos-esp/Cargo.toml --target riscv32imc-unknown-none-elf -Z build-std=core,alloc --features esp32c3,rtos
ESP_HAL_CONFIG_USE_XTAL32K=true cargo +nightly check --manifest-path crates/hypnos-esp/Cargo.toml --target riscv32imc-unknown-none-elf -Z build-std=core,alloc --features esp32c3,rtos,xtal32k
```
