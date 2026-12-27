# `hypnos-nrf` Crate Architecture & Ownership Registry

Layer 2 Nordic `nRF52840` `#![no_std]` HAL / PAC / errata crate over [`miser`](../miser/ARCHITECTURE.md) and [`hypnos`](../hypnos/ARCHITECTURE.md).

Follows the [workspace guardrails](../../AGENTS.md) and [crate guardrails](AGENTS.md).

**Single source of truth** — Hardware-agnostic dormancy, clock plans, sleep pin plans, and `AnalogWakeTrigger` originate in [`miser`](../miser/ARCHITECTURE.md); `hypnos-nrf` owns only `nRF52840` register sequences, Anomaly 122, `LPCOMP` IRQ wiring, `SharedHfclk`, and the `nrf-mpsl 0.4.0` `TimeslotFlash` workaround.

## Ownership & Responsibility Registry

| Responsibility / Resource | Authoritative Module & Symbol | Owned State | Writers | Callers / Readers / External Effects |
| --- | --- | --- | --- | --- |
| Crate root & feature gating | [`src/lib.rs`](src/lib.rs) | Stateless module root | None | Re-exports `miser`, `hypnos`, and gates `hfclk` / `timeslot_flash` under `feature = "mpsl"` |
| VDDH/DCDC, bounded `LFXO` probe & MPSL LFCLK config | [`src/clocks.rs`](src/clocks.rs) (`is_high_voltage_vddh`, `init_low_power_config*`, `probe_lfclk_xtal`, `detect_active_lfclk`, `embassy_lfclk_source*`, `mpsl_lfclk_config*`) | Stateless PAC `CLOCK`/`POWER` helpers | Callers at boot | Prevents `embassy_nrf::init` hangs on crystal-less boards and keeps `HFCLK = Internal` for MPSL |
| GPIO parking, `SENSE` wake, latch release, QSPI `0xB9` DPD, idle audit & type-gated System OFF | [`src/gpio.rs`](src/gpio.rs) (`NRF52840_MAX_PIN`, `nrf52840_system_off_context`, `disconnect_pin_input`, `connect_pin_input`, `drive_pin_level`, `arm_gpio_sense_wake`, `apply_sleep_hold_pins`, `release_power_latch`, `disconnect_unused_gpio_buffers`, `qspi_flash_deep_power_down`, `enter_system_off_with_plan`, `apply_charger_enable`, `read_charge_state`, `audit_idle_peripherals`, `park_pin_*`, `usb_vbus_present`, `disable_system_off_ram_retention`, `enter_system_off`, `reboot`, `enter_uf2_bootloader`) | Stateless PAC `P0`/`P1`/`POWER`/`QSPI`/`SPIM0..3`/`SAADC`/`UARTE0..1`/`TWIM0..1`/`GPIOTE`/`USBD`/`CLOCK`/`SCB` | Board boot/sleep/audit paths | Executes `miser::sleep_plan::SleepPinPlan`, gates `enter_system_off_with_plan` on [`PreparedShutdown`](../../HANDOFF.md) (no timer and unanimous RAM-loss consent), and returns `miser::dormant::IdleAuditReport` |
| Dormant QSPI NOR flash (`Errata 122`) | [`src/qspi.rs`](src/qspi.rs) (`QspiDormancy`, `DormantQspi`) | `DormantPeripheral<Qspi<'d>, QspiDormancy, true>` | `new`, `new_with_jedec_probe`, `read`, `write`, `erase` | Deactivates QSPI + writes `0x4002_9054 = 1`; `WAKE_ON_DROP = true` keeps `Qspi::drop` safe |
| Dormant 1-channel SAADC battery sampling | [`src/adc.rs`](src/adc.rs) (`SAADC_AVG_SAMPLES`, `ConfiguredSaadc`, `SaadcDormancy`, `DormantSaadc`, `new_dormant_saadc`, `init_dormant_saadc`, `pin_to_ain`, `raw_12bit_gain1_6_to_mv`, `read_pin_mv*`) | `DormantPeripheral<ConfiguredSaadc<'d>, SaadcDormancy, false>` | `read_pin_mv*` | Keeps `SAADC.ENABLE = 0` and `CH[0].PSELP = Nc` between readings |
| `LPCOMP` analog wake trigger | [`src/lpcomp.rs`](src/lpcomp.rs) (`InterruptHandler`, `LpcompWake`, `LPCOMP_WAKER`) | `ain`, `refsel`, static `AtomicWaker` | `new_*`, `stop`, `wait_for_trigger`, `arm_deep_sleep_wake`, `on_interrupt` | Implements `miser::sleep_plan::AnalogWakeTrigger` at `~0.5 µA` |
| Shared MPSL HFXO lease (`feature = "mpsl"`) | [`src/hfclk.rs`](src/hfclk.rs) (`SharedHfclk`, `HfclkLease`) | `starting` mutex, `active: RefCell<Option<(Hfclk, u8)>>` | `acquire`, `HfclkLease::drop` | Refcounts MPSL's single application HFXO request on one executor thread |
| MPSL timeslot NVMC flash driver (`feature = "mpsl"`) | [`src/timeslot_flash.rs`](src/timeslot_flash.rs) (`TimeslotFlash`, `TimeslotFlashError`, `IrqFreeRawMutex`, `STATE`) | Singleton `NVMC`, `taken`, `active_session`, `FlashOp`, 512 B `write_buf`, `waker`, `result` | `take`, `do_op`, `timeslot_session_callback` | Works around `nrf-mpsl 0.4.0` `RefCell` re-entrancy panic and restores `NVMC.CONFIG = Ren` |

## Architecture Diagram

```mermaid
flowchart LR
    Miser["miser (SleepPinPlan, SleepClockPlan, DormantPeripheral, AnalogWakeTrigger)"]
    Hypnos["hypnos (Layer 1 Embassy shim)"]
    Nrf["hypnos-nrf (clocks, gpio, qspi, adc, lpcomp, hfclk, timeslot_flash)"]
    HW["nRF52840 PAC / embassy-nrf 0.11 / nrf-mpsl 0.4"]

    Nrf --> Miser
    Nrf --> Hypnos
    Nrf --> HW
```

## Stateful Flow Lifecycles

| Component | Lifecycle Transitions | Stale / Error / Cancellation Handling |
| --- | --- | --- |
| `enter_system_off_with_plan` | Consume `PreparedShutdown` -> check USB and pins -> private System OFF | Abort on USB or missing hardware wake and latch. No retention. |
| `DormantQspi` ([`src/qspi.rs`](src/qspi.rs)) | Init -> `sleep` (`DPM` + `TASKS_DEACTIVATE` + Errata 122 + `ENABLE = 0`) -> `wake` (`ENABLE = 1` + `0xAB`) -> drop (`WAKE_ON_DROP = true`) | Inner `Qspi::drop` always sees an awake peripheral |
| `TimeslotFlash::do_op` ([`src/timeslot_flash.rs`](src/timeslot_flash.rs)) | `Idle` -> `SessionOpen` -> `Active` -> `SIGNAL_START` -> `SESSION_CLOSED` | `OnDrop` closes abandoned sessions; `op.perform` runs outside `PRIMASK`; `NVMC.CONFIG = Ren` restored unconditionally |
| `SharedHfclk` ([`src/hfclk.rs`](src/hfclk.rs)) | `None` -> `acquire()` -> `Some((Hfclk, n))` -> final `HfclkLease::drop` -> `None` | Cancelled startup drops local `Hfclk` guard before incrementing count |

## Invariants & Verification Evidence

| Invariant | Enforcement Mechanism | Evidence | Gaps |
| --- | --- | --- | --- |
| Bare-metal cross-compile cleanly with and without `mpsl` | Standalone `Cargo.toml` pinned to `embassy-nrf 0.11`, `nrf-mpsl =0.4.0` | `cargo check --manifest-path crates/hypnos-nrf/Cargo.toml --target thumbv7em-none-eabihf --features nrf52840` and `--features nrf52840,mpsl` | No host unit tests (bare-metal target crate); `SharedHfclk` covered via `rodie/devices/od-nrf/test_hfclk.rs` |
| `NVMC.CONFIG` restored to `Ren` & `IrqFreeRawMutex` never held across `FlashOp::perform` | Structural separation in [`src/timeslot_flash.rs`](src/timeslot_flash.rs) | Audited via code + downstream hardware testing in `rodie` | Hardware-only silicon validation |
| `DormantQspi` / `DormantSaadc` / `DividerEnableGuard` sleep and disable dividers on drop/cancel | `miser::dormant::DormantPeripheral`, RAII `DividerEnableGuard`, `can_enter_deep_sleep_for_max_pin(47)`, bounded `READY_POLL_LIMIT` | Type system + `miser` Kani proofs + `rodie` hardware runs | Raw-pin helpers (`gpio::drive_pin_level`, `disconnect_unused_gpio_buffers`, `qspi_flash_deep_power_down`) bypass `Peri<'d, Pin>` via PAC writes (caller must enforce pin ownership); `QspiDormancy::wake` busy-waits `> 30 µs` synchronously |
