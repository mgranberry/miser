# `hypnos-esp` Crate Architecture & Ownership Registry

Layer 2 Espressif `ESP32-C3` `#![no_std]` HAL / PAC / `RTC_FAST` / `TIMG0` / PLL crate over [`miser`](../miser/ARCHITECTURE.md) and [`hypnos`](../hypnos/ARCHITECTURE.md).

Follows the [workspace guardrails](../../AGENTS.md) and [crate guardrails](AGENTS.md).

**Single source of truth** — Hardware-agnostic retention framing, clock planning, sleep pin plans, and idle-audit flags originate in [`miser`](../miser/ARCHITECTURE.md); `hypnos-esp` owns only `ESP32-C3` register sequences, `RTC_FAST` volatile reads/writes, `TIMG0` `XTAL32K` probing, PLL divider scaling, and `esp-rtos` light/deep sleep wiring.

## Ownership & Responsibility Registry

| Responsibility / Resource | Authoritative Module & Symbol | Owned State | Writers | Callers / Readers / External Effects |
| --- | --- | --- | --- | --- |
| Crate root & re-exports | [`src/lib.rs`](src/lib.rs) | Stateless module root | None | Re-exports `miser`, `hypnos`, and exposes `adc`, `clocks`, `retention`, `sleep`, `tsens` |
| `RTC_FAST` volatile word adapter | [`src/retention.rs`](src/retention.rs) (`EspRtcFastWords`) | Raw `*mut u32` pointer to `[u32; TOTAL]` | `write_word` (volatile) | Implements `miser::retention::RtcWordStorage<TOTAL>` without forming Rust references to `static mut` |
| Clock config, `TIMG0` `XTAL32K` probe & PLL divider scaling | [`src/clocks.rs`](src/clocks.rs) (`verify_xtal32k_oscillating`, `low_power_clock_config*`, `detect_clock_tree_xtal32k*`, `set_awake_cpu_fast`, `set_awake_cpu_speed`, `init_low_power`) | Stateless `ClockTree`, `LPWR`, `TIMG0`, `SYSTEM` helpers | Boot & active clock-tier callers | Switches CPU between `80 MHz` and `160 MHz` while keeping 480 MHz PLL + 80 MHz APB live; falls back to `RcSlow` if `XTAL32K` fails |
| `UsbWakeLock`, `esp-rtos` auto light sleep, pad-hold, latch, charger, idle audit & deep sleep | [`src/sleep.rs`](src/sleep.rs) (`ESP32C3_MAX_PIN`, `to_esp_pull`, `CPU_RETENTION`, `UsbWakeLock`, `start_rtos_with_auto_light_sleep`, `set_pin_pad_hold`, `set_pin_input_enable`, `detach_pin_to_gpio_output`, `drive_pin_level`, `release_sleep_hold_pins`, `apply_sleep_hold_pins`, `release_power_latch`, `apply_charger_enable`, `read_charge_state`, `audit_idle_peripherals`, `hold_power_latch`, `park_pin_*`, `power_off_latch`, `enter_timed_deep_sleep`, `reboot`, `set_power_pin`, `pulse_dff_latch`) | Reclaimed `CPU_RETENTION: CpuRetentionStorage` (`feature = "rtos"`), `UsbWakeLock` (`Option<WakeLock>`) | `sync`, `start_rtos_with_auto_light_sleep`, sleep/shutdown paths | Executes `miser::sleep_plan::SleepPinPlan`, keeps `RTC_FAST` powered across timed deep sleep, and returns `miser::dormant::IdleAuditReport` |
| `WakeLock`-guarded SAR ADC averaging & ladder fast path | [`src/adc.rs`](src/adc.rs) (`ADC_AVG_SAMPLES`, `read_averaged*`, `read_ladder_async`) | Stateless (temporary `WakeLock` on async path) | Boot & monitor tasks | Keeps SAR powered across async conversion; fast-paths idle resistor ladder to 1 sample |
| Internal temperature sensor reader | [`src/tsens.rs`](src/tsens.rs) (`read_half_c`) | Stateless | Monitor task | Returns rounded `0.5 °C` `i16` |

## Architecture Diagram

```mermaid
flowchart LR
    Miser["miser (RtcWordStorage, SleepPinPlan, SleepClockPlan, CpuClockProfile, IdleAuditReport)"]
    Hypnos["hypnos (Layer 1 Embassy shim)"]
    Esp["hypnos-esp (retention, clocks, sleep, adc, tsens)"]
    HW["ESP32-C3 PAC / esp-hal 1.3 / esp-rtos 0.5 / esp-rom-sys"]

    Esp --> Miser
    Esp --> Hypnos
    Esp --> HW
```

## Stateful Flow Lifecycles

| Component | Lifecycle Transitions | Stale / Error / Cancellation Handling |
| --- | --- | --- |
| `CPU_RETENTION` ([`src/sleep.rs`](src/sleep.rs)) | Zeroed in reclaimed RAM -> taken once by `start_rtos_with_auto_light_sleep` | Falls back to `cpu_pd = false` if `enable_cpu_powerdown` returns `Err` |
| `UsbWakeLock` ([`src/sleep.rs`](src/sleep.rs)) | `None` -> `sync(true)` (`Some(WakeLock)`) -> `sync(false)` (`None`) | Dropping `UsbWakeLock` releases the `WakeLock` automatically |
| `enter_timed_deep_sleep` ([`src/sleep.rs`](src/sleep.rs)) | Park rail/holds/latch/wake -> optional deadline -> `rtc_fastmem_pd_en(false)` -> `sleep_deep` (`-> !`) | Consumes `DeepSleep` before `LPWR::steal()` so no concurrent `LowPower` user exists |

## Invariants & Verification Evidence

| Invariant | Enforcement Mechanism | Evidence | Gaps |
| --- | --- | --- | --- |
| Bare-metal cross-compile across `esp32c3`, `esp32c3,rtos`, and `esp32c3,rtos,xtal32k` | Standalone `Cargo.toml` pinned to `esp-hal =1.3.0`, `esp-rtos =0.5.0`, `esp-rom-sys =0.1.6` | `cargo +nightly check --target riscv32imc-unknown-none-elf -Z build-std=core,alloc` | Register code in `clocks.rs` and `sleep.rs` hardcodes `ESP32-C3` (`SYSTEM.cpu_per_conf`, 40 MHz `TIMG0` bounds, `ESP32C3_MAX_PIN = 21`, `FUNC_OUT_SEL = 0x80`); `ESP32-S3`/`C6`/`C2`/`H2` require per-chip `cfg` branches |
| `EspRtcFastWords` & `DividerEnableGuard` safety | `read_volatile` / `write_volatile` with `index < TOTAL`; RAII `DividerEnableGuard` on async switched-divider sampling | Code inspection + `miser` torn-write Kani proof | Raw-pin helpers (`drive_pin_level`, `set_pin_pad_hold`, `detach_pin_to_gpio_output`) bypass `esp-hal` pin tokens via PAC writes |
| `LPWR::steal()` does not alias active `LowPower` users | `DeepSleep` consumed right before `sleep_deep` (`-> !`) | Code inspection | No compile-time guarantee against external `LPWR` handles |
