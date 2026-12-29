# `hypnos-esp` Crate Architecture & Ownership Registry

Layer 2 Espressif `ESP32-C3` `#![no_std]` HAL / PAC / `RTC_FAST` / `TIMG0` / PLL crate over [`miser`](../miser/ARCHITECTURE.md) and [`hypnos`](../hypnos/ARCHITECTURE.md).

Follows the [workspace guardrails](../../AGENTS.md) and [crate guardrails](AGENTS.md).

**Single source of truth** — Hardware-agnostic retention framing, clock planning, sleep pin plans, and idle-audit flags originate in [`miser`](../miser/ARCHITECTURE.md); `hypnos-esp` owns only `ESP32-C3` register sequences, `RTC_FAST` volatile reads/writes, `TIMG0` `XTAL32K` probing, PLL divider scaling, and `esp-rtos` light/deep sleep wiring.

## Ownership & Responsibility Registry

| Responsibility / Resource | Authoritative Module & Symbol | Owned State | Writers | Callers / Readers / External Effects |
| --- | --- | --- | --- | --- |
| Crate root & re-exports | [`src/lib.rs`](src/lib.rs) | Stateless module root | None | Re-exports `miser`, `hypnos`, and exposes `adc`, `clocks`, `retention`, `sleep`, `tsens` |
| `RTC_FAST` volatile word adapter | [`src/retention.rs`](src/retention.rs) (`EspRtcFastWords`) | Raw `*mut u32` pointer to `[u32; TOTAL]` | `write_word` (volatile) | Implements `miser::retention::RtcWordBank` and `miser::retention::RtcWordStorage<TOTAL>` without forming Rust references to `static mut` |
| Clock config, `TIMG0` `XTAL32K` probe & PLL divider scaling | [`src/clocks.rs`](src/clocks.rs) (`verify_xtal32k_oscillating`, `low_power_clock_config*`, `detect_clock_tree_xtal32k*`, `set_awake_cpu_fast`, `set_awake_cpu_speed`, `init_low_power`) | Stateless `ClockTree`, `LPWR`, `TIMG0`, `SYSTEM` helpers | Boot & active clock-tier callers | Switches CPU between `80 MHz` and `160 MHz` (`esp32c3`) / `240 MHz` (`esp32s3`) while keeping 480 MHz PLL + 80 MHz APB live; falls back to `RcSlow` if `XTAL32K` fails |
| `UsbWakeLock`, `esp-rtos` auto light sleep, pad-hold, latch, charger, idle audit & fail-closed timed deep sleep | [`src/sleep.rs`](src/sleep.rs) (`ESP32C3_MAX_PIN`, `ESP32C3_MAX_DEEP_SLEEP_WAKE_PIN`, `ESP32S3_MAX_PIN`, `ESP32S3_MAX_RTC_GPIO_PIN`, `ESP_MAX_PIN`, `ESP_MAX_RTC_GPIO_PIN`, `EspDeepSleepError`, `to_esp_pull`, `CPU_RETENTION`, `UsbWakeLock`, `start_rtos_with_auto_light_sleep`, `set_pin_pad_hold`, `set_pin_input_enable`, `detach_pin_to_gpio_output`, `drive_pin_level`, `release_sleep_hold_pins`, `apply_sleep_hold_pins`, `release_power_latch`, `apply_charger_enable`, `read_charge_state`, `audit_idle_peripherals`, `hold_power_latch`, `park_pin_*`, `power_off_latch`, `enter_timed_deep_sleep`, `reboot`, `set_power_pin`, `pulse_dff_latch`) | Reclaimed `CPU_RETENTION: CpuRetentionStorage` (`feature = "rtos"`), `UsbWakeLock` (`Option<WakeLock>`) | `sync`, `start_rtos_with_auto_light_sleep`, sleep/shutdown paths | Executes `miser::sleep_plan::SleepPinPlan`, supports `esp32c3` (`0..=21`, LP wake `0..=5`) and `esp32s3` (`0..=48`, RTC `0..=21`), consumes [`PreparedSleep`](../../HANDOFF.md) with its bound timer and pin plan, arms/validates `wake_btn` LP wakeup before mutating holds and fails closed with `Err(EspDeepSleepError::UnwakeableDeepSleep)` if neither timer nor `wake_btn` is armed, and keeps `RTC_FAST` powered |
| `WakeLock`-guarded SAR ADC averaging & ladder fast path | [`src/adc.rs`](src/adc.rs) (`ADC_AVG_SAMPLES`, `read_averaged*`, `read_ladder_async`) | Stateless (temporary `WakeLock` on async path) | Boot & monitor tasks | Keeps SAR powered across async conversion; fast-paths idle resistor ladder to 1 sample |
| Internal temperature sensor reader | [`src/tsens.rs`](src/tsens.rs) (`read_half_c`, `read_half_c_with_range`) | Stateless | Monitor task | Direct PAC raw sample + eFuse calibration in 32-bit fixed-point (`0.5 °C` `i16`), zero soft-float / 64-bit div |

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
| `power_off_latch` | Consume `PreparedShutdown` -> release latch | Missing latch aborts before pin changes. All owners must permit complete loss. |
| `enter_timed_deep_sleep` ([`src/sleep.rs`](src/sleep.rs)) | Preflight wake -> publish HOF1 -> park rail/holds/latch -> optional deadline -> `rtc_fastmem_pd_en(false)` -> `sleep_deep` (`-> !`) | Consumes `DeepSleep` before `LPWR::steal()` so no concurrent `LowPower` user exists |

## Invariants & Verification Evidence

| Invariant | Enforcement Mechanism | Evidence | Gaps |
| --- | --- | --- | --- |
| Bare-metal cross-compile across `esp32c3`, `esp32c3,rtos`, `esp32c3,rtos,xtal32k`, plus `esp32s3` cfg paths | Standalone `Cargo.toml` pinned to `esp-hal =1.3.0`, `esp-rtos =0.5.0`, `esp-rom-sys =0.1.6` | `cargo +nightly check --target riscv32imc-unknown-none-elf -Z build-std=core,alloc` | `esp32s3` feature has **not** been compiled (`xtensa-esp32s3-none-elf` toolchain is not installed on this host; CI/Xtensa cross-compile pending) |
| `EspRtcFastWords` & `DividerEnableGuard` safety | `read_volatile` / `write_volatile` with `index < TOTAL`; RAII `DividerEnableGuard` on async switched-divider sampling | Code inspection + `miser` torn-write Kani proof | Raw-pin helpers (`drive_pin_level`, `set_pin_pad_hold`, `detach_pin_to_gpio_output`) bypass `esp-hal` pin tokens via PAC writes |
| `LPWR::steal()` does not alias active `LowPower` users | `DeepSleep` consumed right before `sleep_deep` (`-> !`) | Code inspection | No compile-time guarantee against external `LPWR` handles |
