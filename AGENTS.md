# `miser` Workspace — Engineering & Formal Verification Guardrails (`AGENTS.md`)

> **Cardinal Integrity Rule:** Never weaken, skip, `#[ignore]`, loosen assertions in, or delete any Kani proof harness, `compile_fail` doctest, unit test, or clippy check to make a build pass. Fix the underlying defect across all affected layers.

4-crate layered power-hygiene workspace shared across `rodie` (`od-device`, `od-nrf`, `od-esp32`) and `lora-mesh` (`meshanthrope-device`, `mesh-sim`):

| Layer | Crate | Safety Boundary | Role |
| --- | --- | --- | --- |
| **Layer 0** | [`crates/miser`](crates/miser/AGENTS.md) | `#![no_std]`, zero heap, `#![forbid(unsafe_code)]`, **empty `[dependencies]`** | Pure power-hygiene, sleep-plan, dormancy, wake-packing, RTC retention, RC drift & NOR state machines |
| **Layer 1** | [`crates/hypnos`](crates/hypnos/AGENTS.md) | `#![no_std]`, zero heap, `#![forbid(unsafe_code)]`, chip-agnostic | Embassy async runner, `SharedClaimWindow`, platform traits & `embedded-storage(-async)` adapters |
| **Layer 2** | [`crates/hypnos-nrf`](crates/hypnos-nrf/AGENTS.md) | `#![no_std]`, targeted `// SAFETY:` `unsafe` only for PAC/errata/NVMC/MPSL | Nordic `nRF52840` clocks, GPIO/System OFF, dormant QSPI/SAADC, `LPCOMP`, `SharedHfclk`, `TimeslotFlash` |
| **Layer 2** | [`crates/hypnos-esp`](crates/hypnos-esp/AGENTS.md) | `#![no_std]`, targeted `// SAFETY:` `unsafe` only for `RTC_FAST`/PAC/`LPWR::steal` | Espressif `ESP32-C3` `RTC_FAST`, `TIMG0` `XTAL32K` probe, PLL 80/160 MHz scaling, auto light-sleep, pad-hold, ADC, TSENS |

## 1. Non-Negotiable Workspace Invariants
1. **Strict Layer Purity:** `crates/miser` `[dependencies]` MUST remain empty; `crates/miser` and `crates/hypnos` MUST keep `#![forbid(unsafe_code)]`.
2. **Mechanically Enforced Fixed-Point / No-FP & 32-Bit-Default Policy:** All four crates (`miser`, `hypnos`, `hypnos-nrf`, `hypnos-esp`) are strictly fixed-point / integer-only (`clippy::float_arithmetic = "deny"` in every `Cargo.toml`, plus a mechanical non-comment `f32`/`f64`/float-literal gate in [`tools/check_architecture_docs.py`](tools/check_architecture_docs.py)). Treat **32-bit (`u32`/`i32`) as the default integer width** (and `u16`/`u8` wherever the domain range fits, optimizing for Thumb / Cortex-M and RV32IMC targets); reserve `u64` strictly for absolute multi-year monotonic timestamps (`now_ms`, `at_ms`, `until_ms`, `last_tx_end_ms`, `last_sample_ms`, microsecond guard timestamps) and packed bitfields/accumulators that genuinely require 64 bits. Avoid 64-bit software division (`__aeabi_u?ldivmod` / `__udivdi3`) on 32-bit targets.
3. **Protocol Neutrality:** Keep e-paper Flex bytecodes, LoRa mesh headers, and BLE GATT UUIDs out of all four crates. Parameterize magic headers via `const` generics where downstream ecosystems preserve existing layouts.
4. **Bare-Metal Crate Exclusion:** `crates/hypnos-nrf` and `crates/hypnos-esp` stay in `[workspace] exclude` in root [`Cargo.toml`](Cargo.toml) so host `cargo test --workspace` / `cargo clippy --workspace` never break on target-specific PAC crates. Verify both via explicit `--manifest-path` + `--target` builds.

## 2. Anti-Apotheosis & Self-Maintaining `ARCHITECTURE.md` Registry
1. **One Thing · One Place · One Way:** Each module and struct owns **one** clear domain responsibility — no `Coordinator`/`Manager`/`Utils` grab-bags.
2. **Anti-Pyramid / Readability & Maintainability:** Prefer flat `let ... else` / `?` early-return guard clauses (`<= 3` nesting levels, `<= 60–80` line handlers); model multi-branch FSMs as exhaustive `match (state, event)` over explicit enums instead of `bool` flag soup; lay out actions vertically with narrow borrows (extract cohesive helpers for distinct phases); move large inline `#[cfg(test)]` / `#[cfg(kani)]` tails into sibling `tests.rs` / `kani_proofs.rs` files when a module grows.
3. **Self-Maintaining Protocol:**
   - **Before editing** any crate, read its `AGENTS.md` and `ARCHITECTURE.md`.
   - **In the same change** that adds/renames/deletes a module, shifts a transition, alters retention/flash layouts, or changes a proof, update both the crate's `ARCHITECTURE.md` and root [`ARCHITECTURE.md`](ARCHITECTURE.md).
   - **Mechanical Drift Gate:** Run `python3 tools/check_architecture_docs.py` on every change.

## 3. Primitive Selection Table (Use This / Never Write That)

| Need | Use This (`miser` / `hypnos` API) | Never Write That |
| --- | --- | --- |
| Mandatory volatile deadline (flush, ACK, DTN, regulatory retry) | `miser::timer::DeadlineSlot<K>` (`new()`, `arm_hold`, `arm_earlier_hold`, `poll_retry`, `take_due`; `DeadlineSlot<()>` adds `*_at`) | Raw `(Option<Key>, Option<u64>)` or unsubmitted `record_deadline` |
| Discardable periodic wake opportunity (expires quietly if missed) | `DeadlineSlot::arm_opportunity` / `arm_opportunity_at` (`SleepHold::Discardable` once armed) | Manual `bool` retry flag or `HoldWarmSram` on periodic slots |
| Timed hardware/radio/rail lease with fallible close/reap | `miser::lease::WindowLease<K, L>` (`idle()`, `open_until(until_ms, key, push_timer, open)` returning `Result<L, (ArmedTimerGuard<K>, E)>`, `close_if_due`, `poll_reap`, `force_close`) | Bare `Option<L>` (`*slot = None`), manual close-timer tracking |
| Non-timed linear hardware/token slot (bans bare `*slot = None`) | `miser::lease::LeaseSlot<L>` (`empty()`, `install_empty`, `take_for_reap`, `replace_after_reap`) | `Option<Token>` silently dropped on overwrite |
| Level-synced idempotent sleep lock (e.g. USB VBUS, BLE link) | `miser::sleep_lock::LatchedSleepLock` (`.sync(active: bool)`) + `SleepLock::can_light_sleep()` / `can_deep_sleep()` | Hand-rolled `Option<SleepGuard>` + `if active && lock.is_none()` |
| Fixed-capacity table with priority quota & active-peer immunity | `miser::table::BoundedTable<T, N, RESERVED_HIGH>` (`TableEntry`, `UpsertOutcome::{Inserted { idx }, Refreshed { idx }, Evicted { idx, victim }}`, `Err(TableFull)`) | Hand-rolled `[Option<T>; N]` scan / ad-hoc eviction loops |
| Fixed-capacity FIFO dedup set | `miser::table::BoundedSet<Id, N>` (`insert`, `contains`, `remove`, `clear`) | Duplicated ring-buffer dedup arrays |
| Structural sleep-hold folding across volatile owners | `miser::handoff::{SleepHold, VolatileState, Ready, SleepObligation}` (`miser::retention::RtcStorable`, `miser::sleep_plan::{SleepPinPlan, PowerLatchMode}`, `miser::dormant::IdleAuditReport::default()`) | Ad-hoc `is_busy()` booleans or central `SleepCoordinator` |
| BLE/panel forced-awake SAR ADC scavenging & quiet OCV sampling | `miser::scavenge::ScavengeSession` (`AdcGuard`, decoupled under-load `DividerGuard`, quiet-window `OcvGuard`, `sync_external_load`) + `hypnos::runner::{scavenge_while_awake, run_adc_guarded, run_divider_adc_guarded, run_battery_ocv_guarded, wait_for_wake_or_opportunity}` | 900-line board monitor loops duplicating `WakeScheduler`, `BatterySamplerPolicy`, `NoLightSleep` ADC locks, or divider guards |

## 4. Type-System Fences & Formal Verification (`rust-formal-verification`)
Read [`.agents/skills/rust-formal-verification/SKILL.md`](.agents/skills/rust-formal-verification/SKILL.md) whenever writing, debugging, or reviewing proofs or RAII capability tokens:
1. **`#[must_use]` Move-Only Guards (`!Clone`, `!Copy`):** Pair every compile-time invariant with both a `compile_fail` doctest (using `fn require_clone<T: Clone>(_: T) {}` on `Deref` wrappers) and a compiling twin (`cargo test --workspace --doc`).
2. **Bounded CBMC (`cargo kani`) Proofs (`~1 s` target, `< 30 s` hard ceiling):** Run `cargo kani -Z unstable-options -p miser -p hypnos --output-format terse --harness-timeout 30s -j4`. Satisfy 100% of `kani::cover!` witnesses against independent oracles and verify mutant kills.
3. **Quint + Zero-Wildcard ITF Replay + Coverage Gate:** Run `python3 tools/verify_quint.py` (TLC + Apalache `< 30 s`/spec + 100%-action witnesses + scripted mutant kills) and `python3 tools/check_quint_coverage.py` (`>= 90%` line coverage across `timer.rs`, `lease.rs`, `table.rs`, `scavenge.rs`, zero `_ =>` wildcards).
4. **Payload-Before-Header & Fence-Separated Torn-Write Safety:** Preserved identically across `miser::retention`, `miser::storage`, and `hypnos::flash::AsyncPersistentConfigStore`.
