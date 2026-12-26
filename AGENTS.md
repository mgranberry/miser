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
2. **Integer-Only Policy Math:** All voltage, microsecond headroom, RC ppm/Q19 drift, and flash offset math in Layer 0/1 uses checked/saturating integer arithmetic (zero `f32`/`f64`).
3. **Protocol Neutrality:** Keep e-paper Flex bytecodes, LoRa mesh headers, and BLE GATT UUIDs out of all four crates. Parameterize magic headers via `const` generics where downstream ecosystems preserve existing layouts.
4. **Bare-Metal Crate Exclusion:** `crates/hypnos-nrf` and `crates/hypnos-esp` stay in `[workspace] exclude` in root [`Cargo.toml`](Cargo.toml) so host `cargo test --workspace` / `cargo clippy --workspace` never break on target-specific PAC crates. Verify both via explicit `--manifest-path` + `--target` builds.

## 2. Anti-Apotheosis & Self-Maintaining `ARCHITECTURE.md` Registry
1. **One Thing · One Place · One Way:** Each module and struct owns **one** clear domain responsibility — no `Coordinator`/`Manager`/`Utils` grab-bags.
2. **Anti-Pyramid / Readability & Maintainability:** Prefer flat `let ... else` / `?` early-return guard clauses (`<= 3` nesting levels, `<= 60–80` line handlers); model multi-branch FSMs as exhaustive `match (state, event)` over explicit enums instead of `bool` flag soup; lay out actions vertically with narrow borrows (extract cohesive helpers for distinct phases); move large inline `#[cfg(test)]` / `#[cfg(kani)]` tails into sibling `tests.rs` / `kani_proofs.rs` files when a module grows.
3. **Self-Maintaining Protocol:**
   - **Before editing** any crate, read its `AGENTS.md` and `ARCHITECTURE.md`.
   - **In the same change** that adds/renames/deletes a module, shifts a transition, alters retention/flash layouts, or changes a proof, update both the crate's `ARCHITECTURE.md` and root [`ARCHITECTURE.md`](ARCHITECTURE.md).
   - **Mechanical Drift Gate:** Run `python3 tools/check_architecture_docs.py` on every change.

## 3. Type-System Fences & Formal Verification (`rust-formal-verification`)
Read [`.agents/skills/rust-formal-verification/SKILL.md`](.agents/skills/rust-formal-verification/SKILL.md) whenever writing, debugging, or reviewing proofs or RAII capability tokens:
1. **`#[must_use]` Move-Only Guards (`!Clone`, `!Copy`):** Pair every compile-time invariant with both a `compile_fail` doctest (using `fn require_clone<T: Clone>(_: T) {}` on `Deref` wrappers) and a compiling twin (`cargo test --workspace --doc`).
2. **Bounded CBMC (`cargo kani`) Proofs (`~1 s` target, `< 30 s` hard ceiling):** Run `cargo kani -Z unstable-options -p miser --output-format terse --harness-timeout 30s -j4`. Satisfy 100% of `kani::cover!` witnesses against independent oracles and verify mutant kills.
3. **Payload-Before-Header & Fence-Separated Torn-Write Safety:** Preserved identically across `miser::retention`, `miser::storage`, and `hypnos::flash::AsyncPersistentConfigStore`.
