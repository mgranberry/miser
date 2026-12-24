# `miser` Crate — Engineering & Formal Verification Guardrails (`AGENTS.md`)

Follow the [workspace guardrails](../../AGENTS.md) and [`.agents/skills/rust-formal-verification/SKILL.md`](../../.agents/skills/rust-formal-verification/SKILL.md).

## Non-Negotiable Rules
1. **Zero Dependencies, `#![no_std]`, Zero Heap, `#![forbid(unsafe_code)]`:** `[dependencies]` in [`Cargo.toml`](Cargo.toml) MUST remain empty.
2. **Integer-Only Arithmetic:** All voltage, microsecond headroom, RC ppm/Q19 drift, and flash offset math uses checked/saturating integers (zero `f32`/`f64`).
3. **Move-Only `#[must_use]` Guards (`!Clone`, `!Copy`):** Every lease, borrow, sleep guard, and claim token pairs a `compile_fail` doctest with a compiling twin (`cargo test --doc`).
4. **Update [`ARCHITECTURE.md`](ARCHITECTURE.md) in the same change** whenever modules, transitions, or Kani proofs change.
