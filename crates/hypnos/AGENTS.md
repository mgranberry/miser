# `hypnos` Crate — Engineering Guardrails (`AGENTS.md`)

Follow the [workspace guardrails](../../AGENTS.md).

## Rules
1. **Layer 1 Purity:** `#![no_std]`, zero heap, `#![forbid(unsafe_code)]`, chip-agnostic (no PAC, no silicon-specific crates).
2. **Reuse Layer 0 SSOT:** Delegate scheduling, sleep locks, claim tokens, and `"MHCF"`/`"MHB1"` slot/boot-streak logic to [`miser`](../miser/ARCHITECTURE.md) rather than duplicating policy.
3. **Anti-Pyramid & Modularity:** Keep async loops and flash/storage handlers flat (`let ... else`, `<= 3` nesting, `<= 60–80` L, narrow borrows) and split large inline `#[cfg(test)]` tails into sibling `tests.rs` files.
4. **Update [`ARCHITECTURE.md`](ARCHITECTURE.md) in the same change** whenever modules or async lifecycles change.
