# `hypnos-esp` Crate — Engineering Guardrails (`AGENTS.md`)

Follow the [workspace guardrails](../../AGENTS.md).

## Rules
1. **Layer 2 Silicon Scope Only:** Keep e-paper, BLE GATT, and LoRa protocol logic out of `hypnos-esp`.
2. **Document Every `unsafe`:** Targeted `unsafe` is permitted only for volatile `RTC_FAST` words, `TIMG0`/`SYSTEM`/`LPWR`/`GPIO`/`IO_MUX` register fields, and `LPWR::steal()` right before `-> !` deep sleep — every block requires a `// SAFETY:` comment.
3. **Anti-Pyramid & Modularity:** Keep clock/sleep/pad-hold sequences flat (`let ... else`, `<= 3` nesting, `<= 60–80` L helpers per hardware phase) with minimal `unsafe` scopes.
4. **Update [`ARCHITECTURE.md`](ARCHITECTURE.md) in the same change** whenever modules, clock sequences, or sleep transitions change.
