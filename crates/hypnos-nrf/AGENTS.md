# `hypnos-nrf` Crate — Engineering Guardrails (`AGENTS.md`)

Follow the [workspace guardrails](../../AGENTS.md).

## Rules
1. **Layer 2 Silicon Scope Only:** Keep e-paper, BLE GATT, and LoRa protocol logic out of `hypnos-nrf`.
2. **Document Every `unsafe`:** Targeted `unsafe` is permitted only for PAC errata registers, NVMC volatile writes, `IrqFreeRawMutex`, and MPSL FFI — every block requires a `// SAFETY:` comment.
3. **Always Dormant at Rest:** Wrap long-lived `Qspi` and `Saadc` peripherals in `miser::dormant::DormantPeripheral`.
4. **Anti-Pyramid & Modularity:** Keep register/errata sequences flat (`let ... else`, `<= 3` nesting, `<= 60–80` L helpers per hardware phase) with minimal `unsafe` scopes.
5. **Update [`ARCHITECTURE.md`](ARCHITECTURE.md) in the same change** whenever modules, errata, or silicon behavior change.
