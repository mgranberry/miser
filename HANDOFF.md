# Sleep and recovery contract

Use one private, fixed tuple of 1–16 `miser::handoff::SleepObligation` owners per device. Each supplies one uniquely tagged `RtcStorable` record. Keep it in its final storage. An absent optional value still needs a record encoding absence. The tuple defines the mandatory set, so review every new volatile field for sleep and loss behavior. The library cannot detect omitted owners or activity outside that device.

## Boot

1. Probe the current clock plan and establish the actual reset cause. Pass `Boot::DeepSleep(Clock::Unknown)` when the hardware woke from retained sleep but clock continuity is uncertain. Use `Boot::Reset` for all other resets. Never substitute the requested timer duration for measured time.
2. Call `Ready::boot` with the exclusive mutable sleep lock, tuple and an exclusive dedicated `RtcWordBank`. It consumes the publication word before callbacks and validates the entire layout, generation, checksums and payloads. A bad or absent checkpoint sends every owner through `Recovery::Lost`. A failed invalidation blocks boot. No prior generation is consulted.
3. Each owner must replace volatile state, including on repeated recovery. `Retained` with no elapsed evidence preserves the record. Rebase time at actual wake without granting unmeasured credit. Clock samples must use the same continuous epoch and a conservative millisecond scale. The board must handle oscillator uncertainty and invalidate the epoch on reset, rollover or clock changes. Matching epochs and nondecreasing samples allow a checked difference. A clock plan or calibration alone cannot establish continuity.
4. Return an error if safe recovery is impossible. No `Ready` is issued after an error. Earlier callbacks may have run. Keep the raw tuple private, quarantine partial state and retry through loss recovery. Defer externally visible effects until successful boot.
5. Use `let awake = ready.awake()`. Pass `&awake.access` to each Hypnos runner method that executes work. The mandatory future can borrow `awake.owners`. End the borrow before preparing sleep. Use `awake.access.lock()` for all cooperating guards. Both preparation methods check the lock bound at boot.

## Sleep

Quiesce all writers including interrupts, DMA and interior-mutable aliases. Obtain a fresh hardware idle audit. Pass the actual pin plan, wake context, audit report, optional nonzero timer delay and conservative clock sample to `Ready::prepare`. Each owner must refuse its checkpoint while it has undischarged transient work. Keep snapshot and validation methods deterministic and side-effect free. The exclusive borrow covers the owners, bank, lock and plan through abort or terminal entry.

Pass the preparation to `DeepSleepExecutor` or `hypnos_esp::sleep::enter_timed_deep_sleep`. The executor must abort on refusal before publication. Only call `PreparedSleep::enter` with an immediate nonreturning hardware transition after completing all fallible checks. No application work or unwind may follow publication. The ESP path checks actual wake arming and keeps RTC fast memory powered. Validate timer range against the board's hardware. A failed admission leaves live state available for retry. Partial staging is unpublished.

For Nordic System OFF and ESP latch power-off use `prepare_shutdown`. These paths can destroy the bank. Every owner must explicitly consent through `allow_shutdown` after checking quiescence and durable recovery. The default denies loss. A zero-length bank supports this mode and loss recovery. Use warm sleep whenever retention is mandatory and unavailable.

Host simulators can enable Miser's `power-model` feature and consume `Ready` with `simulate_sleep`. Success publishes the same image and requires boot. On failure the error carries the original session for retry.

## Bank layout and trust boundary

Reserve **8 + sum(3 + payload words)** 32-bit words. The HOF1 prefix contains publication magic, wrapping generation, total words, clock presence, epoch, low/high millisecond halves and CRC-16/CCITT-FALSE. Each slot contains a generation stamp followed by the existing tag/version header, payload and checksum. The manifest covers all words except publication and its own CRC. Publish last and invalidate first. Increment a record version whenever its semantics change. An incompatible image causes loss recovery.

Implement `RtcStorable::validate_words` for large records using the decoder's semantic checks. The default decodes by value. In `recover`, read `Record::word` into the final destination. Reserve `decode` for small records. Verify target stack and retention budgets for the concrete schema.

The bank must support ordered, durable, exclusive word access with correct fences and stable reads. Generation stamps detect mixed checkpoints. They are wrapping consistency markers. CRC and stamps cannot authenticate data, detect arbitrary whole-bank rollback or replace durable monotonic storage. Protect security-critical state separately. Use a fail-closed policy whenever evidence is lost.

## Evidence

The [host tests](crates/miser/src/handoff/tests.rs) include all write prefixes and single-bit corruptions of a two-record bank, failed consumption, blocked recovery, simulator retry, streaming restore and clock policy. The [Kani harnesses](crates/miser/src/handoff/proofs.rs) cover continuity, capacity, generation, one-shot recovery, idle audit and shutdown. Alloy checks group completeness with mixed and missing generation mutants. Board reset-cause decoding, physical power interruption, RTC drift bounds and application-specific loss policies require downstream validation.
