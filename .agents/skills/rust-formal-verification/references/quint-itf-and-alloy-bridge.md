# Quint + ITF Conformance Replay, Alloy 6 & Cross-Tool Sync

Single-step Kani proofs excel at bit-precise Rust invariants, but multi-actor protocols, lossy/reordering channels, flash crash-recovery loops, and relational graph policies belong in **Quint** and **Alloy 6** — bridged back to production Rust so specification and implementation cannot drift.

---

## 1. Quint (TLC + Apalache) Specification Discipline

Use [Quint](https://github.com/informalsystems/quint) for stateful multi-step and multi-peer protocols (sliding-window retransmission, cross-transport slot arbitration, 3-sector flash boot-loop rollback, physical claim windows, TDMA/mesh convergence).

1. **Aggregate every invariant into `inv_all`:**
   - Name every state invariant `val inv_<name>: bool = ...` and conjunction-bind all of them in `val inv_all = and { inv_a, inv_b, ... }` so no invariant is ever accidentally omitted from CLI runs.
2. **Use both backends where they shine:**
   - **TLC (`quint verify --backend=tlc`):** Exhaustive finite-state exploration over bounded domains (e.g., 2 peers, generations `1..=3`, queue depth `<= 2`, crash streak `0..=6` — routinely checking `50,000` to `3,000,000` distinct states in `< 30 s`).
   - **Apalache (`quint verify --max-steps=K`):** Symbolic SMT bounded model checking for wider integer/parameter spaces.
   - **Randomized simulator (`quint run --max-samples=5000 --max-steps=25 --seed=42`):** Fast falsification and bulk ITF trace corpus generation.
3. **100%-Action Witnesses & Scripted Negative-Control Mutant Kills:**
   - Write a single continuous `run fullCoverageWitness = init.then(...)` that exercises **100% of declared action tags** (`Act*`) and export it via `quint test --match '^fullCoverageWitness$' --out-itf ...`.
   - **Never chain `.then(badAction.fail()).then(...)` inside a witness run:** In Quint's Rust simulator, `.fail()` leaves primed variables unset for subsequent `.then(...)` steps (`QNT502: Variable ... not set`). Keep `fullCoverageWitness` a single valid execution and isolate negative `.fail()` guard tests into standalone terminal `run` tests.
   - Define `val <ScenarioName>Obs = ...` and use `--observation=<ScenarioName> --backend=tlc` when you also want solver-synthesized traces for rare interleavings.
   - **Scripted automated mutant kills (`>= 2` per `.qnt` spec):** Embed targeted 1-line text mutations directly inside `tools/verify_quint.py` (patching temporary copies in `/tmp` and asserting TLC/Apalache **fails** with an invariant or temporal violation). Automated mutant kills prevent invariants from quietly going vacuous over time.

### Fast Exhaustive TLC & Temporal Liveness Discipline

Poorly factored Quint specs easily explode from `2,000` states (`< 1 s`) to `500,000+` states (timeout) without proving any extra behavior. Apply these four state-space reductions before shrinking domain sizes:

1. **Scope `nondet` inside each `any { { nondet ... }, ... }` arm — never at the top of `action step`:**
   - Hoisting unused `nondet x = oneOf(D)` above `any { ... }` forces TLA+ existential quantification to multiply every unrelated branch by `|D|` (e.g., `144×` redundant evaluations across 4 unused parameters). Bind each `nondet` strictly inside the branch that consumes it.
2. **Canonicalize relative ranks (`1..occupiedCount`) instead of monotonic `nextRank` counters:**
   - Tracking LRU/recency order with a monotonic `nextRank: 0..MAX_RANK` multiplies reachable states by `O(MAX_RANK!)` and breaks long witnesses when `MAX_RANK` overflows. Re-normalizing ranks to `1..occupiedCount` on every touch/insert (`touchSlot` / `rebindOtherRanks`) is 100% order-isomorphic to a monotonic `u32` counter while cutting TLC state space ~50× and permitting arbitrarily long witnesses.
3. **Compute transition oracles inline instead of storing `prevState` snapshots:**
   - Storing a full `var prevTable` state variable squares the reachable state graph. Compute pre-vs-post relational predicates (e.g., `fullUnchanged'`, `victimOptimal'`, `protectedSafe'`, `higherTierSafe'`) inline inside the transition using unprimed pre-state and primed post-state, storing only compact booleans for `inv_*` to assert.
4. **Drop decorative counters & replace `(now, lastEventTime)` pairs with relative countdowns:**
   - Purely decorative telemetry counters (`reads`, `skips`, `samples`) that no invariant reads multiply TLC states by their full Cartesian product (`100×–1000×`) for zero proof value. Remove them (or assert per-step effects via `lastAction`).
   - Replace `(now: 0..T, lastLoadEnd: 0..T)` timestamp pairs with a relative countdown (`droopHoldoffTicks: 0..HOLDOFF`) decremented on tick — cutting state space `O(T²)` while proving holdoff safety over **unbounded time** instead of `now <= MAX_TIME`.
   - For saturating counters (e.g. aging capped at `254`), initialize near the ceiling (`252 -> 253 -> 254 -> 254`) so TLC proves both increment and clamp in `3` states.
5. **Use disjoint unions when one spec verifies two independent structures:**
   - If one module covers two small primitives (e.g., `BoundedTable` + `BoundedSet`), guard table actions with `ring == EMPTY_RING` and ring actions with `table == EMPTY_TABLE` so TLC explores `|S_table| + |S_ring|` rather than the Cartesian product `|S_table| * |S_ring|`.
6. **Keep `action init` self-contained (`QNT409`):**
   - Quint's TLA+ translator rejects any helper action called by both `action init` and `action step` (`Error [QNT409]`). Always write `action init` with direct primed assignments (`x' = ...`).
7. **Prevent spurious TLC temporal liveness counterexamples:**
   - When checking temporal fairness (`fairHoldResolution`, `fairReapResolution`, `fairRetryDrain`), TLC will legitimately find counterexamples where (a) a caller infinitely overwrites a `Retry` slot with fresh failed requests (`Armed <-> Retry` forever), or (b) the trace stutters on `lastAction == ActTick` without ever leaving it. Add explicit caller-quiescence preconditions and enter-and-leave action fairness so temporal specs test genuine progress rather than adversarial input floods.

---

## 2. Strict, Zero-Wildcard Rust ITF Trace Replay

A `.qnt` model proves the *design*; **Informal Trace Format (ITF)** replay proves the **shipped Rust structs** conform step-for-step to that design.

### Core Rules for `tests/*_quint_itf_replay.rs`
1. **Drive the real production types** (e.g., `SharedDevice`, `PersistentConfigStore` over a fault-injecting `CrashableNorFlash`, `PipeSender` + `PipeReceiver`, `ConnectionSecurity`) — never a test re-implementation.
2. **Validate the ITF `vars` header explicitly:** Assert the exact set of state variable names in `#meta` / `vars` against `EXPECTED_QUINT_VARS` so adding a variable in `.qnt` without checking it in Rust fails immediately.
3. **Zero `_ =>` wildcards on action tags or protocol enums:** Match every action string (`lastAction` / `event`) exhaustively and `panic!("unhandled Quint action: {other}")` on unknown tags so new Quint transitions cannot silently become no-ops in Rust replay.
4. **Assert state equivalence & emitted effects after EVERY step (with `ExpectStep` drop-bomb):**
   - Report `(trace_id, seed, step_index, action, expected, actual)` on mismatch.
   - Wrap per-step effect expectations in a step-scoped `ExpectStep` guard (with a `Drop` assertion) so forgetting to verify emitted timers/frames/callbacks in a new match arm panics immediately.
5. **Zero-Dependency ITF Reader for `#![no_std]` Core Crates:**
   - When a core crate must maintain empty `[dependencies]` (and avoid heavy `[dev-dependencies]` bloat), parse `#bigint` and tagged-union ITF JSON with a tiny ~90-line zero-dep reader in `tests/common/itf.rs` instead of pulling in `serde_json`.
6. **Ratchet Production Code Coverage With `cargo llvm-cov --tests -- '*itf*'`:**
   - Passing a narrow ITF witness does not prove the spec exercises error, rollback, or backpressure branches of the Rust code. Run `cargo llvm-cov -p <crate> --tests -- '*itf*' --json --output-path /tmp/itf_cov.json` and enforce a `>= 90%` line-coverage ratchet across every Quint-modeled module.
7. **Checked-In Witnesses + SHA-256 Trace Caching for Offline-Safe `cargo test`:**
   - Check deterministic 100%-action `.itf.json` witnesses into `formal/quint/traces/` (and verify their freshness + 100% action-tag coverage in `verify_quint.py`) so `cargo test` works offline with zero Node/JVM requirement.
   - For randomized bulk trace corpora, hash the `.qnt` source with SHA-256 and cache generated `.itf.json` traces under `target/<spec>-itf/<sha256>/`, preferring a local `quint` binary on `PATH` and failing hard when `REQUIRE_QUINT=1` is set in CI.

---

## 3. Alloy 6 (`6.2.0+`) Relational & Scaled-Integer Proofs

Use [Alloy 6](https://alloytools.org/) for structural, topological, and tabular policy invariants:
- Routing / forwarding loop-freedom and DAG acyclicity
- RF ↔ broker split-horizon and cryptographic scope isolation (proving an untrusted repeater cannot observe or forge inner scoped records)
- Regulatory RF / ACL / permission matrices (e.g., EU868 sub-bands, US915 FHSS 400 ms dwell vs. 500 kHz DTS)

### Critical Alloy Guardrails
1. **Pre-scale integer units to prevent silent `Int` bitwidth wraparound:**
   - Alloy integers use fixed small bitwidths (e.g., `for 6 but 11 Int` gives `-1024..1023`). Document the exact unit scaling at the top of the `.als` file (e.g., bandwidth in `10 kHz` units, time-on-air in `10 ms` units) and verify the maximum intermediate product fits strictly inside `2^(bw-1) - 1`!
2. **Pair EVERY `check` (`UNSAT`) with a `run` witness (`SAT`):**
   - Contradictory `fact` blocks make every `check` pass `UNSAT` vacuously! For every safety assertion (`check RejectedKeepsWork`), require a corresponding `run RejectWitness` command and mechanically verify in CI that every `check` is `UNSAT` **and** every `run` is `SAT`.

---

## 4. Automated Cross-Tool Formal Sync Gate (`verify_formal_sync.py` / `xtask`)

Whenever constants, enums, or state machines appear in more than one tool (Rust ↔ Kani ↔ Quint ↔ Alloy), add a lightweight deterministic sync script in CI / pre-push that mechanically verifies:

1. **Constant parity:** Regex/AST-extract protocol limits, thresholds, and timeouts from Rust source and assert exact equality with Quint `pure val` constants and (pre-scaled) Alloy `fact` constants.
2. **Enum variant parity:** Every protocol phase, role, power state, or error tag matches 1-for-1 across Rust and Quint/Alloy.
3. **Kani harness floor & budget gate:** Total `#[kani::proof]` count `>= EXPECTED_FLOOR` (so harnesses aren't silently deleted or `#[cfg]`-orphaned), every harness finishes `< 30 s` at `-j4`, and 0 `kani::cover!` properties fail.
4. **Quint `inv_all`, 100%-action witness & mutant-kill gate:** Every `val inv_*` in every `.qnt` file appears inside `inv_all`, every declared `Act*` tag appears in the checked-in `.itf.json` witness, TLC + Apalache (`< 30 s`/spec) pass with `0` violations, and all scripted negative-control mutants (`>= 2`/spec) fail as expected.
5. **Zero-wildcard ITF replay & `llvm-cov` coverage ratchet:** Scans `*_itf_*.rs` test adapters to reject `_ => {}` catch-all arms on action dispatchers and enforces `cargo llvm-cov --tests -- '*itf*'` line coverage on Quint-modeled modules.
