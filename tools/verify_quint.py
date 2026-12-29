#!/usr/bin/env python3
"""Quint (TLC + Apalache), ITF witness completeness, and negative-mutant gate for `miser` (HYP-10)."""

from __future__ import annotations

import argparse
import json
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys
import tempfile
import time

ROOT = Path(__file__).resolve().parent.parent
QUINT_DIR = ROOT / "formal" / "quint"
TRACES_DIR = QUINT_DIR / "traces"
APALACHE_CFG = QUINT_DIR / "apalache-ci.json"

# (module_name, action_enum_name, temporal_prop_or_none, apalache_max_steps)
SPECS: tuple[tuple[str, str, str | None, int], ...] = (
    ("deadline_slot", "DeadlineAction", "fairHoldResolution", 8),
    ("window_lease", "WindowAction", "fairReapResolution", 8),
    ("bounded_table", "TableAction", None, 7),
    ("volatile_sleep_poll", "SleepAction", "fairRetryDrain", 8),
    ("hypnos_ble_adc_scavenging", "ScavengeAction", "fairAdcGuardRelease", 8),
    ("clock_tier_rendezvous", "RendezvousAction", "fairRecovery", 4),
)

# (mutant_label, module_name, check_name, is_temporal, old_snippet, new_snippet)
NEGATIVE_MUTANTS: tuple[tuple[str, str, str, bool, str, str], ...] = (
    (
        "late_opp_retry_emits_after_slot",
        "deadline_slot",
        "inv_no_late_opp_emission",
        False,
        "    if (now > opp.at)\n      stepOut(now, hold, IDLE_SLOT, 0, 0, accept, 0, 0, 0, 0, 0, 0, 0, 0, ActExpireOpp)",
        "    if (false)\n      stepOut(now, hold, IDLE_SLOT, 0, 0, accept, 0, 0, 0, 0, 0, 0, 0, 0, ActExpireOpp)",
    ),
    (
        "superseded_opp_keeps_old_armed",
        "deadline_slot",
        "inv_supersede_invalidates_old_armed",
        False,
        "      if (sameArmed or accept) { phase: Armed, at: at, key: key }\n"
        "      else { phase: Retry, at: at, key: key }",
        "      if (sameArmed or accept) { phase: Armed, at: at, key: key }\n"
        "      else opp",
    ),
    (
        "unclamped_past_hold_poll",
        "deadline_slot",
        "inv_hold_emission_clamped",
        False,
        "  action pollHold(accept: bool): bool = {\n    val target = maxInt(hold.at, now)",
        "  action pollHold(accept: bool): bool = {\n    val target = hold.at",
    ),
    (
        "leak_guard_on_open_reject",
        "window_lease",
        "inv_guard_conservation",
        False,
        "    mintedGuards' = mintedGuards + 1,\n"
        "    consumedGuards' = consumedGuards,\n"
        "    disarmedGuards' = disarmedGuards + 1,",
        "    mintedGuards' = mintedGuards + 1,\n"
        "    consumedGuards' = consumedGuards,\n"
        "    disarmedGuards' = disarmedGuards,",
    ),
    (
        "drop_lease_on_failed_reap",
        "window_lease",
        "inv_linear_lease_conservation",
        False,
        "    now >= untilMs,\n"
        "    now' = now,\n"
        "    phase' = if (reapOk) WinIdle else WinPendingReap,",
        "    now >= untilMs,\n"
        "    now' = now,\n"
        "    phase' = WinIdle,",
    ),
    (
        "poll_reap_accept_stalls_pending_reap",
        "window_lease",
        "fairReapResolution",
        True,
        "  action pollReap(reapOk: bool): bool = all {\n"
        "    phase == WinPendingReap,\n"
        "    now' = now,\n"
        "    phase' = if (reapOk) WinIdle else WinPendingReap,",
        "  action pollReap(reapOk: bool): bool = all {\n"
        "    phase == WinPendingReap,\n"
        "    now' = now,\n"
        "    phase' = WinPendingReap,",
    ),
    (
        "low_tier_steals_reserved_high_slot",
        "bounded_table",
        "inv_reserved_high_quota",
        False,
        "  pure def canClaimFreeSlot(t: Table2, freeIdx: int, tier: int): bool =\n"
        "    freeIdx != -1 and (tier == TIER_HIGH or nonHighCount(t) < NON_HIGH_CAP)",
        "  pure def canClaimFreeSlot(t: Table2, freeIdx: int, tier: int): bool =\n"
        "    freeIdx != -1",
    ),
    (
        "evict_protected_active_peer",
        "bounded_table",
        "inv_protected_immunity",
        False,
        "    e.key != 0 and not(e.protected) and (if (allowSame) e.tier <= inTier else e.tier < inTier)",
        "    e.key != 0 and (if (allowSame) e.tier <= inTier else e.tier < inTier)",
    ),
    (
        "refresh_downgrades_tier",
        "bounded_table",
        "inv_higher_tier_immunity",
        False,
        "    val nextT = touchSlot(table, existingIdx, k, maxTier(old.tier, tier), prot)",
        "    val nextT = touchSlot(table, existingIdx, k, tier, prot)",
    ),
    (
        "false_full_when_victim_exists",
        "bounded_table",
        "inv_victim_optimality",
        False,
        "    val victim = slotAt(table, victimIdx)\n"
        "    val nextT = touchSlot(table, victimIdx, k, tier, prot)\n"
        "    all {\n"
        "      ring.e0 == 0 and ring.e1 == 0,\n"
        "      existingIdx == -1,\n"
        "      not(canClaimFree),\n"
        "      victimIdx != -1,\n"
        "      table' = nextT,\n"
        "      ring' = ring,\n"
        "      setAdded' = false,\n"
        "      lastOutcome' = OutEvicted,",
        "    val victim = slotAt(table, victimIdx)\n"
        "    val nextT = touchSlot(table, victimIdx, k, tier, prot)\n"
        "    all {\n"
        "      ring.e0 == 0 and ring.e1 == 0,\n"
        "      existingIdx == -1,\n"
        "      not(canClaimFree),\n"
        "      victimIdx != -1,\n"
        "      table' = table,\n"
        "      ring' = ring,\n"
        "      setAdded' = false,\n"
        "      lastOutcome' = OutTableFull,",
    ),
    (
        "evict_does_not_install_incoming",
        "bounded_table",
        "inv_unique_keys",
        False,
        "    val nextT = touchSlot(table, victimIdx, k, tier, prot)\n"
        "    all {\n"
        "      ring.e0 == 0 and ring.e1 == 0,\n"
        "      existingIdx == -1,\n"
        "      not(canClaimFree),\n"
        "      victimIdx != -1,\n"
        "      table' = nextT,",
        "    val nextT = putSlot(table, victimIdx, slotAt(table, if (victimIdx == 0) 1 else 0))\n"
        "    all {\n"
        "      ring.e0 == 0 and ring.e1 == 0,\n"
        "      existingIdx == -1,\n"
        "      not(canClaimFree),\n"
        "      victimIdx != -1,\n"
        "      table' = nextT,",
    ),
    (
        "deep_sleep_ignores_pending_reap",
        "volatile_sleep_poll",
        "inv_lattice_exact",
        False,
        "  pure def winSleep(w: WinPhase): SleepHold =\n    if (w == WinIdle) ShIdle else ShHoldWarmSram",
        "  pure def winSleep(w: WinPhase): SleepHold =\n    if (w == WinOpen) ShHoldWarmSram else ShIdle",
    ),
    (
        "shutdown_without_consent",
        "volatile_sleep_poll",
        "inv_shutdown_requires_consent",
        False,
        "  action enterShutdown = all {\n"
        "    power == PwAwake,\n"
        "    aggregateHold(holdSlot, oppSlot, winLease) != ShHoldWarmSram,\n"
        "    shutdownConsent,",
        "  action enterShutdown = all {\n"
        "    power == PwAwake,\n"
        "    aggregateHold(holdSlot, oppSlot, winLease) != ShHoldWarmSram,",
    ),
    (
        "poll_volatile_accept_stalls_retry",
        "volatile_sleep_poll",
        "fairRetryDrain",
        True,
        "    val nextH = if (holdSlot == Retry and sinkAccept) Armed else holdSlot",
        "    val nextH = holdSlot",
    ),
    (
        "esp32_adc_without_no_light_sleep",
        "hypnos_ble_adc_scavenging",
        "inv_adc_holds_no_light_sleep",
        False,
        "      adcTask' = AdcLadder,\n      noLightSleepLocks' = noLightSleepLocks + 1,",
        "      adcTask' = AdcLadder,\n      noLightSleepLocks' = noLightSleepLocks,",
    ),
    (
        "ocv_samples_during_post_load_droop",
        "hypnos_ble_adc_scavenging",
        "inv_ocv_droop_immunity",
        False,
        "  pure def canSampleOcv(loadOn: bool, holdoff: int): bool =\n"
        "    not(loadOn) and holdoff == 0",
        "  pure def canSampleOcv(loadOn: bool, holdoff: int): bool =\n"
        "    not(loadOn)",
    ),
    (
        "switched_divider_leaks_on_finish",
        "hypnos_ble_adc_scavenging",
        "inv_divider_never_leaks",
        False,
        "  action finishSwitchedAdc = all {\n"
        "    power == CpuAwake,\n"
        "    adcTask == AdcSwitchedPin,\n"
        "    dividerEnabled,\n"
        "    noLightSleepLocks >= 2,\n"
        "    power' = CpuAwake,\n"
        "    wakeMode' = wakeMode,\n"
        "    adcTask' = AdcNone,\n"
        "    noLightSleepLocks' = noLightSleepLocks - 1,\n"
        "    noDeepSleepLocks' = noDeepSleepLocks,\n"
        "    dividerEnabled' = false,",
        "  action finishSwitchedAdc = all {\n"
        "    power == CpuAwake,\n"
        "    adcTask == AdcSwitchedPin,\n"
        "    dividerEnabled,\n"
        "    noLightSleepLocks >= 2,\n"
        "    power' = CpuAwake,\n"
        "    wakeMode' = wakeMode,\n"
        "    adcTask' = AdcNone,\n"
        "    noLightSleepLocks' = noLightSleepLocks - 1,\n"
        "    noDeepSleepLocks' = noDeepSleepLocks,\n"
        "    dividerEnabled' = true,",
    ),
    (
        "ext_load_allows_rc_cal_overlap",
        "hypnos_ble_adc_scavenging",
        "inv_rc_cal_clean_window",
        False,
        "    val canOverlapRc = not(heavyLoad(panelLoadActive, extLoadActive)) and bleHeadroom >= REQ_BLE_HEADROOM",
        "    val canOverlapRc = not(panelLoadActive) and bleHeadroom >= REQ_BLE_HEADROOM",
    ),
    (
        "finish_switched_adc_stalls_active",
        "hypnos_ble_adc_scavenging",
        "fairAdcGuardRelease",
        True,
        "  action finishSwitchedAdc = all {\n"
        "    power == CpuAwake,\n"
        "    adcTask == AdcSwitchedPin,\n"
        "    dividerEnabled,\n"
        "    noLightSleepLocks >= 2,\n"
        "    power' = CpuAwake,\n"
        "    wakeMode' = wakeMode,\n"
        "    adcTask' = AdcNone,",
        "  action finishSwitchedAdc = all {\n"
        "    power == CpuAwake,\n"
        "    adcTask == AdcSwitchedPin,\n"
        "    dividerEnabled,\n"
        "    noLightSleepLocks >= 2,\n"
        "    power' = CpuAwake,\n"
        "    wakeMode' = wakeMode,\n"
        "    adcTask' = AdcSwitchedPin,",
    ),
    (
        "guard_budget_exceeded_stays_locked",
        "clock_tier_rendezvous",
        "inv_fail_closed_on_expiry",
        False,
        "      phaseSource' = phaseSource,\n"
        "      schedState' = SchedExpired,\n"
        "      pulls' = pulls,\n"
        "      lockedSyncs' = lockedSyncs,\n"
        "      lastAnchorTsMs' = 0,\n"
        "      lastPeerId' = 0,\n"
        "      lastPeerOffsetMs' = 0,\n"
        "      lastOpenRx' = 0,\n"
        "      lastCenter' = 0,\n"
        "      lastCloseRx' = 0,\n"
        "      lastGuard' = 0,\n"
        "      lastSlotsAdvanced' = 0,\n"
        "      lastStepMs' = 0,\n"
        "      lastAction' = ActWakeGuardExceeded,",
        "      phaseSource' = phaseSource,\n"
        "      schedState' = SchedLocked,\n"
        "      pulls' = pulls,\n"
        "      lockedSyncs' = lockedSyncs,\n"
        "      lastAnchorTsMs' = 0,\n"
        "      lastPeerId' = 0,\n"
        "      lastPeerOffsetMs' = 0,\n"
        "      lastOpenRx' = 0,\n"
        "      lastCenter' = 0,\n"
        "      lastCloseRx' = 0,\n"
        "      lastGuard' = 0,\n"
        "      lastSlotsAdvanced' = 0,\n"
        "      lastStepMs' = 0,\n"
        "      lastAction' = ActWakeGuardExceeded,",
    ),
    (
        "peer_pull_unclamped_step",
        "clock_tier_rendezvous",
        "inv_peer_pull_bounded_and_coasting",
        False,
        "  action peerPullHigherFull(peerId: int, peerTier: ClockTier, offsetMs: int): bool = {\n"
        "    val peerSlot = now + offsetMs\n"
        "    val predicted = nearestTrimmedSlot(phaseMs, peerSlot, ppmTrim, ppmTrimSet, localTier)\n"
        "    val rawErr = peerSlot - predicted\n"
        "    val step = clampInt(rawErr, -MAX_STEP_MS, MAX_STEP_MS)",
        "  action peerPullHigherFull(peerId: int, peerTier: ClockTier, offsetMs: int): bool = {\n"
        "    val peerSlot = now + offsetMs\n"
        "    val predicted = nearestTrimmedSlot(phaseMs, peerSlot, ppmTrim, ppmTrimSet, localTier)\n"
        "    val rawErr = peerSlot - predicted\n"
        "    val step = rawErr",
    ),
    (
        "anchor_resync_stalls_recovery",
        "clock_tier_rendezvous",
        "fairRecovery",
        True,
        "      phaseSource' = SrcAuthoritative,\n"
        "      schedState' = SchedLocked,\n"
        "      pulls' = pulls,\n"
        "      lockedSyncs' = if (schedState == SchedLocked) lockedSyncs + 1 else lockedSyncs,\n"
        "      lastAnchorTsMs' = anchorTs,\n"
        "      lastPeerId' = 0,\n"
        "      lastPeerOffsetMs' = 0,\n"
        "      lastOpenRx' = now - JITTER_FLOOR_MS,",
        "      phaseSource' = SrcAuthoritative,\n"
        "      schedState' = schedState,\n"
        "      pulls' = pulls,\n"
        "      lockedSyncs' = if (schedState == SchedLocked) lockedSyncs + 1 else lockedSyncs,\n"
        "      lastAnchorTsMs' = anchorTs,\n"
        "      lastPeerId' = 0,\n"
        "      lastPeerOffsetMs' = 0,\n"
        "      lastOpenRx' = now - JITTER_FLOOR_MS,",
    ),
)


def find_quint_bin() -> Path | None:
    env_bin = os.environ.get("QUINT_BIN")
    if env_bin and Path(env_bin).is_file():
        return Path(env_bin)
    local_bin = QUINT_DIR / "node_modules" / ".bin" / "quint"
    if local_bin.is_file():
        return local_bin
    path_bin = shutil.which("quint")
    if path_bin:
        return Path(path_bin)
    sibling_bin = ROOT.parent / "lora-mesh" / "formal" / "quint" / "node_modules" / ".bin" / "quint"
    if sibling_bin.is_file():
        return sibling_bin
    return None


def parse_declared_invs(src: str) -> tuple[set[str], set[str]]:
    all_invs = set(re.findall(r"\bval\s+(inv_[A-Za-z0-9_]+)\b", src))
    all_invs.discard("inv_all")
    m_all = re.search(r"\bval\s+inv_all\s*=\s*all\s*\{([^}]*)\}", src, re.DOTALL)
    if m_all is None:
        return all_invs, set()
    included = set(re.findall(r"\b(inv_[A-Za-z0-9_]+)\b", m_all.group(1)))
    return all_invs, included


def parse_declared_vars(src: str) -> set[str]:
    return set(re.findall(r"^\s*var\s+([A-Za-z0-9_]+)\s*:", src, re.MULTILINE))


def parse_action_variants(src: str, enum_name: str) -> set[str]:
    m = re.search(rf"\btype\s+{re.escape(enum_name)}\s*=\s*((?:\s*\|\s*[A-Za-z0-9_]+)+)", src)
    if m is None:
        return set()
    return set(re.findall(r"\|\s*([A-Za-z0-9_]+)", m.group(1)))


def check_static_and_witness_trace(
    quint: Path, module: str, action_enum: str
) -> list[str]:
    errs: list[str] = []
    qnt_path = QUINT_DIR / f"{module}.qnt"
    trace_path = TRACES_DIR / f"{module}.itf.json"
    if not qnt_path.is_file():
        return [f"missing Quint spec: {qnt_path}"]
    if not trace_path.is_file():
        return [f"missing checked-in ITF witness: {trace_path}"]

    src = qnt_path.read_text(encoding="utf-8")
    declared_invs, included_invs = parse_declared_invs(src)
    if not declared_invs:
        errs.append(f"{module}.qnt: no `val inv_*` invariants declared")
    if declared_invs != included_invs:
        missing = sorted(declared_invs - included_invs)
        extra = sorted(included_invs - declared_invs)
        errs.append(f"{module}.qnt: `inv_all` mismatch (missing={missing}, extra={extra})")

    declared_vars = parse_declared_vars(src)
    expected_actions = parse_action_variants(src, action_enum)
    if not expected_actions:
        errs.append(f"{module}.qnt: failed to parse variants of `{action_enum}`")

    trace = json.loads(trace_path.read_text(encoding="utf-8"))
    trace_vars = set(trace.get("vars", []))
    if trace_vars != declared_vars:
        errs.append(
            f"{module}.itf.json: vars mismatch (trace={sorted(trace_vars)}, spec={sorted(declared_vars)})"
        )
    visited_actions = {
        st.get("lastAction", {}).get("tag")
        for st in trace.get("states", [])
        if isinstance(st.get("lastAction"), dict)
    }
    if visited_actions != expected_actions:
        missing_act = sorted(expected_actions - visited_actions)
        extra_act = sorted(visited_actions - expected_actions)
        errs.append(
            f"{module}.itf.json: < 100% action coverage (missing={missing_act}, extra={extra_act})"
        )

    # Typecheck & re-run witness into a tempdir to confirm checked-in trace is fresh
    tc = subprocess.run(
        [str(quint), "typecheck", str(qnt_path)],
        capture_output=True,
        text=True,
        timeout=30,
        check=False,
    )
    if tc.returncode != 0:
        errs.append(f"{module}.qnt typecheck failed: {(tc.stdout + tc.stderr).strip()}")
        return errs

    with tempfile.TemporaryDirectory() as td:
        out_pattern = str(Path(td) / "out_{test}_{seq}.itf.json")
        wt = subprocess.run(
            [str(quint), "test", "--match", "^fullCoverageWitness$", "--out-itf", out_pattern, str(qnt_path)],
            capture_output=True,
            text=True,
            timeout=30,
            check=False,
        )
        if wt.returncode != 0:
            errs.append(f"{module}.qnt witness test failed: {(wt.stdout + wt.stderr).strip()}")
            return errs
        fresh_path = Path(td) / "out_fullCoverageWitness_0.itf.json"
        if not fresh_path.is_file():
            errs.append(f"{module}.qnt did not emit `out_fullCoverageWitness_0.itf.json`")
            return errs
        fresh = json.loads(fresh_path.read_text(encoding="utf-8"))
        if fresh.get("vars") != trace.get("vars") or fresh.get("states") != trace.get("states"):
            errs.append(
                f"{module}.itf.json is stale relative to `{module}.qnt::fullCoverageWitness`"
            )

    return errs


def run_tlc_spec(quint: Path, module: str, temporal: str | None, timeout_s: int) -> str | None:
    qnt_path = QUINT_DIR / f"{module}.qnt"
    cmd = [str(quint), "verify", "--backend=tlc", "--invariant=inv_all"]
    if temporal is not None:
        cmd.append(f"--temporal={temporal}")
    cmd.append(str(qnt_path))
    t0 = time.monotonic()
    try:
        proc = subprocess.run(cmd, capture_output=True, text=True, timeout=timeout_s, check=False)
    except subprocess.TimeoutExpired:
        return f"TLC exceeded {timeout_s}s hard budget on {module}.qnt"
    elapsed = time.monotonic() - t0
    if proc.returncode != 0 or "[ok] No violation found" not in proc.stdout:
        tail = "\n".join((proc.stdout + proc.stderr).splitlines()[-20:])
        return f"TLC failed on {module}.qnt ({elapsed:.2f}s):\n{tail}"
    print(f"  [TLC OK] {module}.qnt ({elapsed:.2f}s)", flush=True)
    return None


def run_apalache_spec(quint: Path, module: str, max_steps: int, timeout_s: int) -> str | None:
    qnt_path = QUINT_DIR / f"{module}.qnt"
    cmd = [
        str(quint),
        "verify",
        f"--apalache-config={APALACHE_CFG}",
        f"--max-steps={max_steps}",
        "--invariant=inv_all",
        str(qnt_path),
    ]
    t0 = time.monotonic()
    try:
        proc = subprocess.run(cmd, capture_output=True, text=True, timeout=timeout_s, check=False)
    except subprocess.TimeoutExpired:
        return f"Apalache exceeded {timeout_s}s hard budget on {module}.qnt"
    elapsed = time.monotonic() - t0
    if proc.returncode != 0 or "[ok] No violation found" not in proc.stdout:
        tail = "\n".join((proc.stdout + proc.stderr).splitlines()[-20:])
        return f"Apalache failed on {module}.qnt ({elapsed:.2f}s):\n{tail}"
    print(f"  [Apalache OK] {module}.qnt (steps={max_steps}, {elapsed:.2f}s)", flush=True)
    return None


def run_mutant(
    quint: Path,
    label: str,
    module: str,
    check_name: str,
    is_temporal: bool,
    old_snip: str,
    new_snip: str,
    timeout_s: int,
) -> str | None:
    src = (QUINT_DIR / f"{module}.qnt").read_text(encoding="utf-8")
    if src.count(old_snip) != 1:
        return f"Mutant `{label}` ({module}.qnt) snippet count={src.count(old_snip)} != 1"
    flag = f"--temporal={check_name}" if is_temporal else f"--invariant={check_name}"
    expected_marker = (
        "Temporal property q_temporalProps was violated"
        if is_temporal
        else "Invariant q_inv is violated"
    )
    with tempfile.TemporaryDirectory() as td:
        mut_path = Path(td) / f"{module}.qnt"
        cex_path = Path(td) / "cex.itf.json"
        mut_path.write_text(src.replace(old_snip, new_snip, 1), encoding="utf-8")
        proc = subprocess.run(
            [str(quint), "verify", "--backend=tlc", flag, "--out-itf", str(cex_path), str(mut_path)],
            capture_output=True,
            text=True,
            timeout=timeout_s,
            check=False,
        )
        combined = proc.stdout + proc.stderr
        if proc.returncode != 1 or expected_marker not in combined:
            return f"Mutant `{label}` SURVIVED or errored unexpectedly on `{module}.qnt::{check_name}`"
    print(f"  [Mutant Killed] {module}::{check_name} caught `{label}`", flush=True)
    return None


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--skip-apalache", action="store_true", help="Skip Apalache SMT runs")
    parser.add_argument("--apalache-timeout", type=int, default=30, help="Per-spec Apalache budget (s)")
    parser.add_argument("--tlc-timeout", type=int, default=60, help="Per-spec TLC budget (s)")
    args = parser.parse_args()

    t0 = time.monotonic()
    quint = find_quint_bin()
    if quint is None:
        print("QUINT ERROR: `quint` binary not found", file=sys.stderr)
        return 1

    errs: list[str] = []

    # Verify every spec has >= 2 negative mutants registered
    spec_names = {m for m, _, _, _ in SPECS}
    for m in sorted(spec_names):
        m_count = sum(1 for _, mod, _, _, _, _ in NEGATIVE_MUTANTS if mod == m)
        if m_count < 2:
            errs.append(f"{m}.qnt has {m_count} negative mutants (minimum 2 required)")

    print("1. Checking Quint static hygiene, inv_all completeness & 100%-action ITF witnesses...", flush=True)
    for module, action_enum, _, _ in SPECS:
        errs.extend(check_static_and_witness_trace(quint, module, action_enum))
    if errs:
        for e in errs:
            print(f"QUINT ERROR: {e}", file=sys.stderr)
        return 1

    print("2. Running exhaustive TLC verification (inv_all + temporal fairness)...", flush=True)
    for module, _, temporal, _ in SPECS:
        err = run_tlc_spec(quint, module, temporal, args.tlc_timeout)
        if err:
            errs.append(err)
    if errs:
        for e in errs:
            print(f"QUINT ERROR: {e}", file=sys.stderr)
        return 1

    if not args.skip_apalache:
        print(f"3. Running symbolic Apalache SMT verification (< {args.apalache_timeout}s/spec)...", flush=True)
        for module, _, _, max_steps in SPECS:
            err = run_apalache_spec(quint, module, max_steps, args.apalache_timeout)
            if err:
                errs.append(err)
        if errs:
            for e in errs:
                print(f"QUINT ERROR: {e}", file=sys.stderr)
            return 1

    print(f"4. Running {len(NEGATIVE_MUTANTS)} negative anti-vacuity mutant checks...", flush=True)
    for mutant in NEGATIVE_MUTANTS:
        err = run_mutant(quint, *mutant, args.tlc_timeout)
        if err:
            errs.append(err)
    if errs:
        for e in errs:
            print(f"QUINT ERROR: {e}", file=sys.stderr)
        return 1

    elapsed = time.monotonic() - t0
    print(
        f"QUINT OK ({elapsed:.2f}s): {len(SPECS)}/{len(SPECS)} specs verified "
        f"(100% action ITF witnesses, TLC{' + Apalache' if not args.skip_apalache else ''}, "
        f"{len(NEGATIVE_MUTANTS)}/{len(NEGATIVE_MUTANTS)} mutants killed)."
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
