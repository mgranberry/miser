#!/usr/bin/env python3
"""Alloy 6.2.0 formal verification, Rust-source drift lock, and anti-vacuity mutant gate for `miser` + `hypnos`."""

from __future__ import annotations

from concurrent.futures import ThreadPoolExecutor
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
ALLOY_MODEL = ROOT / "formal" / "alloy" / "hypnos_flash_and_sleep.als"

REQUIRED_CHECKS: tuple[str, ...] = (
    "CompleteCheckpoint",
    "GoldenNeverErased",
    "AlwaysOneValidReadableSector",
    "PayloadBeforeHeaderCommit",
    "NoPrematureInactiveReclaim",
    "AtMostOneCommitPerHealthyBoot",
    "WakeCapableDeepSleepGating",
    "NoLeakingPeripheralInSleep",
    "PinReservationDisjointness",
)

REQUIRED_WITNESSES: tuple[str, ...] = (
    "WitnessCompleteCheckpoint",
    "WitnessTornWritePreservesActive",
    "WitnessRollbackAndFailedSectorCleanup",
    "WitnessTwoHealthyBootsTwoCommits",
    "WitnessNrf5xWarmSleepWithDutyDebt",
    "WitnessEsp32DeepSleepWithRtcFast",
    "WitnessNrf5xDeepSleepExternalWake",
    "WitnessActiveWithAwakePeripheralsAndRails",
    "WitnessPinUnusedSharedAndRealPinsDisjoint",
)

# 1-to-1 pairing between every Alloy safety assertion and its production Kani harness(es).
# Deleting or renaming either side fails this gate.
ALLOY_TO_KANI_PAIRING: dict[str, tuple[tuple[str, str], ...]] = {
    "CompleteCheckpoint": (
        ("crates/miser/src/handoff/proofs.rs", "proof_handoff_generation"),
        ("crates/miser/src/handoff/proofs.rs", "proof_handoff_one_shot_recovery"),
        ("crates/miser/src/handoff/proofs.rs", "proof_handoff_capacity"),
    ),
    "GoldenNeverErased": (
        ("crates/miser/src/kani_proofs/storage.rs", "proof_tlv_preflight_and_nor_storage_rollback"),
        ("crates/hypnos/src/kani_proofs.rs", "proof_flash_adapter_geometry_and_checked_addr_overflow_fencing"),
    ),
    "AlwaysOneValidReadableSector": (
        ("crates/miser/src/kani_proofs/storage.rs", "proof_persistent_config_store_real_torn_commits_and_boot_log_rollover"),
        ("crates/miser/src/kani_proofs/storage.rs", "proof_tlv_preflight_and_nor_storage_rollback"),
    ),
    "PayloadBeforeHeaderCommit": (
        ("crates/miser/src/kani_proofs/storage.rs", "proof_persistent_config_store_real_torn_commits_and_boot_log_rollover"),
        ("crates/hypnos/src/kani_proofs.rs", "proof_aligned_chunk_bounds_nor_preservation_and_max_three_writes"),
    ),
    "NoPrematureInactiveReclaim": (
        ("crates/miser/src/kani_proofs/storage.rs", "proof_tlv_preflight_and_nor_storage_rollback"),
        ("crates/miser/src/kani_proofs/storage.rs", "proof_persistent_config_store_real_torn_commits_and_boot_log_rollover"),
    ),
    "AtMostOneCommitPerHealthyBoot": (
        ("crates/miser/src/kani_proofs/storage.rs", "proof_persistent_config_store_real_torn_commits_and_boot_log_rollover"),
    ),
    "WakeCapableDeepSleepGating": (
        ("crates/miser/src/kani_proofs/sleep.rs", "proof_deep_sleep_permit_and_wake_pin_split"),
        ("crates/miser/src/kani_proofs/sleep.rs", "proof_sleep_lock_nested_light_and_deep_guards"),
        ("crates/miser/src/kani_proofs/retention.rs", "proof_rtc_allocator_non_overlap_bounds_and_torn_write"),
        ("crates/miser/src/kani_proofs/retention.rs", "proof_rtc_retention_real_torn_writes_bitflips_and_clock_flags"),
    ),
    "NoLeakingPeripheralInSleep": (
        ("crates/miser/src/kani_proofs/sleep.rs", "proof_dormancy_rail_gate_and_pin_uniqueness"),
    ),
    "PinReservationDisjointness": (
        ("crates/miser/src/kani_proofs/sleep.rs", "proof_dormancy_rail_gate_and_pin_uniqueness"),
        ("crates/miser/src/kani_proofs/sleep.rs", "proof_sleep_pin_plan_clamping_and_retained_mask"),
    ),
}

# Negative anti-vacuity mutants: at least 1 killed mutant per safety assertion (all checks covered).
# Each entry: (mutant_name, target_assertion, old_snippet, new_snippet)
NEGATIVE_MUTANTS: tuple[tuple[str, str, str, str], ...] = (
    (
        "accept_mixed_generation",
        "CompleteCheckpoint",
        "CheckpointBank.required in CheckpointBank.validRecord.(CheckpointBank.published)",
        "CheckpointBank.required in CheckpointBank.validRecord.Stamp",
    ),
    (
        "accept_partial_schema",
        "CompleteCheckpoint",
        "CheckpointBank.required in CheckpointBank.validRecord.(CheckpointBank.published)",
        "some CheckpointBank.required & CheckpointBank.validRecord.(CheckpointBank.published)",
    ),
    (
        "remove_golden_erase_guard",
        "GoldenNeverErased",
        "  t != Golden\n  FlashStore.bootLog = Healthy",
        "  -- MUTANT: Golden guard removed\n  FlashStore.bootLog = Healthy",
    ),
    (
        "allow_erasing_active_slot",
        "AlwaysOneValidReadableSector",
        "  t != FlashStore.activeConfig\n\n  FlashStore.state' = FlashStore.state ++ (t -> Erasing)",
        "  -- MUTANT: activeConfig guard removed\n\n  FlashStore.state' = FlashStore.state ++ (t -> Erasing)",
    ),
    (
        "allow_header_commit_from_erasing",
        "PayloadBeforeHeaderCommit",
        "  FlashStore.writeTarget = t\n  FlashStore.state[t] = WritingPayload",
        "  FlashStore.writeTarget = t\n  FlashStore.state[t] in Erasing + WritingPayload -- MUTANT",
    ),
    (
        "premature_erase_failed_sectors_on_power_cut",
        "NoPrematureInactiveReclaim",
        "  (some FlashStore.writeTarget implies\n"
        "    FlashStore.state' = FlashStore.state ++ (FlashStore.writeTarget -> Empty)\n"
        "   else\n"
        "    FlashStore.state' = FlashStore.state)",
        "  -- MUTANT: prematurely erase failedSectors before ActMarkHealthy\n"
        "  (some FlashStore.writeTarget implies\n"
        "    FlashStore.state' = FlashStore.state ++ (FlashStore.writeTarget -> Empty)\n"
        "   else\n"
        "    all s: FlashSlot | s in FlashStore.failedSectors implies FlashStore.state'[s] = Empty else FlashStore.state'[s] = FlashStore.state[s])",
    ),
    (
        "remove_single_commit_per_boot_guard",
        "AtMostOneCommitPerHealthyBoot",
        "  FlashStore.committedThisBoot = False\n  no FlashStore.writeTarget",
        "  -- MUTANT: per-boot commit guard removed\n  no FlashStore.writeTarget",
    ),
    (
        "allow_deep_sleep_without_rtc_retention",
        "WakeCapableDeepSleepGating",
        "  (Eu868DutyDebt in HypnosMachine.obligations) implies (HypnosMachine.family.hasRtcFastRetention = True)",
        "  -- MUTANT: RTC_FAST retention guard removed",
    ),
    (
        "accept_out_of_range_wake_pin",
        "WakeCapableDeepSleepGating",
        "  (PoweredSubsystemPin in HypnosMachine.wakeSources and HypnosMachine.autonomousSubsysOn = True)",
        "  (PoweredSubsystemPin in HypnosMachine.wakeSources and HypnosMachine.autonomousSubsysOn = True) or\n"
        "  (OutOfRangeWakePin in HypnosMachine.wakeSources) -- MUTANT",
    ),
    (
        "allow_warm_sleep_with_awake_peripheral",
        "NoLeakingPeripheralInSleep",
        "  NoLightSleep not in HypnosMachine.activeLocks\n  no HypnosMachine.awakePeripherals",
        "  NoLightSleep not in HypnosMachine.activeLocks\n  -- MUTANT: awakePeripherals dormancy guard removed",
    ),
    (
        "omit_rail_from_idle_audit",
        "NoLeakingPeripheralInSleep",
        "  no HypnosMachine.awakePeripherals\n  no HypnosMachine.energizedRails",
        "  no HypnosMachine.awakePeripherals\n  -- MUTANT: energizedRails omitted from IdleAuditClean",
    ),
    (
        "remove_pin_uniqueness_guard",
        "PinReservationDisjointness",
        "  (p = PinUnused) or (p not in PinTable.reserved)",
        "  -- MUTANT: pin uniqueness guard removed",
    ),
)


def find_alloy_jar() -> Path | None:
    env_jar = os.environ.get("ALLOY_JAR")
    if env_jar and Path(env_jar).exists():
        return Path(env_jar)
    candidates = [
        Path("/usr/local/share/alloy/org.alloytools.alloy.dist.jar"),
        Path.home() / ".cache/alloy/6.2.0/org.alloytools.alloy.dist.jar",
        *sorted((Path.home() / ".cache/tool-cache").glob("*/alloy/6.2.0/org.alloytools.alloy.dist.jar")),
    ]
    for candidate in candidates:
        if candidate.exists():
            return candidate
    return None


def parse_rust_enum_variants(rs_src: str, enum_name: str) -> set[str]:
    match = re.search(rf"pub\s+enum\s+{re.escape(enum_name)}\s*\{{(.*?)\n\}}", rs_src, re.DOTALL)
    if match is None:
        return set()
    body = re.sub(r"//[^\n]*", "", match.group(1))
    variants: set[str] = set()
    depth = 0
    for line in body.splitlines():
        stripped = line.strip()
        if not stripped or stripped.startswith("#["):
            continue
        if depth == 0:
            m = re.match(r"^([A-Z][A-Za-z0-9_]*)\b", stripped)
            if m:
                variants.add(m.group(1))
        depth += stripped.count("{") - stripped.count("}")
    return variants


def parse_alloy_extends_atoms(als_src: str, parent_sig: str) -> set[str]:
    atoms: set[str] = set()
    pat = re.compile(
        rf"\b(?:one|lone|some|abstract)?\s*sig\s+([A-Za-z0-9_,\s]+?)\s+extends\s+{re.escape(parent_sig)}\b"
    )
    for match in pat.finditer(als_src):
        for name in match.group(1).split(","):
            atom = name.strip()
            if atom:
                atoms.add(atom)
    return atoms


def check_rust_alloy_sync(als_src: str) -> list[str]:
    errs: list[str] = []

    storage_rs = (ROOT / "crates/miser/src/storage.rs").read_text(encoding="utf-8")
    sleep_lock_rs = (ROOT / "crates/miser/src/sleep_lock.rs").read_text(encoding="utf-8")
    sleep_plan_rs = (ROOT / "crates/miser/src/sleep_plan.rs").read_text(encoding="utf-8")
    dormant_rs = (ROOT / "crates/miser/src/dormant.rs").read_text(encoding="utf-8")
    pins_rs = (ROOT / "crates/miser/src/pins.rs").read_text(encoding="utf-8")
    retention_rs = (ROOT / "crates/miser/src/retention.rs").read_text(encoding="utf-8")
    hal_rs = (ROOT / "crates/hypnos/src/hal.rs").read_text(encoding="utf-8")
    flash_rs = (ROOT / "crates/hypnos/src/flash.rs").read_text(encoding="utf-8")
    nrf_gpio_rs = (ROOT / "crates/hypnos-nrf/src/gpio.rs").read_text(encoding="utf-8")
    esp_ret_rs = (ROOT / "crates/hypnos-esp/src/retention.rs").read_text(encoding="utf-8")
    esp_sleep_rs = (ROOT / "crates/hypnos-esp/src/sleep.rs").read_text(encoding="utf-8")

    # 1. Storage constants, structs & enums ("MHCF", "MHB1", 3 sectors, BootLog, FailedSectors)
    if 'pub const CONFIG_SLOT_MAGIC: [u8; 4] = *b"MHCF";' not in storage_rs:
        errs.append('crates/miser/src/storage.rs missing CONFIG_SLOT_MAGIC = *b"MHCF"')
    if 'pub const BOOT_LOG_MAGIC: [u8; 4] = *b"MHB1";' not in storage_rs:
        errs.append('crates/miser/src/storage.rs missing BOOT_LOG_MAGIC = *b"MHB1"')
    for const_name, expected_val in (
        ("STORE_SECTORS", 3),
        ("BOOT_LOOP_THRESHOLD", 3),
        ("BOOT_LOOP_DEFAULTS_THRESHOLD", 6),
    ):
        m_val = re.search(rf"pub\s+const\s+{const_name}:\s*(?:usize|u16)\s*=\s*(\d+);", storage_rs)
        if m_val is None or int(m_val.group(1)) != expected_val:
            errs.append(f"crates/miser/src/storage.rs {const_name} != {expected_val}")
    if "pub struct FailedSectors" not in storage_rs:
        errs.append("crates/miser/src/storage.rs missing `pub struct FailedSectors`")

    flash_slots = parse_alloy_extends_atoms(als_src, "FlashSlot")
    if flash_slots != {"SlotA", "SlotB", "Golden"}:
        errs.append(f"Alloy FlashSlot atoms mismatch: got {sorted(flash_slots)}, expected ['Golden', 'SlotA', 'SlotB']")

    sector_states = parse_alloy_extends_atoms(als_src, "SectorState")
    if sector_states != {"Empty", "Erasing", "WritingPayload", "Valid"}:
        errs.append(f"Alloy SectorState atoms mismatch: got {sorted(sector_states)}")

    for boot_const in ("BOOT_ENTRY_ERASED", "BOOT_ENTRY_STARTED", "BOOT_ENTRY_HEALTHY"):
        if f"pub const {boot_const}: u32" not in storage_rs:
            errs.append(f"crates/miser/src/storage.rs missing `{boot_const}`")
    boot_log_states = parse_alloy_extends_atoms(als_src, "BootLogState")
    if boot_log_states != {"PendingNew", "Healthy"}:
        errs.append(f"Alloy BootLogState atoms mismatch: got {sorted(boot_log_states)}")

    load_choices = parse_rust_enum_variants(storage_rs, "ConfigLoadChoice")
    if load_choices != {"Primary", "Rollback", "CompiledDefaults"}:
        errs.append(f"Rust ConfigLoadChoice variants drifted: {sorted(load_choices)}")

    storage_errs = parse_rust_enum_variants(storage_rs, "StorageError")
    for required_err in ("UnconfirmedBoot", "AlreadyCommittedThisBoot"):
        if required_err not in storage_errs:
            errs.append(f"Rust StorageError missing `{required_err}`")

    # 2. SleepLock, DeepSleepPermit, RTC retention & silicon Layer 2 contracts
    sleep_levels = parse_rust_enum_variants(sleep_lock_rs, "SleepLevel")
    if sleep_levels != {"Light", "Deep"}:
        errs.append(f"Rust SleepLevel variants drifted: {sorted(sleep_levels)}")
    alloy_locks = parse_alloy_extends_atoms(als_src, "SleepLockLevel")
    if alloy_locks != {"NoLightSleep", "NoDeepSleep"}:
        errs.append(f"Alloy SleepLockLevel atoms mismatch: got {sorted(alloy_locks)}")

    deny_reasons = parse_rust_enum_variants(sleep_lock_rs, "DeepSleepDenyReason")
    if deny_reasons != {"SleepLocked", "TimerWakeUnsupported", "NoWakeSource"}:
        errs.append(f"Rust DeepSleepDenyReason variants drifted: {sorted(deny_reasons)}")

    wake_pin_kinds = parse_rust_enum_variants(sleep_plan_rs, "WakePinKind")
    if wake_pin_kinds != {"UnconditionalExternal", "PoweredSubsystem"}:
        errs.append(f"Rust WakePinKind variants drifted: {sorted(wake_pin_kinds)}")
    alloy_wakes = parse_alloy_extends_atoms(als_src, "WakeSource")
    if alloy_wakes != {"UnconditionalExternalPin", "PoweredSubsystemPin", "AnalogComparatorWake", "OutOfRangeWakePin"}:
        errs.append(f"Alloy WakeSource atoms mismatch: got {sorted(alloy_wakes)}")

    latch_modes = parse_rust_enum_variants(sleep_plan_rs, "PowerLatchMode")
    if latch_modes != {"None", "HoldPin", "Dff"}:
        errs.append(f"Rust PowerLatchMode variants drifted: {sorted(latch_modes)}")

    power_states = parse_alloy_extends_atoms(als_src, "PowerState")
    if power_states != {"Active", "Idle", "WarmSleep", "DeepSleep"}:
        errs.append(f"Alloy PowerState atoms mismatch: got {sorted(power_states)}")

    families = parse_alloy_extends_atoms(als_src, "SiliconFamily")
    if families != {"Nrf5x", "Esp32"}:
        errs.append(f"Alloy SiliconFamily atoms mismatch: got {sorted(families)}")

    handoff_rs = (ROOT / "crates/miser/src/handoff.rs").read_text(encoding="utf-8")
    runner_rs = (ROOT / "crates/hypnos/src/runner.rs").read_text(encoding="utf-8")
    if "_permit: DeepSleepPermit" not in handoff_rs or "DeepSleepPermit::try_new(" not in handoff_rs:
        errs.append("PreparedSleep must retain the checked DeepSleepPermit")
    if "prepared: PreparedSleep<'_>" not in esp_sleep_rs or "prepared: PreparedShutdown<'_>" not in esp_sleep_rs:
        errs.append("ESP sleep and latch shutdown must consume their respective preparations")
    if "prepared: PreparedShutdown<'_>" not in nrf_gpio_rs or "pub fn enter_system_off(" in nrf_gpio_rs:
        errs.append("System OFF must require consent to loss")
    if runner_rs.count("access: &WakeAccess<'_>") != 3:
        errs.append("Every hook execution path needs recovered WakeAccess")
    if "prepared: PreparedSleep<'_>" not in hal_rs or "fn audit_idle(&self) -> IdleAuditReport" not in hal_rs:
        errs.append("crates/hypnos/src/hal.rs missing DeepSleepExecutor permit/audit_idle contract")
    for fn_name in ("plan_slot_commit", "select_active_slot", "step_boot_streak"):
        if fn_name not in flash_rs:
            errs.append(f"crates/hypnos/src/flash.rs no longer delegates `{fn_name}` to miser::storage")

    for ret_sym in ("pub const RTC_RETENTION_MAGIC: u16", "pub struct RtcRetentionSlot", "pub struct RtcSlotHandle"):
        if ret_sym not in retention_rs:
            errs.append(f"crates/miser/src/retention.rs missing `{ret_sym}`")
    if "pub const fn nrf52840_system_off_context(" not in nrf_gpio_rs:
        errs.append("crates/hypnos-nrf/src/gpio.rs missing `nrf52840_system_off_context`")
    if "pub struct EspRtcFastWords" not in esp_ret_rs:
        errs.append("crates/hypnos-esp/src/retention.rs missing `EspRtcFastWords`")
    if "set_rtc_fastmem_pd_en(false)" not in esp_sleep_rs:
        errs.append("crates/hypnos-esp/src/sleep.rs missing `set_rtc_fastmem_pd_en(false)`")

    # 3. Dormant peripheral taxonomy (DormantPeripheral / ActivePeripheral / IdleLeakFlags <-> Alloy Peripheral)
    for dorm_sym in ("pub struct DormantPeripheral", "pub struct ActivePeripheral", "pub struct RailPowerGate"):
        if dorm_sym not in dormant_rs:
            errs.append(f"crates/miser/src/dormant.rs missing `{dorm_sym}`")
    expected_peripherals = {
        "QSPI": "Qspi",
        "SPIM": "Spim",
        "SAADC": "Saadc",
        "TWIM": "Twim",
        "UARTE": "Uarte",
    }
    for rust_flag in expected_peripherals:
        if f"pub const {rust_flag}: u16" not in dormant_rs:
            errs.append(f"crates/miser/src/dormant.rs missing IdleLeakFlags::{rust_flag}")
    if "pub const RAIL_VEXT: u16" not in dormant_rs:
        errs.append("crates/miser/src/dormant.rs missing IdleLeakFlags::RAIL_VEXT")
    alloy_peripherals = parse_alloy_extends_atoms(als_src, "Peripheral")
    if alloy_peripherals != set(expected_peripherals.values()):
        errs.append(
            f"Alloy Peripheral atoms mismatch: got {sorted(alloy_peripherals)}, "
            f"expected {sorted(expected_peripherals.values())}"
        )

    # 4. Pin reservation disjointness (PinReservationSet + PIN_UNUSED = 0xFF <-> PinUnused)
    if "pub struct PinReservationSet" not in pins_rs:
        errs.append("crates/miser/src/pins.rs missing `pub struct PinReservationSet`")
    if "pub const PIN_UNUSED: u8 = 0xFF;" not in pins_rs:
        errs.append("crates/miser/src/pins.rs missing PIN_UNUSED = 0xFF")
    pin_errs = parse_rust_enum_variants(pins_rs, "PinError")
    if "DuplicatePin" not in pin_errs:
        errs.append("crates/miser/src/pins.rs PinError missing DuplicatePin")
    if "PinUnused" not in parse_alloy_extends_atoms(als_src, "GpioPin"):
        errs.append("Alloy model missing `one sig PinUnused extends GpioPin`")

    # 5. 1-to-1 Alloy assertion <-> Kani harness lock + mutant coverage lock
    if set(ALLOY_TO_KANI_PAIRING) != set(REQUIRED_CHECKS):
        errs.append("ALLOY_TO_KANI_PAIRING keys must match REQUIRED_CHECKS 1-to-1")
    mutant_targets = {target for _, target, _, _ in NEGATIVE_MUTANTS}
    if mutant_targets != set(REQUIRED_CHECKS):
        errs.append(
            f"NEGATIVE_MUTANTS must cover every REQUIRED_CHECK 1-to-1: "
            f"missing {sorted(set(REQUIRED_CHECKS) - mutant_targets)}"
        )
    for assertion, harnesses in ALLOY_TO_KANI_PAIRING.items():
        if not re.search(rf"\bassert\s+{re.escape(assertion)}\s*\{{", als_src):
            errs.append(f"Alloy model missing assertion `{assertion}`")
        if not harnesses:
            errs.append(f"Alloy assertion `{assertion}` has no paired Kani harness")
        for rel_path, fn_name in harnesses:
            rs_path = ROOT / rel_path
            if not rs_path.is_file():
                errs.append(f"Paired Kani file missing for `{assertion}`: {rel_path}")
                continue
            rs_text = rs_path.read_text(encoding="utf-8")
            if f"fn {fn_name}(" not in rs_text:
                errs.append(f"Paired Kani harness `{fn_name}` missing in {rel_path} for `{assertion}`")

    return errs


def parse_alloy_commands(output: str) -> tuple[list[tuple[str, str, str]], list[str]]:
    commands: list[tuple[str, str, str]] = []
    warnings: list[str] = []
    in_warnings = False
    for line in output.splitlines():
        if line.strip() == "Warning":
            in_warnings = True
            continue
        if in_warnings:
            if line.strip():
                warnings.append(line.strip())
            continue
        match = re.fullmatch(r"\s*(\d+)\s*\.\s+(Check|Run)\s+(\S+)(?:\s+.*)?", line)
        if match is None:
            raise ValueError(f"Unrecognized Alloy command line: {line}")
        index, kind, name = match.groups()
        if int(index) != len(commands):
            raise ValueError(f"Missing or duplicate Alloy command index: {line}")
        commands.append((index, kind.lower(), name))
    if not commands:
        raise ValueError("Alloy command listing is empty")
    return commands, warnings


def run_alloy_command(
    java: str,
    jar: Path,
    als_path: Path,
    index: str,
    kind: str,
    name: str,
    timeout_seconds: int = 30,
) -> tuple[bool | None, str | None]:
    with tempfile.TemporaryDirectory() as td:
        try:
            proc = subprocess.run(
                [java, "-jar", str(jar), "exec", "-q", "-f", "-c", index, "-o", td, str(als_path)],
                capture_output=True,
                text=True,
                timeout=timeout_seconds,
                check=False,
            )
        except subprocess.TimeoutExpired:
            return None, f"Alloy {kind} `{name}` exceeded {timeout_seconds}s timeout"
        if proc.returncode != 0:
            return None, f"Alloy exec failed on {kind} `{name}`: {(proc.stdout + proc.stderr).strip()}"
        receipt_path = Path(td) / "receipt.json"
        if not receipt_path.exists():
            return None, f"Alloy receipt.json missing for {kind} `{name}`"
        receipt = json.loads(receipt_path.read_text(encoding="utf-8"))
        commands = receipt.get("commands", {})
        if set(commands) != {name} or commands[name].get("type") != kind:
            return None, f"Alloy receipt mismatch for {kind} `{name}`"
        return bool(commands[name].get("solution")), None


def main() -> int:
    t0 = time.monotonic()
    if not ALLOY_MODEL.is_file():
        print(f"ALLOY ERROR: missing model {ALLOY_MODEL}", file=sys.stderr)
        return 1

    als_src = ALLOY_MODEL.read_text(encoding="utf-8")
    errs = check_rust_alloy_sync(als_src)

    jar = find_alloy_jar()
    java = shutil.which("java")
    if jar is None or java is None:
        errs.append(f"Alloy 6.2.0 jar ({jar}) or java ({java}) not available")

    if errs:
        for e in errs:
            print(f"ALLOY ERROR: {e}", file=sys.stderr)
        return 1

    assert jar is not None and java is not None

    # List and validate all Alloy commands (zero warnings allowed, exact set equality)
    proc = subprocess.run(
        [java, "-jar", str(jar), "commands", str(ALLOY_MODEL)],
        capture_output=True,
        text=True,
        timeout=30,
        check=False,
    )
    if proc.returncode != 0:
        print(f"ALLOY ERROR: command listing failed: {(proc.stdout + proc.stderr).strip()}", file=sys.stderr)
        return 1
    try:
        commands, warnings = parse_alloy_commands(proc.stdout)
    except ValueError as err:
        print(f"ALLOY ERROR: {err}", file=sys.stderr)
        return 1

    if warnings:
        for w in warnings:
            errs.append(f"Alloy warning in {ALLOY_MODEL.name}: {w}")

    checks_present = {name for _, kind, name in commands if kind == "check"}
    runs_present = {name for _, kind, name in commands if kind == "run"}
    if checks_present != set(REQUIRED_CHECKS):
        errs.append(
            f"Alloy check set mismatch: missing={sorted(set(REQUIRED_CHECKS) - checks_present)}, "
            f"unexpected={sorted(checks_present - set(REQUIRED_CHECKS))}"
        )
    if runs_present != set(REQUIRED_WITNESSES):
        errs.append(
            f"Alloy witness set mismatch: missing={sorted(set(REQUIRED_WITNESSES) - runs_present)}, "
            f"unexpected={sorted(runs_present - set(REQUIRED_WITNESSES))}"
        )
    if errs:
        for e in errs:
            print(f"ALLOY ERROR: {e}", file=sys.stderr)
        return 1

    # Execute all checks and witnesses in parallel
    def exec_cmd(item: tuple[str, str, str]) -> list[str]:
        index, kind, name = item
        has_sol, err = run_alloy_command(java, jar, ALLOY_MODEL, index, kind, name)
        if err is not None:
            return [err]
        if kind == "check" and has_sol:
            return [f"Alloy check `{name}` returned SAT (counterexample found!)"]
        if kind == "run" and not has_sol:
            return [f"Alloy witness `{name}` returned UNSAT (vacuous model!)"]
        return []

    with ThreadPoolExecutor(max_workers=8) as pool:
        for cmd_errs in pool.map(exec_cmd, commands):
            errs.extend(cmd_errs)

    if errs:
        for e in errs:
            print(f"ALLOY ERROR: {e}", file=sys.stderr)
        return 1

    # Run negative anti-vacuity mutants in parallel (1+ per safety assertion)
    name_to_index = {name: idx for idx, kind, name in commands if kind == "check"}

    def exec_mutant(mutant: tuple[str, str, str, str]) -> list[str]:
        mutant_name, target_check, old_snip, new_snip = mutant
        if old_snip not in als_src:
            return [f"Mutant `{mutant_name}` target snippet not found in {ALLOY_MODEL.name}"]
        mutated_src = als_src.replace(old_snip, new_snip, 1)
        with tempfile.TemporaryDirectory() as td:
            mut_als = Path(td) / ALLOY_MODEL.name
            mut_als.write_text(mutated_src, encoding="utf-8")
            idx = name_to_index[target_check]
            has_sol, err = run_alloy_command(java, jar, mut_als, idx, "check", target_check)
            if err is not None:
                return [f"Mutant `{mutant_name}` failed to execute: {err}"]
            if not has_sol:
                return [
                    f"Mutant `{mutant_name}` survived! Check `{target_check}` stayed UNSAT (possible vacuity)"
                ]
        return []

    with ThreadPoolExecutor(max_workers=8) as pool:
        for mut_errs in pool.map(exec_mutant, NEGATIVE_MUTANTS):
            errs.extend(mut_errs)

    if errs:
        for e in errs:
            print(f"ALLOY ERROR: {e}", file=sys.stderr)
        return 1

    elapsed = time.monotonic() - t0
    print(
        f"ALLOY 6.2.0 OK ({elapsed:.2f}s): "
        f"{len(checks_present)}/{len(REQUIRED_CHECKS)} checks UNSAT, "
        f"{len(runs_present)}/{len(REQUIRED_WITNESSES)} witnesses SAT, "
        f"{len(NEGATIVE_MUTANTS)}/{len(NEGATIVE_MUTANTS)} negative mutants killed, "
        f"Rust<->Alloy & Kani 1-to-1 sync verified."
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
