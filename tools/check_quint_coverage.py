#!/usr/bin/env python3
"""HYP-10 Quint-ITF Coverage & Zero-Wildcard Replay Gate.

Runs `cargo llvm-cov -p miser --tests -- '*itf*'` and enforces:
1. >= 90.0% line coverage across every Quint-modeled module in `crates/miser/src/`
   (`timer.rs`, `lease.rs`, `table.rs`, `scavenge.rs`).
2. Zero `_ =>` wildcard catch-all arms on action dispatchers in
   `crates/miser/tests/*_itf_conformance.rs`, and presence of `assert_vars` +
   `assert_all_actions_covered` + `ExpectStep` in every conformance suite.
"""

from __future__ import annotations

import json
import re
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
COV_OUT = Path("/tmp/miser_itf_cov.json")

MIN_LINE_COVERAGE = 90.0
REQUIRED_MODULES = (
    "crates/miser/src/timer.rs",
    "crates/miser/src/lease.rs",
    "crates/miser/src/table.rs",
    "crates/miser/src/scavenge.rs",
)

CONFORMANCE_TESTS = (
    "crates/miser/tests/deadline_slot_itf_conformance.rs",
    "crates/miser/tests/window_lease_itf_conformance.rs",
    "crates/miser/tests/bounded_table_itf_conformance.rs",
    "crates/miser/tests/volatile_sleep_poll_itf_conformance.rs",
    "crates/miser/tests/hypnos_ble_adc_scavenging_itf_conformance.rs",
    "crates/miser/tests/clock_tier_rendezvous_itf_conformance.rs",
)


def check_conformance_hygiene() -> list[str]:
    errors: list[str] = []
    wildcard_re = re.compile(r"^\s*_\s*=>", re.MULTILINE)

    for rel in CONFORMANCE_TESTS:
        path = ROOT / rel
        if not path.exists():
            errors.append(f"missing ITF conformance test: {rel}")
            continue
        text = path.read_text(encoding="utf-8")
        if wildcard_re.search(text):
            errors.append(f"{rel}: contains forbidden `_ =>` wildcard arm")
        for req in ("assert_vars", "assert_all_actions_covered", "ExpectStep::new"):
            if req not in text:
                errors.append(f"{rel}: missing required strict replay check `{req}`")
    return errors


def run_llvm_cov() -> dict[str, tuple[int, int, float]]:
    if COV_OUT.exists():
        COV_OUT.unlink()

    cmd = [
        "cargo",
        "llvm-cov",
        "-p",
        "miser",
        "--test",
        "deadline_slot_itf_conformance",
        "--test",
        "window_lease_itf_conformance",
        "--test",
        "bounded_table_itf_conformance",
        "--test",
        "volatile_sleep_poll_itf_conformance",
        "--test",
        "hypnos_ble_adc_scavenging_itf_conformance",
        "--test",
        "clock_tier_rendezvous_itf_conformance",
        "--json",
        "--summary-only",
        "--output-path",
        str(COV_OUT),
    ]
    res = subprocess.run(cmd, cwd=ROOT, capture_output=True, text=True)
    if res.returncode != 0:
        sys.stderr.write(res.stdout[-2000:])
        sys.stderr.write(res.stderr[-2000:])
        raise RuntimeError(f"`{' '.join(cmd)}` failed with exit code {res.returncode}")

    data = json.loads(COV_OUT.read_text(encoding="utf-8"))
    files = data["data"][0]["files"]
    by_rel: dict[str, tuple[int, int, float]] = {}
    for entry in files:
        fpath = Path(entry["filename"]).resolve()
        try:
            rel = str(fpath.relative_to(ROOT))
        except ValueError:
            continue
        lines = entry["summary"]["lines"]
        covered = int(lines["covered"])
        count = int(lines["count"])
        pct = float(lines["percent"])
        by_rel[rel] = (covered, count, pct)
    return by_rel


def main() -> int:
    errors = check_conformance_hygiene()
    cov = run_llvm_cov()

    print("Quint-ITF line coverage (5 zero-wildcard ITF conformance suites):")
    for rel in REQUIRED_MODULES:
        if rel not in cov:
            errors.append(f"{rel}: missing from llvm-cov report")
            continue
        covered, total, pct = cov[rel]
        status = "OK" if pct >= MIN_LINE_COVERAGE else "BELOW_FLOOR"
        print(f"  {rel:<32} {covered:4d}/{total:<4d} ({pct:6.2f}%) [{status}]")
        if pct < MIN_LINE_COVERAGE:
            errors.append(
                f"{rel}: line coverage {pct:.2f}% < required {MIN_LINE_COVERAGE:.1f}%"
            )

    if errors:
        print("\nQUINT COVERAGE GATE FAILED:", file=sys.stderr)
        for err in errors:
            print(f"  - {err}", file=sys.stderr)
        return 1

    print(
        f"\nQUINT COVERAGE OK: {len(REQUIRED_MODULES)}/{len(REQUIRED_MODULES)} modules "
        f">= {MIN_LINE_COVERAGE:.1f}% line coverage, {len(CONFORMANCE_TESTS)}/{len(CONFORMANCE_TESTS)} "
        "zero-wildcard ITF suites verified."
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
