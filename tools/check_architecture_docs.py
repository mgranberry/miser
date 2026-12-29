#!/usr/bin/env python3
"""Mechanical drift gate for root and per-crate AGENTS.md, ARCHITECTURE.md, and README.md in `miser`."""

from __future__ import annotations

import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
MD_LINK_RE = re.compile(r"\[[^\]]+\]\(([^)]+)\)")
MERMAID_BLOCK_RE = re.compile(r"```mermaid\s+([\s\S]*?)```")
FP_TOKEN_RE = re.compile(
    r"\bf(?:32|64)\b|"
    # Exclude chained tuple fields (pair.0.1), allow range endpoints (0..1.5).
    r"(?:(?<!\.)|(?<=\.\.))\b[0-9][0-9_]*(?:"
    r"\.[0-9][0-9_]*(?:[eE][+-]?[0-9_]+)?(?:f32|f64)?\b|"
    r"[eE][+-]?[0-9_]+(?:f32|f64)?\b|f(?:32|64)\b|"
    r"\.(?![.\w]))"
)

REQUIRED_HEADINGS: tuple[tuple[str, re.Pattern[str]], ...] = (
    ("Ownership registry heading", re.compile(r"^##+\s+.*Ownership", re.I | re.M)),
    ("Architecture diagram heading", re.compile(r"^##+\s+.*Architecture Diagram", re.I | re.M)),
    ("Stateful lifecycles heading", re.compile(r"^##+\s+.*(?:Lifecycle|Transition)", re.I | re.M)),
    ("Invariants & verification heading", re.compile(r"^##+\s+.*(?:Invariant|Verification)", re.I | re.M)),
)


def check_links(md_path: Path, text: str) -> list[str]:
    errs: list[str] = []
    label = md_path.relative_to(ROOT).as_posix()
    stripped = re.sub(r"```[\s\S]*?```", "", text)
    for raw in MD_LINK_RE.findall(stripped):
        target = raw.strip()
        if not target or target.startswith(("#", "http://", "https://", "mailto:")):
            continue
        if target.startswith("file://"):
            errs.append(f"{label}: use repo-relative link instead of file:// ({target})")
            continue
        path_part = target.split("#", 1)[0]
        if path_part and not (md_path.parent / path_part).resolve().exists():
            errs.append(f"{label}: broken local link `{raw}`")
    return errs


def check_arch_doc(arch_path: Path, crate_dir: Path | None) -> list[str]:
    errs: list[str] = []
    label = arch_path.relative_to(ROOT).as_posix()
    if not arch_path.is_file():
        return [f"missing `{label}`"]
    arch = arch_path.read_text(encoding="utf-8")
    errs.extend(check_links(arch_path, arch))
    for heading_label, pat in REQUIRED_HEADINGS:
        if not pat.search(arch):
            errs.append(f"{label}: missing {heading_label}")
    if "single source of truth" not in arch.lower():
        errs.append(f"{label}: missing Single Source of Truth statement")
    if "gaps" not in arch.lower():
        errs.append(f"{label}: invariants table must include honest Gaps column")
    if not MERMAID_BLOCK_RE.findall(arch):
        errs.append(f"{label}: missing ```mermaid diagram")

    if crate_dir is not None:
        for rs in sorted((crate_dir / "src").glob("*.rs")):
            rel = rs.relative_to(crate_dir).as_posix()
            if rel not in arch:
                errs.append(f"{label}: unregistered source module `{rel}`")
    return errs


REQUIRED_AGENTS_SYMBOLS: tuple[str, ...] = (
    "DeadlineSlot",
    "ArmedTimerGuard",
    "WindowLease",
    "LeaseSlot",
    "BoundedTable",
    "BoundedSet",
    "SleepHold",
    "VolatileState",
    "ScavengeSession",
    "LatchedSleepLock",
)
RETIRED_SYMBOLS: tuple[str, ...] = ("ObligationTimer",)


def check_agents_sync(agents_path: Path, text: str) -> list[str]:
    errs: list[str] = []
    label = agents_path.relative_to(ROOT).as_posix()
    for sym in REQUIRED_AGENTS_SYMBOLS:
        if sym not in text:
            errs.append(f"{label}: missing required primitive symbol `{sym}`")
    return errs


def check_retired_symbols(md_path: Path, text: str) -> list[str]:
    errs: list[str] = []
    label = md_path.relative_to(ROOT).as_posix()
    for sym in RETIRED_SYMBOLS:
        if sym in text and f"superseded `{sym}`" not in text:
            errs.append(f"{label}: stale reference to retired symbol `{sym}`")
    return errs


def strip_rust_comments_and_strings(src: str) -> str:
    """Replace Rust comments and string/char literals with spaces while preserving line numbers."""
    out: list[str] = []
    n = len(src)
    i = 0
    while i < n:
        ch = src[i]
        nxt = src[i + 1] if i + 1 < n else ""
        if ch == "/" and nxt == "/":
            while i < n and src[i] != "\n":
                out.append(" ")
                i += 1
            continue
        if ch == "/" and nxt == "*":
            depth = 1
            out.extend((" ", " "))
            i += 2
            while i < n and depth > 0:
                if src[i] == "/" and i + 1 < n and src[i + 1] == "*":
                    depth += 1
                    out.extend((" ", " "))
                    i += 2
                elif src[i] == "*" and i + 1 < n and src[i + 1] == "/":
                    depth -= 1
                    out.extend((" ", " "))
                    i += 2
                else:
                    out.append("\n" if src[i] == "\n" else " ")
                    i += 1
            continue
        if ch in ("r", "b") and (
            (ch == "r" and nxt in ('"', "#"))
            or (ch == "b" and nxt == "r" and i + 2 < n and src[i + 2] in ('"', "#"))
        ):
            j = i + (2 if ch == "b" else 1)
            hashes = 0
            while j < n and src[j] == "#":
                hashes += 1
                j += 1
            if j < n and src[j] == '"':
                end_pat = '"' + ("#" * hashes)
                end_idx = src.find(end_pat, j + 1)
                stop = n if end_idx == -1 else end_idx + len(end_pat)
                for k in range(i, stop):
                    out.append("\n" if src[k] == "\n" else " ")
                i = stop
                continue
        if ch == '"':
            out.append(" ")
            i += 1
            while i < n:
                if src[i] == "\\" and i + 1 < n:
                    out.extend((" ", "\n" if src[i + 1] == "\n" else " "))
                    i += 2
                elif src[i] == '"':
                    out.append(" ")
                    i += 1
                    break
                else:
                    out.append("\n" if src[i] == "\n" else " ")
                    i += 1
            continue
        out.append(ch)
        i += 1
    return "".join(out)


def check_no_fp(crate_dir: Path) -> list[str]:
    errs: list[str] = []
    cargo_toml = crate_dir / "Cargo.toml"
    cargo_txt = cargo_toml.read_text(encoding="utf-8")
    if 'float_arithmetic = "deny"' not in cargo_txt:
        errs.append(
            f"{cargo_toml.relative_to(ROOT).as_posix()}: missing `float_arithmetic = \"deny\"` in [lints.clippy]"
        )
    for rs in sorted((crate_dir / "src").rglob("*.rs")):
        cleaned = strip_rust_comments_and_strings(rs.read_text(encoding="utf-8"))
        for lineno, line in enumerate(cleaned.splitlines(), start=1):
            m = FP_TOKEN_RE.search(line)
            if m:
                rel = rs.relative_to(ROOT).as_posix()
                errs.append(
                    f"{rel}:{lineno}: forbidden floating-point token `{m.group(0)}` (repo is fixed-point / no-FP)"
                )
    return errs


def main() -> int:
    errs: list[str] = []
    for name in ("AGENTS.md", "ARCHITECTURE.md", "README.md"):
        p = ROOT / name
        if not p.is_file():
            errs.append(f"missing `{name}`")
        else:
            txt = p.read_text(encoding="utf-8")
            if name != "ARCHITECTURE.md":
                errs.extend(check_links(p, txt))
            errs.extend(check_retired_symbols(p, txt))
            if name == "AGENTS.md":
                errs.extend(check_agents_sync(p, txt))
    errs.extend(check_arch_doc(ROOT / "ARCHITECTURE.md", None))

    root_arch = (ROOT / "ARCHITECTURE.md").read_text(encoding="utf-8") if (ROOT / "ARCHITECTURE.md").is_file() else ""
    crate_dirs = sorted(p for p in (ROOT / "crates").iterdir() if p.is_dir() and (p / "Cargo.toml").is_file())
    if not crate_dirs:
        errs.append("no crates found under `crates/`")
    for crate_dir in crate_dirs:
        rel_crate = crate_dir.relative_to(ROOT).as_posix()
        if rel_crate not in root_arch:
            errs.append(f"ARCHITECTURE.md: missing workspace crate `{rel_crate}`")
        agents = crate_dir / "AGENTS.md"
        if not agents.is_file():
            errs.append(f"missing `{agents.relative_to(ROOT).as_posix()}`")
        else:
            txt = agents.read_text(encoding="utf-8")
            errs.extend(check_links(agents, txt))
            errs.extend(check_retired_symbols(agents, txt))
            if crate_dir.name == "miser":
                errs.extend(check_agents_sync(agents, txt))
        arch = crate_dir / "ARCHITECTURE.md"
        errs.extend(check_arch_doc(arch, crate_dir))
        if arch.is_file():
            errs.extend(check_retired_symbols(arch, arch.read_text(encoding="utf-8")))
        errs.extend(check_no_fp(crate_dir))

    if errs:
        for e in errs:
            print(f"ARCH DOC ERROR: {e}", file=sys.stderr)
        return 1
    print(f"ARCHITECTURE DOCS OK: {ROOT} ({len(crate_dirs)} crates)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
