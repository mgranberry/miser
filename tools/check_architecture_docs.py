#!/usr/bin/env python3
"""Mechanical drift gate for root and per-crate AGENTS.md, ARCHITECTURE.md, and README.md in `miser`."""

from __future__ import annotations

import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
MD_LINK_RE = re.compile(r"\[[^\]]+\]\(([^)]+)\)")
MERMAID_BLOCK_RE = re.compile(r"```mermaid\s+([\s\S]*?)```")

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


def main() -> int:
    errs: list[str] = []
    for name in ("AGENTS.md", "ARCHITECTURE.md", "README.md"):
        p = ROOT / name
        if not p.is_file():
            errs.append(f"missing `{name}`")
        elif name != "ARCHITECTURE.md":
            errs.extend(check_links(p, p.read_text(encoding="utf-8")))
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
            errs.extend(check_links(agents, agents.read_text(encoding="utf-8")))
        errs.extend(check_arch_doc(crate_dir / "ARCHITECTURE.md", crate_dir))

    if errs:
        for e in errs:
            print(f"ARCH DOC ERROR: {e}", file=sys.stderr)
        return 1
    print(f"ARCHITECTURE DOCS OK: {ROOT} ({len(crate_dirs)} crates)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
