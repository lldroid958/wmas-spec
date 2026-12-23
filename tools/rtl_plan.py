#!/usr/bin/env python3
"""Compute per-target RTL input hashes and CI execution plan for spec-ci."""

from __future__ import annotations

import argparse
import ast
import hashlib
import json
import os
import re
import subprocess
import sys
from pathlib import Path

CACHE_VERSION = "v2"
DEFAULT_STRESS = "500"

PDF_TRIGGER_PREFIXES = ("spec/", "params/")
PDF_TRIGGER_FILES = {
    "tools/gen_attrs.py",
    "tools/params.py",
    "Makefile",
    ".github/workflows/ci.yml",
}

RTL_TRIGGER_PREFIXES = (
    "rtl/",
    "tb/",
    "reference/wmas_ref/",
    "reference/vectors/",
    "params/",
)
RTL_TRIGGER_FILES = {
    ".github/workflows/ci.yml",
    "tools/rtl_plan.py",
}


def _repo_root() -> Path:
    return Path(__file__).resolve().parent.parent


def _read_unwrapped_lines(mk_path: Path) -> list[str]:
    """Read Makefile lines with backslash continuations joined."""
    raw = mk_path.read_text(encoding="utf-8").splitlines()
    lines: list[str] = []
    buf = ""
    for line in raw:
        stripped = line.rstrip()
        if stripped.endswith("\\"):
            buf += stripped[:-1] + " "
        else:
            lines.append(buf + line)
            buf = ""
    if buf:
        lines.append(buf)
    return lines


def _resolve_mk_path(token: str, root: Path, tb_dir: Path) -> Path | None:
    """Resolve $(RTL_DIR)/... or $(CURDIR)/... tokens in tb/*.mk to repo paths."""
    cleaned = token.strip().strip('"').strip("'")
    if not cleaned or cleaned.startswith("$(") and "/" not in cleaned:
        return None
    cleaned = cleaned.replace("$(RTL_DIR)", str(root / "rtl"))
    cleaned = cleaned.replace("$(CURDIR)", str(tb_dir))
    p = Path(cleaned)
    if not p.is_absolute():
        p = tb_dir / p
    try:
        p = p.resolve()
    except OSError:
        return None
    return p if p.exists() and p.is_file() else None


def parse_mk_dependencies(mk_path: Path, root: Path) -> list[Path]:
    """Extract Verilog sources, cocotb test module, and generator scripts from tb/*.mk."""
    tb_dir = mk_path.parent
    deps: set[Path] = {mk_path.resolve()}
    lines = _read_unwrapped_lines(mk_path)

    for line in lines:
        s = line.strip()
        if not s or s.startswith("#"):
            continue
        m_vs = re.match(r"^VERILOG_SOURCES\s*[:+]?=\s*(.+)$", s)
        if m_vs:
            for tok in m_vs.group(1).split():
                resolved = _resolve_mk_path(tok, root, tb_dir)
                if resolved is not None:
                    deps.add(resolved)
            continue

        m_mod = re.match(r"^(?:MODULE|COCOTB_TEST_MODULES)\s*[:+]?=\s*(.+)$", s)
        if m_mod:
            for mod in m_mod.group(1).split():
                mod_py = (tb_dir / f"{mod}.py").resolve()
                if mod_py.exists():
                    deps.add(mod_py)
            continue

        for gen_match in re.findall(r"([A-Za-z0-9_./$()-]+\.py)", s):
            resolved = _resolve_mk_path(gen_match, root, tb_dir)
            if resolved is not None:
                deps.add(resolved)

    return sorted(deps)


def _resolve_py_module(module_name: str, root: Path, current_file: Path, level: int = 0) -> list[Path]:
    """Resolve a Python import target inside the repository to existing .py file(s)."""
    candidates: list[Path] = []
    if level > 0:
        base = current_file.parent
        for _ in range(level - 1):
            base = base.parent
        parts = module_name.split(".") if module_name else []
        candidates.append(base.joinpath(*parts))
    else:
        parts = module_name.split(".")
        if parts[0] == "wmas_ref":
            candidates.append((root / "reference").joinpath(*parts))
        elif parts[0] == "tools":
            candidates.append(root.joinpath(*parts))
        else:
            candidates.append((root / "tb").joinpath(*parts))
            candidates.append(current_file.parent.joinpath(*parts))

    found: list[Path] = []
    for cand in candidates:
        py_file = cand.with_suffix(".py")
        if py_file.is_file():
            found.append(py_file.resolve())
        init_file = cand / "__init__.py"
        if init_file.is_file():
            found.append(init_file.resolve())
    return found


def _expand_python_deps(initial_py: set[Path], root: Path) -> set[Path]:
    """Transitively collect repo Python imports, vector JSONs, and param YAMLs used by a target."""
    visited: set[Path] = set()
    queue: list[Path] = sorted(initial_py)
    extra_data: set[Path] = set()
    vectors_dir = root / "reference" / "vectors"
    params_dir = root / "params"
    tools_params = (root / "tools" / "params.py").resolve()
    root_resolved = root.resolve()

    while queue:
        py_path = queue.pop()
        if py_path in visited or not py_path.is_file():
            continue
        visited.add(py_path)
        try:
            source = py_path.read_text(encoding="utf-8")
            tree = ast.parse(source, filename=str(py_path))
        except (OSError, SyntaxError):
            continue

        for node in ast.walk(tree):
            if isinstance(node, ast.Import):
                for alias in node.names:
                    for dep in _resolve_py_module(alias.name, root, py_path):
                        if dep not in visited and dep.is_relative_to(root_resolved):
                            queue.append(dep)
            elif isinstance(node, ast.ImportFrom):
                mod = node.module or ""
                for dep in _resolve_py_module(mod, root, py_path, level=node.level):
                    if dep not in visited and dep.is_relative_to(root_resolved):
                        queue.append(dep)
                for alias in node.names:
                    if alias.name == "*":
                        continue
                    submod = f"{mod}.{alias.name}" if mod else alias.name
                    for dep in _resolve_py_module(submod, root, py_path, level=node.level):
                        if dep not in visited and dep.is_relative_to(root_resolved):
                            queue.append(dep)
            elif isinstance(node, ast.Constant) and isinstance(node.value, str):
                val = node.value.strip()
                if val.endswith(".json") and vectors_dir.is_dir():
                    vec = (vectors_dir / Path(val).name).resolve()
                    if vec.is_file():
                        extra_data.add(vec)
                elif val.endswith(".yaml") and params_dir.is_dir():
                    prm = (params_dir / Path(val).name).resolve()
                    if prm.is_file():
                        extra_data.add(prm)

    if tools_params in visited and params_dir.is_dir():
        extra_data.update(p.resolve() for p in params_dir.glob("*.yaml") if p.is_file())

    return visited | extra_data


def _expand_verilog_includes(initial_sv: set[Path], root: Path) -> set[Path]:
    """Transitively collect local `include files referenced by Verilog/SystemVerilog sources."""
    visited: set[Path] = set()
    queue: list[Path] = sorted(initial_sv)
    search_dirs = (root / "rtl", root / "tb")
    root_resolved = root.resolve()

    while queue:
        sv_path = queue.pop()
        if sv_path in visited or not sv_path.is_file():
            continue
        visited.add(sv_path)
        try:
            text = sv_path.read_text(encoding="utf-8", errors="ignore")
        except OSError:
            continue
        for inc in re.findall(r'`include\s+"([^"]+)"', text):
            for base in (sv_path.parent, *search_dirs):
                cand = (base / inc).resolve()
                if cand.is_file() and cand.is_relative_to(root_resolved) and cand not in visited:
                    queue.append(cand)
                    break
    return visited


def _shared_rtl_deps(root: Path) -> list[Path]:
    """Workflow and planner files affecting all RTL targets."""
    shared: list[Path] = []
    for rel_file in (".github/workflows/ci.yml", "tools/rtl_plan.py"):
        f = root / rel_file
        if f.is_file():
            shared.append(f.resolve())
    return sorted(set(shared))


def target_dependencies(
    mk_path: Path,
    root: Path,
    shared_deps: list[Path] | None = None,
) -> list[Path]:
    """Return all repo files that affect one RTL target (MK, SV, Python, data, workflow)."""
    direct = set(parse_mk_dependencies(mk_path, root))
    py_files = {p for p in direct if p.suffix == ".py"}
    sv_files = {p for p in direct if p.suffix in (".sv", ".svh", ".v", ".vh")}
    expanded_py = _expand_python_deps(py_files, root)
    expanded_sv = _expand_verilog_includes(sv_files, root)
    shared = set(shared_deps if shared_deps is not None else _shared_rtl_deps(root))
    return sorted(direct | expanded_py | expanded_sv | shared)


def compute_target_hash(
    target: str,
    mk_path: Path,
    root: Path,
    shared_deps: list[Path],
    stress: str = DEFAULT_STRESS,
) -> str:
    """Compute a deterministic 16-char SHA-256 hex digest for one RTL target."""
    h = hashlib.sha256()
    h.update(f"cache_version={CACHE_VERSION}\ntarget={target}\nstress={stress}\n".encode("utf-8"))
    all_files = target_dependencies(mk_path, root, shared_deps=shared_deps)
    for path in all_files:
        rel = path.relative_to(root.resolve()).as_posix()
        h.update(f"FILE:{rel}\n".encode("utf-8"))
        h.update(path.read_bytes().replace(b"\r\n", b"\n"))
        h.update(b"\n")
    return h.hexdigest()[:16]


def discover_targets(root: Path, stress: str = DEFAULT_STRESS) -> list[dict[str, str]]:
    """Return sorted list of {target, cache_key, hash} dicts for every tb/*.mk."""
    tb_dir = root / "tb"
    shared = _shared_rtl_deps(root)
    targets: list[dict[str, str]] = []
    for mk_path in sorted(tb_dir.glob("*.mk")):
        target = mk_path.stem
        digest = compute_target_hash(target, mk_path, root, shared, stress=stress)
        targets.append(
            {
                "target": target,
                "hash": digest,
                "cache_key": f"rtl-{target}-{digest}",
            }
        )
    return targets


def _git_changed_files(root: Path, base_ref: str) -> list[str] | None:
    """Return changed repo-relative paths against base_ref, or None if unavailable."""
    try:
        res = subprocess.run(
            ["git", "diff", "--name-only", f"{base_ref}...HEAD"],
            cwd=root,
            capture_output=True,
            text=True,
            check=True,
        )
        return [line.strip() for line in res.stdout.splitlines() if line.strip()]
    except (subprocess.CalledProcessError, OSError):
        return None


def should_run_rtl(changed_files: list[str] | None, force_all: bool) -> bool:
    if force_all or changed_files is None:
        return True
    return any(
        f in RTL_TRIGGER_FILES or f.startswith(RTL_TRIGGER_PREFIXES)
        for f in changed_files
    )


def should_run_pdf(changed_files: list[str] | None, force_all: bool) -> bool:
    if force_all or changed_files is None:
        return True
    return any(
        f in PDF_TRIGGER_FILES or f.startswith(PDF_TRIGGER_PREFIXES)
        for f in changed_files
    )


def build_plan(
    root: Path,
    *,
    event_name: str = "pull_request",
    base_ref: str = "origin/main",
    force_all: bool = False,
    stress: str = DEFAULT_STRESS,
    changed_files: list[str] | None = None,
) -> dict[str, object]:
    """Build the CI plan dictionary."""
    full_event = force_all or event_name in ("push", "schedule", "workflow_dispatch")
    if changed_files is None and not full_event:
        changed_files = _git_changed_files(root, base_ref)

    run_rtl = True if full_event else should_run_rtl(changed_files, force_all=False)
    run_pdf = True if full_event else should_run_pdf(changed_files, force_all=False)
    targets = discover_targets(root, stress=stress)

    return {
        "run_rtl": run_rtl,
        "run_pdf": run_pdf,
        "force_all": force_all,
        "stress": stress,
        "targets": targets,
    }


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Generate RTL CI matrix & cache keys.")
    parser.add_argument("--event", default=os.environ.get("GITHUB_EVENT_NAME", "pull_request"))
    parser.add_argument("--base-ref", default="origin/main")
    parser.add_argument("--force-all", action="store_true")
    parser.add_argument("--stress", default=DEFAULT_STRESS)
    parser.add_argument("--github-output", default=os.environ.get("GITHUB_OUTPUT", ""))
    args = parser.parse_args(argv)

    plan = build_plan(
        _repo_root(),
        event_name=args.event,
        base_ref=args.base_ref,
        force_all=args.force_all,
        stress=args.stress,
    )

    if args.github_output:
        out_path = Path(args.github_output)
        with out_path.open("a", encoding="utf-8") as fh:
            fh.write(f"run_rtl={'true' if plan['run_rtl'] else 'false'}\n")
            fh.write(f"run_pdf={'true' if plan['run_pdf'] else 'false'}\n")
            fh.write(f"matrix={json.dumps({'include': plan['targets']})}\n")

    print(json.dumps(plan, indent=2))
    return 0


if __name__ == "__main__":
    sys.exit(main())
