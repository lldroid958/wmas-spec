"""List verification owners, run preflight, or replay one registered shard."""
import argparse
import importlib.metadata
import json
import os
from pathlib import Path
import re
import subprocess
import sys
import unittest

import rtl_plan

ROOT = Path(__file__).resolve().parents[1]
LEDGER = ROOT / "docs/verification-ledger.md"


def registry():
    rows = {}
    for line in LEDGER.read_text(encoding="utf-8").splitlines():
        if not line.startswith("| rtl:"):
            continue
        shard, engine, owner, inputs = [x.strip() for x in line.strip("|").split("|")]
        if shard in rows or not re.fullmatch(r"rtl:[a-z0-9_]+", shard):
            raise ValueError(f"Invalid or duplicate shard {shard}")
        paths = set(inputs.split()) | {owner}
        if engine in ("cocotb", "verilator"):
            mk = ROOT / "tb" / (shard[4:] + ".mk")
            deps = rtl_plan.parse_mk_dependencies(mk, ROOT)
            if ROOT / owner not in deps:
                raise ValueError(f"{shard} does not own {owner}")
            paths.update(p.relative_to(ROOT).as_posix() for p in deps)
        elif engine not in ("icarus", "tcl"):
            raise ValueError(f"Unknown engine {engine}")
        for path in paths:
            if not (ROOT / path).is_file():
                raise ValueError(f"{shard} missing {path}")
        rows[shard] = (engine, owner, paths)
    return rows


def preflight(rows):
    if sys.platform == "win32":
        versions = (sys.version.split()[0], importlib.metadata.version("numpy"),
                    importlib.metadata.version("PyYAML"))
        if versions != ("3.14.4", "2.5.5", "6.0.5"):
            raise ValueError(f"Wrong Windows environment {versions}. See docs/18-verification-toolchain.md")
    expected = {p.stem for p in (ROOT / "tb").glob("*.mk")}
    registered = {s[4:] for s, (engine, _, _) in rows.items() if engine in ("cocotb", "verilator")}
    tests = {p.relative_to(ROOT).as_posix() for p in (ROOT / "tb").glob("test_*.py")}
    owners = {owner for _, owner, _ in rows.values()}
    if expected != registered or tests != owners:
        raise ValueError(f"Update ledger: {expected ^ registered}, {tests ^ owners}")
    if subprocess.check_output(["git", "ls-files", "*.sby"], cwd=ROOT):
        raise ValueError("Register formal jobs and add full PR execution before introducing proofs")


def quick(rows):
    preflight(rows)
    for folder, pattern in (("tools", "test_verify*.py"), ("reference/tests", "test_rtl_plan.py")):
        subprocess.run([sys.executable, "-m", "unittest", "discover", "-s", folder,
                        "-p", pattern], cwd=ROOT, check=True)
    print(f"Quick gate passed for {len(rows)} registered shards. No simulations run.")


SHARED_DEPS = {"tb/Makefile", "tb/simulator.py", "tb/results.py", "tb/conftest.py",
               "tools/verify.py", "tools/rtl_plan.py", "tools/gcp_verify.py"}


def select_changed(rows, paths, expected):
    """Require exact confirmation of a non-empty, scoped Verilator selection."""
    eligible = {s for s, (engine, _, _) in rows.items() if engine == "verilator"}
    selected = set()
    for path in paths:
        if not path.startswith(("rtl/", "tb/")) or path in SHARED_DEPS:
            raise ValueError(f"Shared or out-of-scope change: {path}")
        owners = {s for s, (_, _, deps) in rows.items() if path in deps}
        if not owners or not owners <= eligible:
            raise ValueError(f"Unknown or mixed simulator ownership: {path}")
        selected.update(owners)
    if not selected or selected != expected or (len(selected) > 1 and selected == eligible):
        raise ValueError(f"Empty, unconfirmed or blanket selection: {sorted(selected)}")
    return sorted(selected)


def changed(rows):
    base = os.environ.get("WMAS_BASE", "")
    expected = set(os.environ.get("WMAS_EXPECT", "").split())
    if not re.fullmatch("[0-9a-f]{40}", base) or not expected:
        raise ValueError("Set WMAS_BASE to a full ancestor SHA and WMAS_EXPECT to the reviewed shard list")
    if subprocess.check_output(["git", "status", "--porcelain"], cwd=ROOT):
        raise ValueError("Changed replay requires a clean committed checkout")
    subprocess.run(["git", "merge-base", "--is-ancestor", base, "HEAD"], cwd=ROOT, check=True)
    diff = subprocess.check_output(["git", "diff", "--no-renames", "--name-only", "-z",
                                    base, "HEAD"], cwd=ROOT)
    paths = diff.decode().rstrip("\0").split("\0") if diff else []
    return select_changed(rows, paths, expected)


def replay(name, row):
    engine, owner, _ = row
    if engine in ("cocotb", "verilator"):
        sim = "icarus" if engine == "cocotb" else "verilator"
        return subprocess.call(["make", "-C", "tb", name[4:], "STRESS=500", "SIM=" + sim], cwd=ROOT)
    suite = unittest.defaultTestLoader.discover(str(ROOT / "tb"), pattern=Path(owner).name)
    result = unittest.TextTestRunner(verbosity=2).run(suite)
    return int(not result.wasSuccessful() or not result.testsRun or bool(result.skipped))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(required=True, dest="action")
    commands.add_parser("list").add_argument("--standalone", action="store_true")
    check = commands.add_parser("check")
    mode = check.add_mutually_exclusive_group(required=True)
    mode.add_argument("--level", choices=["quick"])
    mode.add_argument("--changed", action="store_true")
    mode.add_argument("shard", nargs="?")
    args = parser.parse_args()
    rows = registry()
    if args.action == "list":
        if args.standalone:
            print(json.dumps([name[4:] for name, row in rows.items() if row[0] in ("icarus", "tcl")]))
            return 0
        for name, (engine, owner, paths) in sorted(rows.items()):
            related = [s for s, (_, _, deps) in rows.items() if s != name and paths & deps]
            print(name, engine, "owner", owner, "inputs", *sorted(paths - {owner}),
                  "related", *sorted(related))
        print("Ledger:", LEDGER)
    elif args.level:
        quick(rows)
    elif args.changed:
        selection = changed(rows)
        print("Verified affected shards:", *selection, flush=True)
        for name in selection:
            code = replay(name, rows[name])
            if code:
                return code
    elif args.shard in rows:
        return replay(args.shard, rows[args.shard])
    else:
        parser.error("Expected one registered shard. See verify.py list.")
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except (OSError, ValueError, subprocess.CalledProcessError) as error:
        sys.exit(str(error))
