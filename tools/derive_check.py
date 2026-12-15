#!/usr/bin/env python3
"""Recompute every derived number in params/reconciliation.yaml and fail on mismatch."""
import math, os, sys
from fractions import Fraction
import yaml
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from params import ROOT, load_params

SAFE = {"sum": sum, "abs": abs, "min": min, "max": max, "floor": math.floor,
        "ceil": math.ceil, "log10": math.log10, "log2": math.log2, "round": round}


def main() -> int:
    ns = {k: v["value"] for k, v in load_params().items()}
    spec = yaml.safe_load(open(os.path.join(ROOT, "params", "reconciliation.yaml"), encoding="utf-8"))
    failed = warned = 0
    for c in spec["checks"]:
        try:
            got = eval(c["expr"], {"__builtins__": {}}, {**SAFE, **ns})  # trusted, repo-local input
        except Exception as e:  # noqa: BLE001
            print(f"ERROR {c['id']}: {c['expr']} -> {e}")
            failed += 1
            continue
        exp, tol = c["expect"], float(c.get("tol", 0))
        ok = (got is exp or got == exp) if isinstance(exp, bool) else abs(float(got) - float(exp)) <= tol
        # if the check names the stored parameter it reconciles, that stored value must agree too
        ref = c.get("ref")
        if ok and isinstance(ref, str) and ref in ns and not isinstance(exp, bool):
            ok = abs(float(ns[ref]) - float(exp)) <= max(tol, 1e-12)
            if not ok:
                got = f"{got} (stored {ref} = {ns[ref]})"
        if ok:
            print(f"ok    {c['id']}")
        elif c.get("known_issue"):
            warned += 1
            print(f"WARN  {c['id']}: {c['expr']} = {got}, expected {exp}\n      known issue: {' '.join(c['known_issue'].split())}")
        else:
            failed += 1
            print(f"FAIL  {c['id']}: {c['expr']} = {got}, expected {exp}")
    print(f"\n{len(spec['checks'])} checks, {failed} failed, {warned} known-issue warnings")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
