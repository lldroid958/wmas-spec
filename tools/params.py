"""Load params/*.yaml and params/*.csv into one flat, uniquely-named namespace."""
from __future__ import annotations
import csv, glob, os
from fractions import Fraction
import yaml

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SKIP = {"reconciliation.yaml"}


def _coerce(entry):
    v = entry["value"]
    if isinstance(v, str) and "/" in v and entry.get("unit") == "ratio":
        n, d = v.split("/")
        return Fraction(int(n), int(d))
    return v


def load_params(root: str = ROOT) -> dict:
    """Return {name: {'value', 'unit', 'spec', 'file'}}.  Raises on duplicate names."""
    out: dict = {}
    for path in sorted(glob.glob(os.path.join(root, "params", "*.yaml"))):
        fn = os.path.basename(path)
        if fn in SKIP:
            continue
        with open(path, encoding="utf-8") as f:
            doc = yaml.safe_load(f) or {}
        for name, entry in doc.items():
            if not isinstance(entry, dict) or "value" not in entry:
                raise ValueError(f"{fn}: '{name}' must be a mapping with a 'value' key")
            if name in out:
                raise ValueError(f"duplicate parameter '{name}' in {fn} and {out[name]['file']}")
            out[name] = {**entry, "value": _coerce(entry), "file": fn}
    return out


def numeric_leaves(root: str = ROOT) -> set[float]:
    """Every numeric scalar stored in params/*.yaml (incl. expectations) and params/*.csv."""
    vals: set[float] = set()

    def walk(x):
        if isinstance(x, bool):
            return
        if isinstance(x, (int, float)):
            vals.add(float(x))
        elif isinstance(x, Fraction):
            vals.add(float(x))
        elif isinstance(x, (list, tuple)):
            for y in x:
                walk(y)
        elif isinstance(x, dict):
            for y in x.values():
                walk(y)

    for p in load_params(root).values():
        walk(p["value"])
    rec = os.path.join(root, "params", "reconciliation.yaml")
    if os.path.exists(rec):
        for c in yaml.safe_load(open(rec, encoding="utf-8"))["checks"]:
            walk(c.get("expect"))
    for path in glob.glob(os.path.join(root, "params", "*.csv")):
        with open(path, encoding="utf-8") as f:
            for row in csv.DictReader(f):
                for cell in row.values():
                    for tok in str(cell).replace("~", "").split("-"):
                        try:
                            vals.add(float(tok))
                        except ValueError:
                            pass
    return vals
