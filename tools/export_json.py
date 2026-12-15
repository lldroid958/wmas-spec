#!/usr/bin/env python3
"""JSON interchange export of params/ (GENERATED; never hand-edited, never committed)."""
import hashlib, json, os, sys
from fractions import Fraction
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from params import ROOT, load_params


def plain(v):
    if isinstance(v, Fraction):
        return {"num": v.numerator, "den": v.denominator}
    return v


def main():
    params = {k: {**{a: plain(b) for a, b in p.items() if a != "file"}, "file": p["file"]}
              for k, p in load_params().items()}
    h = hashlib.sha256(json.dumps(params, sort_keys=True).encode()).hexdigest()
    out = os.path.join(ROOT, "build", "export")
    os.makedirs(out, exist_ok=True)
    doc = {"_generated": "tools/export_json.py - do not edit", "params_sha256": h, "params": params}
    json.dump(doc, open(os.path.join(out, "params.json"), "w"), indent=1, sort_keys=True)
    print("build/export/params.json", h[:12])


if __name__ == "__main__":
    main()
