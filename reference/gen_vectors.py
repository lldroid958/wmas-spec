#!/usr/bin/env python3
"""Deterministically (re)generate golden vectors under reference/vectors/. Never hand-edit the output."""
import json, os, sys
from fractions import Fraction
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from wmas_ref import band0_bfp as b0

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "vectors")


def boundary_vectors():
    """For every exponent e: peaks just inside and just outside its selection boundary."""
    rows = []
    for e in range(b0.E_MIN, b0.E_MAX + 1):
        top = (b0.PCM_MAX << b0.OFFSET) >> e            # largest peak still selecting >= e
        for peak in sorted({max(top - 1, 0), top, top + 1}):
            for sign in (1, -1):
                x = [sign * peak, 0, 0, 0, 0, 0]
                ee, q = b0.encode(x)
                rows.append({"x": x, "e_b": ee, "q": q,
                             "x_hat": [str(v) for v in b0.decode(ee, q)]})
    for x in ([0] * 6, [1] * 6, [2**24 - 2] + [0] * 5, [-(2**24)] + [0] * 5):
        ee, q = b0.encode(x)
        rows.append({"x": x, "e_b": ee, "q": q, "x_hat": [str(v) for v in b0.decode(ee, q)]})
    return rows


def main():
    os.makedirs(OUT, exist_ok=True)
    doc = {"model": "band0_bfp", "rounding": b0.ROUNDING, "dither": "none (GAP-3)",
           "vectors": boundary_vectors()}
    with open(os.path.join(OUT, "band0_bfp_boundaries.json"), "w", encoding="utf-8") as f:
        json.dump(doc, f, indent=1, sort_keys=True)
        f.write("\n")
    print(f"wrote {len(doc['vectors'])} vectors")


if __name__ == "__main__":
    main()
