#!/usr/bin/env python3
"""Deterministically (re)generate golden vectors under reference/vectors/. Never hand-edit the output."""
import json, os, sys
from fractions import Fraction
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from wmas_ref import band0_bfp as b0
from wmas_ref import tpdf_prng as tp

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


def tpdf_vectors():
    """Bit-exact Band 0 dithered vectors across e_b = 0..15 using normative xorshift32 upper-16 Q16 PRNG."""
    rng = tp.TpdfPrng(
        seed=tp.TPDF_BASE_SEED,
        stream_id=0,
        width_bits=tp.TPDF_WIDTH_BITS,
        warmup_draws=tp.TPDF_WARMUP_DRAWS,
    )
    rows = []
    for e_target in range(b0.E_MIN, b0.E_MAX + 1):
        amp = int((b0.PCM_MAX * 0.9) * (2 ** (b0.OFFSET - e_target)))
        x = [amp if k % 2 == 0 else -(amp // 2) for k in range(6)]
        dither = [rng.tpdf_fraction() for _ in range(6)]
        ee, q = b0.encode(x, dither=dither)
        rows.append({
            "x": x,
            "dither": [str(d) for d in dither],
            "e_b": ee,
            "q": q,
            "x_hat": [str(v) for v in b0.decode(ee, q)],
        })
    return rows


def main():
    os.makedirs(OUT, exist_ok=True)
    doc = {"model": "band0_bfp", "rounding": b0.ROUNDING, "dither": "none (zero-dither boundaries)",
           "vectors": boundary_vectors()}
    with open(os.path.join(OUT, "band0_bfp_boundaries.json"), "w", encoding="utf-8") as f:
        json.dump(doc, f, indent=1, sort_keys=True)
        f.write("\n")
    tpdf_doc = {
        "model": "band0_bfp",
        "rounding": b0.ROUNDING,
        "prng": tp.TPDF_PRNG,
        "shifts": list(tp.TPDF_SHIFTS),
        "slice": "upper_16_bits_q16",
        "width_bits": tp.TPDF_WIDTH_BITS,
        "base_seed": f"0x{tp.TPDF_BASE_SEED:08x}",
        "stream_id": 0,
        "seed_derivation": "splitmix32_fmix32",
        "zero_guard": f"0x{tp.TPDF_ZERO_GUARD:08x}",
        "warmup_draws": tp.TPDF_WARMUP_DRAWS,
        "reset_cadence": "never_reseed_in_operation",
        "consumption_order": "u1_plus_u2_consecutive_draws_n0_to_n5",
        "vectors": tpdf_vectors(),
    }
    with open(os.path.join(OUT, "band0_bfp_tpdf_vectors.json"), "w", encoding="utf-8") as f:
        json.dump(tpdf_doc, f, indent=1, sort_keys=True)
        f.write("\n")
    print(f"wrote {len(doc['vectors'])} boundary + {len(tpdf_doc['vectors'])} TPDF vectors")


if __name__ == "__main__":
    main()
