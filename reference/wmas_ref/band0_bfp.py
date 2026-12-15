"""Band 0 stateless block-floating-point PCM (spec C §5.1).

Integer / exact-rational arithmetic only; no floating point anywhere on the normative path.

Items marked ASSUMPTION are NOT stated in v6.2.2 and were chosen so the model is executable.
Each is a candidate ECO; see eco/BACKLOG.adoc.  Changing one changes the golden vectors.
"""
from __future__ import annotations
from fractions import Fraction
from typing import Sequence

E_MIN, E_MAX = 0, 15          # params/band0_bfp.yaml: e_b_min, e_b_max
OFFSET = 9                    # scale = 2**(e_b - OFFSET)
PCM_MIN, PCM_MAX = -32768, 32767

# ASSUMPTION GAP-1: rounding rule for round() is unspecified. Half away from zero chosen.
ROUNDING = "half_away_from_zero"


def _round(x: Fraction) -> int:
    n, d = x.numerator, x.denominator
    if ROUNDING != "half_away_from_zero":
        raise NotImplementedError(ROUNDING)
    q, r = divmod(abs(n) * 2 + d, 2 * d)       # floor(|x| + 1/2)
    return q if n >= 0 else -q


def select_exponent(peak: int) -> int:
    """ASSUMPTION GAP-2: the spec says 'select e_b' without a rule.

    Chosen rule: the largest e_b in {0..15} such that peak * 2**(e_b-9) <= PCM_MAX.
    If no e_b satisfies it (peak > 32767*2**9 = 16,776,704) the result is e_b = 0 and
    the encoder saturates at the clamp.
    """
    p = abs(int(peak))
    best = E_MIN
    for e in range(E_MIN, E_MAX + 1):
        if (p << e) <= (PCM_MAX << OFFSET):
            best = e
    return best


def encode(x: Sequence[int], dither: Sequence[Fraction] | None = None) -> tuple[int, list[int]]:
    """Encode 6 sub-band samples. `dither` is d1-d2 in output LSB per sample (|d| < 1).

    GAP-3: the TPDF generator (PRNG, word width) is unspecified, so dither is an INPUT here.
    With dither=None the model is the zero-dither datapath.
    """
    if dither is None:
        dither = [Fraction(0)] * len(x)
    if len(dither) != len(x):
        raise ValueError("dither length mismatch")
    e = select_exponent(max(abs(v) for v in x))
    q = []
    for v, d in zip(x, dither):
        scaled = Fraction(v) * Fraction(2) ** (e - OFFSET) + Fraction(d)
        q.append(max(PCM_MIN, min(PCM_MAX, _round(scaled))))
    return e, q


def decode(e: int, q: Sequence[int]) -> list[Fraction]:
    """Inverse scaling: x_hat = q * 2**(OFFSET - e). Exact rational."""
    if not E_MIN <= e <= E_MAX:
        raise ValueError("exponent out of range")
    return [Fraction(v) * Fraction(2) ** (OFFSET - e) for v in q]
