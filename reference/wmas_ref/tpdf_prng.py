"""Normative deterministic TPDF dither PRNG (spec C §5.1–5.2 / GAP-3 closed).

Algorithm: 32-bit xorshift32 (shifts 13, 17, 5), free-running per encoder stream.
Word width: upper 16 bits ((state >> 16) & 0xFFFF), Q16 dyadic rational in [-0.5, +0.5).
Default seed: 0x12345678 (zero-state lockup guard: 0 -> 0x9E3779B9).
"""
from __future__ import annotations
from fractions import Fraction

TPDF_PRNG = "xorshift32"
TPDF_SHIFTS = (13, 17, 5)
TPDF_WIDTH_BITS = 16
TPDF_SEED = 0x12345678
TPDF_ZERO_GUARD = 0x9E3779B9


class TpdfPrng:
    """Bit-exact 32-bit xorshift32 TPDF dither generator using upper 16 bits (Q16)."""

    def __init__(self, seed: int = TPDF_SEED, width_bits: int = TPDF_WIDTH_BITS):
        self.state = seed & 0xFFFFFFFF
        if self.state == 0:
            self.state = TPDF_ZERO_GUARD
        self.width_bits = max(4, min(31, int(width_bits)))
        self.shift = 32 - self.width_bits
        self.mask = (1 << self.width_bits) - 1
        self.scale = 1 << self.width_bits

    def next_u32(self) -> int:
        x = self.state
        x ^= (x << 13) & 0xFFFFFFFF
        x ^= (x >> 17) & 0xFFFFFFFF
        x ^= (x << 5) & 0xFFFFFFFF
        self.state = x & 0xFFFFFFFF
        return self.state

    def uniform_q16_int(self) -> int:
        """Return unsigned upper `width_bits` slice in [0, 2^width_bits - 1]."""
        return (self.next_u32() >> self.shift) & self.mask

    def uniform_fraction(self) -> Fraction:
        """Return exact dyadic rational in [-0.5, +0.5)."""
        return Fraction(self.uniform_q16_int(), self.scale) - Fraction(1, 2)

    def tpdf_fraction(self) -> Fraction:
        """Sum of two uniform draws -> exact TPDF variate in [-1.0, +1.0)."""
        return self.uniform_fraction() + self.uniform_fraction()

    def uniform_unit(self) -> float:
        """Float convenience wrapper for simulation harnesses."""
        return (self.uniform_q16_int() / float(self.scale)) - 0.5

    def tpdf_unit_span(self) -> float:
        """Float convenience wrapper for TPDF in [-1.0, +1.0)."""
        return self.uniform_unit() + self.uniform_unit()
