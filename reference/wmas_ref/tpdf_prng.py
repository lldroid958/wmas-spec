"""Normative deterministic TPDF dither PRNG (spec C §5.1–5.2 / GAP-3 closed).

Algorithm: 32-bit xorshift32 (shifts 13, 17, 5), free-running per quantizer stream.
Per-stream seed derivation: SplitMix32-style non-linear mix of (base_seed=0x12345678, stream_id)
  with zero-state lockup guard 0x9E3779B9, avoiding correlated/XOR-related streams across M/S and bands.
Warm-up discard: 16 xorshift32 draws discarded immediately after stream init.
Reset cadence: NEVER reseeded in operation (free-running across frames and C3 ADPCM sync-resets;
  reseed only at stream init).
Word width & consumption order: upper 16 bits ((state >> 16) & 0xFFFF), Q16 dyadic rational
  u = slice / 65536 - 0.5 in [-0.5, +0.5); each TPDF variate consumes two consecutive draws
  tpdf = u1 + u2 in [-1.0, +1.0) in sample order n = 0..5 per frame per stream.
"""
from __future__ import annotations
from fractions import Fraction

TPDF_PRNG = "xorshift32"
TPDF_SHIFTS = (13, 17, 5)
TPDF_WIDTH_BITS = 16
TPDF_BASE_SEED = 0x12345678
TPDF_SEED = TPDF_BASE_SEED  # alias for compatibility
TPDF_ZERO_GUARD = 0x9E3779B9
TPDF_WARMUP_DRAWS = 16
TPDF_STREAMS_PER_PAIR = 8  # stream_id = 4 * ch + band (ch: 0=Mid, 1=Side; band: 0..3)


def derive_stream_seed(base_seed: int = TPDF_BASE_SEED, stream_id: int = 0) -> int:
    """Non-linear SplitMix32 / MurmurHash3-fmix32 seed derivation per quantizer stream."""
    z = ((int(base_seed) & 0xFFFFFFFF) + ((int(stream_id) & 0xFFFFFFFF) * 0x9E3779B9)) & 0xFFFFFFFF
    z ^= z >> 16
    z = (z * 0x85EBCA6B) & 0xFFFFFFFF
    z ^= z >> 13
    z = (z * 0xC2B2AE35) & 0xFFFFFFFF
    z ^= z >> 16
    return TPDF_ZERO_GUARD if z == 0 else z


class TpdfPrng:
    """Bit-exact 32-bit xorshift32 TPDF dither generator (upper 16 bits Q16, SplitMix32 init, 16-draw warmup)."""

    def __init__(
        self,
        seed: int = TPDF_BASE_SEED,
        stream_id: int = 0,
        width_bits: int = TPDF_WIDTH_BITS,
        warmup_draws: int = TPDF_WARMUP_DRAWS,
    ):
        self.base_seed = int(seed) & 0xFFFFFFFF
        self.stream_id = int(stream_id)
        self.width_bits = max(4, min(31, int(width_bits)))
        self.shift = 32 - self.width_bits
        self.mask = (1 << self.width_bits) - 1
        self.scale = 1 << self.width_bits
        self.warmup_draws = max(0, int(warmup_draws))

        self.initial_state = derive_stream_seed(self.base_seed, self.stream_id)
        self.state = self.initial_state
        for _ in range(self.warmup_draws):
            self.next_u32()

    def next_u32(self) -> int:
        s1, s2, s3 = TPDF_SHIFTS
        x = self.state
        x ^= (x << s1) & 0xFFFFFFFF
        x ^= (x >> s2) & 0xFFFFFFFF
        x ^= (x << s3) & 0xFFFFFFFF
        self.state = x & 0xFFFFFFFF
        return self.state

    def uniform_q16_int(self) -> int:
        """Return unsigned upper `width_bits` slice in [0, 2^width_bits - 1]."""
        return (self.next_u32() >> self.shift) & self.mask

    def uniform_fraction(self) -> Fraction:
        """Return exact dyadic rational in [-0.5, +0.5)."""
        return Fraction(self.uniform_q16_int(), self.scale) - Fraction(1, 2)

    def tpdf_fraction(self) -> Fraction:
        """Consume two consecutive uniform draws (u1 then u2) -> exact TPDF variate in [-1.0, +1.0)."""
        u1 = self.uniform_fraction()
        u2 = self.uniform_fraction()
        return u1 + u2

    def uniform_unit(self) -> float:
        """Float convenience wrapper for simulation harnesses."""
        return (self.uniform_q16_int() / float(self.scale)) - 0.5

    def tpdf_unit_span(self) -> float:
        """Float convenience wrapper consuming u1 then u2 -> TPDF in [-1.0, +1.0)."""
        u1 = self.uniform_unit()
        u2 = self.uniform_unit()
        return u1 + u2
