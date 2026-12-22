"""
reference/wmas_ref/halfband_96k.py

Synchronous 47-tap half-band FIR bridge: 96 kHz <-> 48 kHz (WMAS Area 4).
Pure numpy + stdlib fixed-point reference model, coefficient quantization
study, and response analysis for the Zynq-7020 96k/48k TDD bridge.

Spec anchors (from task text; see ASSUMPTION notes below):
  * N = 47 taps, M = 46, center index 23, h[23] = 0.5 exactly.
  * Exact half-band zeros at every even offset != 0 from center.
  * 12 unique non-zero symmetric pairs (odd offsets 1..23) + center.
    -> 12 DSP48E1 pair-MACs (pre-adder) + center shift-add per output.
  * One-way group delay 23 samples @ 96 kHz (239.583 us),
    round-trip 46 samples @ 96 kHz (479.167 us).
  * 9.600 MSPS / 96 kHz = 100 clocks/sample; 48 samples @ 96k = 500.00 us.

# ASSUMPTION: The four repo files (WMAS-NOTE-96K-BRIDGE.adoc, BACKLOG.adoc
#   Area 4, phy_numerology.yaml, latency_budget.yaml) were NOT readable in
#   the authoring session. All rates/bit-widths here come from the task
#   text: PHY/codec f_s = 48 kHz, bridge hi-rate = 96 kHz, master clock
#   9.600 MSPS, 24 samples @ 48k per 500 us superframe, ms_input_bits = 24,
#   GAP-1 rounding = round half away from zero. Cross-check before merge.

# ASSUMPTION: Kaiser beta = 9.2 default (design A ~ 92 dB). Passband edge
#   is reported at the +/-0.01 dB ripple boundary; stopband edge at the
#   -80 dB boundary. Hard test anchors: 17.5 kHz passband / 31 kHz stopband.

# FEASIBILITY NOTE (quantitative, estimates - verify with the printed table):
#   Exact half-band symmetry forces A(pi-w) = 1 - A(w), hence delta_p = delta_s.
#   At N = 47, >80 dB stopband forces fp ~ 18 kHz / fsb ~ 30 kHz (Kaiser).
#   fp = 20 kHz AND fsb = 28 kHz AND 80 dB needs N ~ 55-56 (equiripple) or
#   N ~ 63 (Kaiser). A 28 kHz tone is therefore in the TRANSITION band of any
#   47-tap >80 dB half-band; the alias test anchors at 31 kHz and reports the
#   28 kHz attenuation separately. The frozen N = 47 is NOT changed here.

# ASSUMPTION: Decimator emits on EVEN input indices (n % 2 == 0). This yields
#   one-way delay 23 and round-trip delay 46 samples @ 96 kHz per spec.
#   (The odd phase would give round-trip 45.)

# ASSUMPTION: Interpolator 2x gain is realized as an output shift of
#   (frac_bits - 1) instead of doubling coefficients, keeping the accumulator
#   bound identical to the decimator (fits DSP48E1 48-bit P up to Q1.23).

# ASSUMPTION: tdd_phase[3:0] models 16 slots of 300 clocks (31.25 us) per
#   500 us superframe; phase 0 at superframe boundary. Integer-only check.

Rounding: GAP-1 round half away from zero, then saturate to int24.
Accumulator: |acc| < 2**(24+frac) proven (L1 norm < 2), so 25+frac signed
bits suffice; 48-bit DSP48E1 P covers all widths Q1.15..Q1.23.
"""
from __future__ import annotations

import numpy as np

FS_HI_HZ = 96000.0
FS_LO_HZ = 48000.0
N_TAPS = 47
CENTER = 23
AUDIO_BITS = 24
DEFAULT_BETA = 9.2
RECOMMENDED_FRAC = 19          # Q1.19, signed 20-bit (see feasibility note)
PASSBAND_RIPPLE_DB = 0.01
STOPBAND_ATTEN_DB = 80.0
PB_TEST_EDGE_HZ = 17500.0      # hard passband anchor (predicted edge ~18 kHz)
SB_TEST_EDGE_HZ = 31000.0      # hard stopband anchor (predicted edge ~30 kHz)
CLOCKS_PER_HI_SAMPLE = 100     # 9.600 MSPS / 96 kHz
HI_SAMPLES_PER_FRAME = 48
LO_SAMPLES_PER_FRAME = 24
CLOCKS_PER_FRAME = 4800

__all__ = [
    "design_halfband_47", "quantize_coeffs", "symmetric_pairs",
    "HalfBandDecim2", "HalfBandInterp2",
    "analyze_response", "atten_db_at", "emit_sv_coeffs",
    "FS_HI_HZ", "FS_LO_HZ", "N_TAPS", "CENTER", "AUDIO_BITS",
    "DEFAULT_BETA", "RECOMMENDED_FRAC", "PB_TEST_EDGE_HZ", "SB_TEST_EDGE_HZ",
]


# --------------------------------------------------------------------------
# Floating-point prototype
# --------------------------------------------------------------------------
def design_halfband_47(beta: float = DEFAULT_BETA) -> np.ndarray:
    """Kaiser-windowed half-band sinc, exact zeros/center forced, DC-exact.

    Returns float64 h[47] with:
      h[23] == 0.5 exactly, h[23 +/- 2m] == 0.0 exactly (m = 1..11),
      h == h[::-1] exactly, sum(h) == 1.0 to float64 rounding.
    The 12 unique pairs are rescaled so the DC sum is exactly 1 while the
    center tap stays 0.5. This adds a small flat stopband floor
    ~ 0.5*|1 - alpha| (measured by analyze_response, not hidden).
    """
    if beta < 0.0:
        raise ValueError("beta must be >= 0")
    n = np.arange(N_TAPS, dtype=np.float64)
    # Ideal half-band: cutoff fs/4 -> 0.5*sinc((n-23)/2). np.sinc leaves
    # ~1e-17 residue at even offsets, so zeros are forced explicitly below.
    h = 0.5 * np.sinc((n - CENTER) / 2.0)
    h *= np.kaiser(N_TAPS, float(beta))
    h[CENTER] = 0.5
    off = 2 * np.arange(1, 12)                 # even offsets 2..22
    h[CENTER + off] = 0.0
    h[CENTER - off] = 0.0
    pairs = h[CENTER + 1::2].copy()            # indices 24,26,...,46 (12)
    s = float(pairs.sum())
    if not s > 0.0:
        raise ValueError("degenerate half-band design (pair sum <= 0)")
    pairs *= 0.25 / s                          # DC-exact: 0.5 + 2*0.25 = 1
    h[CENTER + 1::2] = pairs
    h[CENTER - 1::-2] = pairs                  # indices 22,20,...,0 (mirror)
    return h


# --------------------------------------------------------------------------
# Coefficient quantization (GAP-1 round half away from zero, DC-exact)
# --------------------------------------------------------------------------
def _round_half_away(v: float, scale: int) -> int:
    mag = int(np.floor(abs(v) * scale + 0.5))
    return mag if v >= 0.0 else -mag


def quantize_coeffs(h: np.ndarray, frac_bits: int) -> np.ndarray:
    """Quantize to Q1.frac_bits (signed frac_bits+1 bit), int64 tap array.

    * Center tap -> exactly 2**(frac_bits-1) (0.5).
    * Even-offset taps -> exactly 0.
    * 12 unique pairs rounded half-away-from-zero, mirrored exactly.
    * DC-exact correction: integer residual vs target sum(pairs)=2**(frac-2)
      is distributed +/-1 LSB onto the largest-magnitude pairs (deterministic,
      at most one adjustment per pair since |residual| <= 6). Quantized DC
      gain is therefore EXACTLY 1.0: sum(q) == 2**frac_bits.
    Note: at Q1.15 the outermost pair (~ -0.4 LSB) rounds to zero -> 11
    non-zero pairs there; 12 pairs at Q1.17 and wider.
    """
    h = np.asarray(h, dtype=np.float64)
    if h.shape != (N_TAPS,):
        raise ValueError("expected 47 taps")
    if frac_bits < 2:
        raise ValueError("frac_bits must be >= 2")
    scale = 1 << frac_bits
    q = np.zeros(N_TAPS, dtype=np.int64)
    q[CENTER] = 1 << (frac_bits - 1)
    p = np.array([_round_half_away(float(v), scale)
                  for v in h[CENTER + 1::2]], dtype=np.int64)
    target = 1 << (frac_bits - 2)              # 0.25 in Q1.frac
    r = int(target - p.sum())
    order = np.argsort(-np.abs(p), kind="stable")
    i = 0
    while r != 0:
        step = 1 if r > 0 else -1
        p[order[i % len(p)]] += step
        r -= step
        i += 1
    q[CENTER + 1::2] = p
    q[CENTER - 1::-2] = p
    return q


def symmetric_pairs(q: np.ndarray):
    """Exact unique symmetric-pair extractor for the 12-MAC structure.

    Returns (pairs, center) with pairs = [(k, q[k]) for k = 0,2,...,22]
    (mirror index 46-k carries the same value), center = q[23].
    Each pair maps to one DSP48E1 pre-adder MAC; center is a shift-add.
    """
    q = np.asarray(q, dtype=np.int64)
    pairs = [(k, int(q[k])) for k in range(0, CENTER, 2)]
    return pairs, int(q[CENTER])


# --------------------------------------------------------------------------
# Bit-exact streaming fixed-point cores
# --------------------------------------------------------------------------
class _FxpBase:
    def __init__(self, q_taps, frac_bits: int, audio_bits: int = AUDIO_BITS):
        q = np.asarray(q_taps, dtype=np.int64)
        if q.shape != (N_TAPS,):
            raise ValueError("expected 47 quantized taps")
        if frac_bits < 2:
            raise ValueError("frac_bits must be >= 2")
        self.q = q.copy()
        self.frac_bits = int(frac_bits)
        self.audio_bits = int(audio_bits)
        self.lo = -(1 << (audio_bits - 1))
        self.hi = (1 << (audio_bits - 1)) - 1
        self.n = 0                             # global sample counter

    def _round_sat(self, acc, shift: int):
        """GAP-1: round half away from zero, then saturate to int24."""
        acc = np.asarray(acc, dtype=np.int64)
        half = np.int64(1 << (shift - 1))
        r = (np.abs(acc) + half) >> shift
        y = np.where(acc < 0, -r, r)
        return np.clip(y, self.lo, self.hi)

    def _check_input(self, x: int):
        if x < self.lo or x > self.hi:
            raise ValueError("input outside signed %d-bit range"
                             % self.audio_bits)


class HalfBandDecim2(_FxpBase):
    """Bit-exact stateful 96 kHz -> 48 kHz decimator (2:1).

    y[m] = round_sat( sum_k q[k]*x[2m-k] / 2**frac ).
    Emits on EVEN input indices (n % 2 == 0) -> one-way delay 23 samples
    @ 96 kHz (11.5 @ 48 kHz), round-trip with HalfBandInterp2 = 46 @ 96 kHz.
    push()/process() produce identical integer outputs (tested).
    int64 block math is exact: |acc| < 2**(24+frac) <= 2**47 << 2**63.
    """

    def __init__(self, q_taps, frac_bits: int, audio_bits: int = AUDIO_BITS):
        super().__init__(q_taps, frac_bits, audio_bits)
        self.hist = np.zeros(N_TAPS - 1, dtype=np.int64)   # newest first
        self._nz = np.flatnonzero(self.q)

    def reset(self):
        self.hist[:] = 0
        self.n = 0

    def push(self, x: int):
        """Push one 96 kHz sample; returns int output or None (odd phase)."""
        x = int(x)
        self._check_input(x)
        full = np.empty(N_TAPS, dtype=np.int64)
        full[0] = x
        full[1:] = self.hist                   # full[k] = x[n-k]
        out = None
        if self.n % 2 == 0:
            acc = 0
            for k in self._nz:
                acc += int(self.q[k]) * int(full[k])
            out = int(self._round_sat(np.int64(acc), self.frac_bits))
        self.hist = full[:N_TAPS - 1].copy()
        self.n += 1
        return out

    def process(self, xs):
        """Block form; bit-identical to push() including across blocks."""
        xs = np.asarray(xs, dtype=np.int64)
        if xs.ndim != 1:
            raise ValueError("expected 1-D input")
        if xs.size and (xs.min() < self.lo or xs.max() > self.hi):
            raise ValueError("input outside signed %d-bit range"
                             % self.audio_bits)
        L = int(xs.size)
        ext = np.concatenate((self.hist[::-1], xs))   # x[n0-46 .. n0+L-1]
        v = np.convolve(ext, self.q)                  # exact int64
        start = (N_TAPS - 1) + (self.n % 2)
        acc = v[start:(N_TAPS - 1) + L:2]
        y = self._round_sat(acc, self.frac_bits)
        self.hist = ext[-(N_TAPS - 1):][::-1].copy()
        self.n += L
        return y


class HalfBandInterp2(_FxpBase):
    """Bit-exact stateful 48 kHz -> 96 kHz interpolator (1:2, 2x gain).

    Zero-stuff + filter with 2*h is implemented as:
      even output z[2m]   = round_sat( sum_k g[k]*x[m-k] / 2**(frac-1) ),
                            g[k] = q[2k] (24-tap even-index branch)
      odd  output z[2m+1] = x[m-11]  (exact: center q[23]=2**(frac-1),
                            so q[23]*x / 2**(frac-1) == x, no rounding)
    The 2x gain lives in the output shift (frac-1), NOT in doubled coeffs,
    keeping the accumulator bound identical to the decimator.
    push() returns the pair (z[2m], z[2m+1]); process() interleaves.
    """

    def __init__(self, q_taps, frac_bits: int, audio_bits: int = AUDIO_BITS):
        super().__init__(q_taps, frac_bits, audio_bits)
        self.g = self.q[0::2].copy()                  # 24 taps
        self.hist = np.zeros(23, dtype=np.int64)      # newest first
        self._shift = self.frac_bits - 1
        self._nzg = np.flatnonzero(self.g)

    def reset(self):
        self.hist[:] = 0
        self.n = 0

    def push(self, x: int):
        x = int(x)
        self._check_input(x)
        full = np.empty(24, dtype=np.int64)
        full[0] = x
        full[1:] = self.hist                          # full[k] = x[m-k]
        acc = 0
        for k in self._nzg:
            acc += int(self.g[k]) * int(full[k])
        even = int(self._round_sat(np.int64(acc), self._shift))
        odd = int(full[11])                           # exact delayed copy
        self.hist = full[:23].copy()
        self.n += 1
        return even, odd

    def process(self, xs):
        xs = np.asarray(xs, dtype=np.int64)
        if xs.ndim != 1:
            raise ValueError("expected 1-D input")
        if xs.size and (xs.min() < self.lo or xs.max() > self.hi):
            raise ValueError("input outside signed %d-bit range"
                             % self.audio_bits)
        L = int(xs.size)
        ext = np.concatenate((self.hist[::-1], xs))   # x[n0-23 .. n0+L-1]
        v = np.convolve(ext, self.g)                  # exact int64
        acc = v[23:23 + L]
        even = self._round_sat(acc, self._shift)
        odd = np.clip(ext[12:12 + L], self.lo, self.hi)
        out = np.empty(2 * L, dtype=np.int64)
        out[0::2] = even
        out[1::2] = odd
        self.hist = ext[-23:][::-1].copy()
        self.n += L
        return out


# --------------------------------------------------------------------------
# Response analysis
# --------------------------------------------------------------------------
def analyze_response(h, fs: float = FS_HI_HZ,
                     pb_edge_hz: float = 20000.0,
                     sb_anchor_hz: float = SB_TEST_EDGE_HZ,
                     nfft: int = 1 << 18) -> dict:
    """Measure passband ripple/edge, stopband edge/attenuation, DC, delay.

    passband_edge_hz : last frequency before |gain| leaves +/-0.01 dB.
    stopband_edge_hz : first frequency after which gain stays <= -80 dB
                       (inf if no clean -80 dB region exists).
    stopband_atten_db: worst case over the FIXED anchor band
                       [sb_anchor_hz, fs/2] (non-circular test metric).
    passband_ripple_db: max |gain_dB| over [0, pb_edge_hz] (fixed band).
    """
    h = np.asarray(h, dtype=np.float64)
    H = np.abs(np.fft.rfft(h, nfft))
    f = np.fft.rfftfreq(nfft, d=1.0 / fs)
    Hdb = 20.0 * np.log10(np.maximum(H, 1e-300))

    viol = np.flatnonzero(np.abs(Hdb) > PASSBAND_RIPPLE_DB)
    if viol.size == 0:
        fp = float(fs / 2.0)
    elif viol[0] == 0:
        fp = 0.0
    else:
        fp = float(f[viol[0] - 1])

    sv = np.flatnonzero(Hdb > -STOPBAND_ATTEN_DB)
    if sv.size == 0:
        fsb = 0.0
    elif sv[-1] + 1 < f.size:
        fsb = float(f[sv[-1] + 1])
    else:
        fsb = float("inf")

    sbm = f >= sb_anchor_hz
    worst_sb = float(-Hdb[sbm].max())
    pbm = f <= pb_edge_hz
    ripple = float(np.abs(Hdb[pbm]).max())
    gd = (len(h) - 1) / 2.0
    nz_pairs = int(np.count_nonzero(h[:CENTER:2]))

    return {
        "passband_edge_hz": fp,
        "passband_ripple_db": ripple,
        "stopband_edge_hz": fsb,
        "stopband_atten_db": worst_sb,
        "dc_gain": float(h.sum()),
        "group_delay_samples": gd,
        "group_delay_us": gd / fs * 1e6,
        "mac_pairs": nz_pairs,
        "nonzero_taps": int(np.count_nonzero(h)),
        "symmetric": bool(np.allclose(h, h[::-1], rtol=0.0, atol=1e-12)),
        "l1_norm": float(np.abs(h).sum()),
    }


def atten_db_at(h, f_hz: float, fs: float = FS_HI_HZ) -> float:
    """Exact attenuation (dB) of the prototype at a single frequency."""
    h = np.asarray(h, dtype=np.float64)
    k = np.arange(h.size)
    H = np.sum(h * np.exp(-2j * np.pi * f_hz * k / fs))
    return float(-20.0 * np.log10(max(abs(H), 1e-300)))


# --------------------------------------------------------------------------
# SystemVerilog coefficient emission (Icarus Verilog 12 compatible)
# --------------------------------------------------------------------------
def emit_sv_coeffs(q_taps, frac_bits: int) -> str:
    """Coefficient lookup as function/case. No unpacked-array localparams
    (Icarus 12 limitation); plain sized signed literals only."""
    q = np.asarray(q_taps, dtype=np.int64)
    w = frac_bits + 1
    lines = [
        "// Auto-generated by reference/wmas_ref/halfband_96k.py",
        "// 47-tap half-band, Q1.%d, signed %d-bit. Icarus Verilog 12 safe."
        % (frac_bits, w),
        "localparam integer HB_N    = 47;",
        "localparam integer HB_FRAC = %d;" % frac_bits,
        "function automatic signed [%d:0] hb96k_coeff(input integer k);"
        % (w - 1),
        "  case (k)",
    ]
    for k in range(N_TAPS):
        v = int(q[k])
        lit = ("-%d'sd%d" % (w, -v)) if v < 0 else ("%d'sd%d" % (w, v))
        lines.append("    %2d: hb96k_coeff = %s;" % (k, lit))
    lines += [
        "    default: hb96k_coeff = %d'sd0;" % w,
        "  endcase",
        "endfunction",
    ]
    return "\n".join(lines) + "\n"


# --------------------------------------------------------------------------
# Runtime report (all numbers computed here, on your machine)
# --------------------------------------------------------------------------
def _main():
    h = design_halfband_47()
    a = analyze_response(h)
    print("=== 47-tap half-band prototype (beta=%.2f), fs=96 kHz ==="
          % DEFAULT_BETA)
    print("DC gain            : %.15f" % a["dc_gain"])
    print("passband edge      : %.1f Hz (+/-%.2f dB definition)"
          % (a["passband_edge_hz"], PASSBAND_RIPPLE_DB))
    print("ripple @<=17.5 kHz : %.6f dB"
          % analyze_response(h, pb_edge_hz=PB_TEST_EDGE_HZ)
            ["passband_ripple_db"])
    print("ripple @<=20 kHz   : %.6f dB  (20 kHz target NOT met at N=47;"
          " see feasibility note)"
          % analyze_response(h, pb_edge_hz=20000.0)["passband_ripple_db"])
    print("stopband edge      : %.1f Hz (-80 dB definition)"
          % a["stopband_edge_hz"])
    print("worst SB >=31 kHz  : %.2f dB" % a["stopband_atten_db"])
    print("group delay        : %.1f samples @96k = %.3f us (one-way)"
          % (a["group_delay_samples"], a["group_delay_us"]))
    print("MAC pairs / center : %d / 1 (shift-add)" % a["mac_pairs"])
    print()
    print("=== Coefficient quantization sweep ===")
    print("width  SB>=31kHz  ripple@17.5k  pairs  sum(q)/2^f  L1     accbits")
    for frac in (15, 17, 19, 23):
        q = quantize_coeffs(h, frac)
        hf = q.astype(np.float64) / float(1 << frac)
        aq = analyze_response(hf, pb_edge_hz=PB_TEST_EDGE_HZ)
        pairs, _ = symmetric_pairs(q)
        nz = sum(1 for _, v in pairs if v != 0)
        print("Q1.%-2d  %7.2f dB  %10.6f dB  %4d   %d/%d  %.4f  %d"
              % (frac, aq["stopband_atten_db"], aq["passband_ripple_db"],
                 nz, int(q.sum()), 1 << frac, aq["l1_norm"], 25 + frac))
    print("(recommended: Q1.%d; Q1.17 is DSP48E1 B-port-native - pick from"
          " the measured table above)" % RECOMMENDED_FRAC)
    print()
    print("=== Alias / transition attenuation (float and Q1.19) ===")
    q19 = quantize_coeffs(h, RECOMMENDED_FRAC)
    h19 = q19.astype(np.float64) / float(1 << RECOMMENDED_FRAC)
    for f_tone in (24000.0, 28000.0, 30000.0, 31000.0, 33000.0,
                   40000.0, 47000.0):
        print("  %6.0f Hz : float %7.2f dB | Q1.19 %7.2f dB%s"
              % (f_tone, atten_db_at(h, f_tone), atten_db_at(h19, f_tone),
                 "   <- transition band, 80 dB infeasible at N=47"
                 if f_tone < SB_TEST_EDGE_HZ else ""))
    print()
    print("=== SystemVerilog coefficient snippet (Q1.%d) ==="
          % RECOMMENDED_FRAC)
    print(emit_sv_coeffs(q19, RECOMMENDED_FRAC))


if __name__ == "__main__":
    _main()
