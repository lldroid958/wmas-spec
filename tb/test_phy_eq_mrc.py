"""Standalone Icarus 12.0/14.0 verification harness for WMAS PHY EQ / MRC / CP smoother.

Pure Python stdlib (no third-party packages required so GitHub Actions standalone
Icarus jobs run cleanly without numpy). Reuses frozen reference modules
`wmas_ref.phy_alloc` and `wmas_ref.zc_sync` directly and loads all numerology
and gate parameters from `params/*.yaml` with zero silent fallbacks.

Covers:
  1. Clean `iverilog -g2012 -Wall` elaboration (zero warnings, zero errors)
     for rtl/phy_dl_ch_est_smoother.sv, rtl/phy_eq_1tap.sv,
     rtl/phy_ul_mrc_2x2.sv, and tb/tb_phy_eq_mrc.sv.
  2. Bit-exact fixed-point mirror parity for:
       - phy_dl_ch_est_smoother (Symbol 0 init, staggered +2-bin pilot updates
         matching wmas_ref.phy_alloc.dl_pilots_for_symbol, explicit-index pilot
         updates, and DL frame IIR smoothing lambda=0.9 per spec B Sec 7/10)
       - phy_eq_1tap (ZF/MMSE, |H|^2 soft-reliability output, SAT_SYM=0 & 1)
       - phy_ul_mrc_2x2 (ZF/MMSE, |H0|^2+|H1|^2 sum, SAT_SYM=0 & 1)
  3. Multipath NMSE <= -20 dB and SR-1 gate (dl_nmse_gate_db=-33 dB up to
     dl_est_tau_rms_max_ns=200 ns at K=0 dB, loaded from params/*.yaml with
     zero fallbacks) plus beyond-CP 1200 ns stress failure check, 16-QAM
     end-to-end DL EQ check, and UL 2x2 MRC diversity gain vs 1-antenna EQ.
  4. Saturation safety across all three modules and both SAT_SYM modes.
  5. Synchronous reset recovery, mid-operation reset recovery, busy in_valid
     ignore, out-of-range index safety, zero X-propagation, and deterministic
     rerun across two vvp invocations.

# ASSUMPTION: iverilog/vvp on PATH (override via IVERILOG/VVP env vars).
# ASSUMPTION: Tikhonov ridge reg=1e-3, PILOT_EMA_ALPHA=0.5, and Q3.12/Q1.16/
#   Q4.13/Q0.15/UQ8.24 fixed-point formats match the RTL headers.
"""
from __future__ import annotations

import cmath
import math
import os
import random
import re
import shutil
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Tuple

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
if str(ROOT / "reference") not in sys.path:
    sys.path.insert(0, str(ROOT / "reference"))

from wmas_ref import phy_alloc as pa  # noqa: E402
from wmas_ref import zc_sync as zs    # noqa: E402

RTL_FILES = (
    ROOT / "rtl" / "phy_dl_ch_est_smoother.sv",
    ROOT / "rtl" / "phy_eq_1tap.sv",
    ROOT / "rtl" / "phy_ul_mrc_2x2.sv",
)
TB_FILE = ROOT / "tb" / "tb_phy_eq_mrc.sv"
IVERILOG = os.environ.get("IVERILOG", "iverilog")
VVP = os.environ.get("VVP", "vvp")
COMPILE_TIMEOUT = 120   # ASSUMPTION: seconds
SIM_TIMEOUT = 300       # ASSUMPTION: seconds

# Fixed-point constants matching RTL modules
N_FFT = 256
N_CP = 20
N_ACTIVE = 184
N_HALF = 92
Q_OBS = 12
Q_PINV = 16
Q_CIR = 13
Q_TW = 15
SH_ANAL = 15
SH_SYNTH = 16
REG_TIKHONOV = 1e-3     # ASSUMPTION: matches phy_dl_ch_est_smoother.sv
ALPHA_DEF_Q15 = 16384   # ASSUMPTION: 0.5 EMA blend
LAMBDA_DEF_Q15 = 29491  # spec B Sec 7/10 lambda = 0.9

# Channel / scenario assumptions (same as tools/sim_dl_ch_est_cp_smoother.py)
PDP_TAIL_EPS = 1e-3     # ASSUMPTION: -30 dB PDP tail truncation
PDP_MAX_TAPS = 64       # ASSUMPTION: max CIR taps
SNR_LOW_DB = 30.0       # ASSUMPTION: lower high-SNR evaluation point

_PARAM_FILES = ("phy_numerology.yaml", "link_budget.yaml", "verif_gates.yaml")
REQUIRED_PARAMS = (
    "fft_n", "f_s", "scs", "cp_samples", "sym_samples", "guard_samples",
    "n_sym_dl_sync", "n_sym_dl_data", "active_sc_dl", "zc_len", "zc_roots",
    "pilots_dl", "dl_pilot_stagger_step", "dl_pilot_unique_per_frame",
    "dl_nmse_gate_db", "dl_est_tau_rms_max_ns", "dl_snr_nominal_db",
)


# --------------------------------------------------------------------------
# Stdlib-only flow-dict YAML loader (zero fallbacks; pattern of sim_dl_ch_est).
# --------------------------------------------------------------------------
def _split_top(s: str, sep: str = ",") -> List[str]:
    parts: List[str] = []
    depth = 0
    quote = None
    cur = ""
    for ch in s:
        if quote:
            cur += ch
            if ch == quote:
                quote = None
            continue
        if ch in "\"'":
            quote = ch
            cur += ch
            continue
        if ch in "[{":
            depth += 1
        elif ch in "]}":
            depth -= 1
        if ch == sep and depth == 0:
            parts.append(cur)
            cur = ""
        else:
            cur += ch
    if cur.strip():
        parts.append(cur)
    return parts


def _parse_scalar(tok: str):
    tok = tok.strip()
    if tok in ("true", "false"):
        return tok == "true"
    if tok in ("null", "~", ""):
        return None
    if len(tok) >= 2 and tok[0] == tok[-1] and tok[0] in "\"'":
        return tok[1:-1]
    if tok.startswith("[") and tok.endswith("]"):
        inner = tok[1:-1].strip()
        return [_parse_scalar(x) for x in _split_top(inner)] if inner else []
    if tok.lower().startswith("0x"):
        return int(tok, 16)
    try:
        return int(tok)
    except ValueError:
        pass
    try:
        return float(tok)
    except ValueError:
        pass
    return tok


def _parse_flow_line(line: str) -> Optional[Tuple[str, dict]]:
    m = re.match(r"^\s*([A-Za-z0-9_]+)\s*:\s*(\{.*\})\s*(?:#.*)?$", line)
    if not m:
        return None
    name = m.group(1)
    body = m.group(2)[1:-1]
    d: dict = {}
    for kv in _split_top(body):
        if ":" not in kv:
            continue
        k, v = kv.split(":", 1)
        d[k.strip()] = _parse_scalar(v)
    return name, d


class ParamStore:
    def __init__(self, root: Path):
        self.entries: Dict[str, dict] = {}
        self.fallback_count = 0
        for fn in _PARAM_FILES:
            with open(root / "params" / fn, encoding="utf-8") as f:
                for line in f:
                    if not line.strip() or line.strip().startswith("#"):
                        continue
                    parsed = _parse_flow_line(line)
                    if parsed is None:
                        continue
                    name, d = parsed
                    if "value" not in d:
                        raise ValueError(f"{fn}: '{name}' missing 'value'")
                    self.entries[name] = d

    def get(self, name: str):
        if name in self.entries:
            return self.entries[name]["value"]
        self.fallback_count += 1
        raise KeyError(f"missing required param '{name}'")

    def require(self, names: Sequence[str]) -> None:
        missing = [n for n in names if n not in self.entries]
        if missing:
            self.fallback_count += len(missing)
            raise KeyError("missing required params: " + ", ".join(missing))


# --------------------------------------------------------------------------
# Pure-stdlib radix-2 FFT/IFFT and 20x20 complex linear solver.
# --------------------------------------------------------------------------
def fft_radix2(x: Sequence[complex], inverse: bool = False) -> List[complex]:
    n = len(x)
    a = [complex(v) for v in x]
    j = 0
    for i in range(1, n):
        bit = n >> 1
        while j & bit:
            j ^= bit
            bit >>= 1
        j ^= bit
        if i < j:
            a[i], a[j] = a[j], a[i]
    sign = 2.0 * math.pi if inverse else -2.0 * math.pi
    length = 2
    while length <= n:
        ang = sign / length
        wlen = complex(math.cos(ang), math.sin(ang))
        half = length >> 1
        for i in range(0, n, length):
            w = 1.0 + 0.0j
            for k in range(half):
                u = a[i + k]
                v = a[i + k + half] * w
                a[i + k] = u + v
                a[i + k + half] = u - v
                w *= wlen
        length <<= 1
    if inverse:
        inv_n = 1.0 / n
        return [v * inv_n for v in a]
    return a


def solve_complex_multi_rhs(a_mat: List[List[complex]], b_mat: List[List[complex]]) -> List[List[complex]]:
    """Gaussian elimination with partial pivoting for small n x n complex A X = B."""
    n = len(a_mat)
    m = len(b_mat[0])
    a = [row[:] for row in a_mat]
    b = [row[:] for row in b_mat]
    for col in range(n):
        piv = max(range(col, n), key=lambda r: abs(a[r][col]))
        if piv != col:
            a[col], a[piv] = a[piv], a[col]
            b[col], b[piv] = b[piv], b[col]
        diag = a[col][col]
        inv_d = 1.0 / diag
        for j in range(col, n):
            a[col][j] *= inv_d
        for j in range(m):
            b[col][j] *= inv_d
        for r in range(n):
            if r == col:
                continue
            fac = a[r][col]
            if fac == 0j:
                continue
            for j in range(col, n):
                a[r][j] -= fac * a[col][j]
            for j in range(m):
                b[r][j] -= fac * b[col][j]
    return b


# --------------------------------------------------------------------------
# Channel model & TX/RX frame helpers (pure stdlib).
# --------------------------------------------------------------------------
_SYNC_CACHE: Dict[int, List[complex]] = {}


def sync_time_symbol(root: int) -> List[complex]:
    if root not in _SYNC_CACHE:
        _SYNC_CACHE[root] = list(zs.dl_sync_time_symbol(root))
    return _SYNC_CACHE[root]


def make_pdp(tau_rms_ns: float, ts_ns: float) -> List[float]:
    n_taps = max(1, min(PDP_MAX_TAPS, math.ceil(math.log(1.0 / PDP_TAIL_EPS) * tau_rms_ns / ts_ns)))
    p = [math.exp(-l * ts_ns / tau_rms_ns) for l in range(n_taps)]
    s = sum(p)
    return [v / s for v in p]


def draw_channel(pdp: Sequence[float], k_db: Optional[float], rng: random.Random) -> List[complex]:
    inv_rt2 = 1.0 / math.sqrt(2.0)
    diffuse = [complex(rng.gauss(0.0, 1.0), rng.gauss(0.0, 1.0)) * inv_rt2 for _ in pdp]
    if k_db is None:
        return [d * math.sqrt(p) for d, p in zip(diffuse, pdp)]
    k_lin = 10.0 ** (k_db / 10.0)
    h = [d * math.sqrt(p / (k_lin + 1.0)) for d, p in zip(diffuse, pdp)]
    phi = rng.uniform(0.0, 2.0 * math.pi)
    h[0] += math.sqrt(k_lin / (k_lin + 1.0)) * complex(math.cos(phi), math.sin(phi))
    return h


def build_frame(rng: random.Random, root: int, n_data_sym: int, guard_samples: int):
    active = pa.dl_active_bins()
    g0 = [0j] * N_FFT
    for val, b in zip(zs.zc_sequence(root, N_ACTIVE), active):
        g0[b % N_FFT] = val
    grids = [g0]
    for s in range(1, n_data_sym + 1):
        pilots, ctrl, clusters = pa.dl_partition(s)
        g = [0j] * N_FFT
        for b in pilots:
            g[b % N_FFT] = 1.0 + 0j
        for b in ctrl + [x for c in clusters for x in c]:
            ang = math.pi / 4.0 + rng.randrange(4) * (math.pi / 2.0)
            g[b % N_FFT] = complex(math.cos(ang), math.sin(ang))
        grids.append(g)
    tx: List[complex] = [0j] * guard_samples
    tx.extend(sync_time_symbol(root))
    for g in grids[1:]:
        td = fft_radix2(g, inverse=True)
        tx.extend(td[-N_CP:])
        tx.extend(td)
    return tx, grids


def receive_frame(tx: Sequence[complex], h: Sequence[complex], snr_db: float,
                  rng: random.Random, guard_samples: int, sym_samples: int, n_symbols: int):
    n_tx = len(tx)
    n_h = len(h)
    sigma_t = math.sqrt((1.0 / (N_FFT * (10.0 ** (snr_db / 10.0)))) / 2.0)
    rx = [0j] * n_tx
    for n in range(n_tx):
        acc = 0j
        lim = min(n_h, n + 1)
        for k in range(lim):
            acc += h[k] * tx[n - k]
        rx[n] = acc + complex(rng.gauss(0.0, sigma_t), rng.gauss(0.0, sigma_t))
    out = []
    for s in range(n_symbols):
        start = guard_samples + s * sym_samples + N_CP
        out.append(fft_radix2(rx[start : start + N_FFT], inverse=False))
    return out


# --------------------------------------------------------------------------
# Fixed-point reference mirrors (bit-exact vs RTL).
# --------------------------------------------------------------------------
def rha_sh(val: int, sh: int) -> int:
    if sh <= 0:
        return int(val)
    half = 1 << (sh - 1)
    if val >= 0:
        return (int(val) + half) >> sh
    return -(((-int(val)) + half) >> sh)


def sat_s(val: int, bits: int, sym: bool = False) -> Tuple[int, int]:
    hi = (1 << (bits - 1)) - 1
    lo = -hi if sym else -(1 << (bits - 1))
    if val > hi:
        return hi, 1
    if val < lo:
        return lo, 1
    return int(val), 0


def round_half_even(x: float) -> int:
    return int(round(x))


def quant_q12(z: complex) -> Tuple[int, int]:
    re_i = int(math.floor(z.real * 4096.0 + 0.5)) if z.real >= 0 else -int(math.floor(-z.real * 4096.0 + 0.5))
    im_i = int(math.floor(z.imag * 4096.0 + 0.5)) if z.imag >= 0 else -int(math.floor(-z.imag * 4096.0 + 0.5))
    return sat_s(re_i, 16)[0], sat_s(im_i, 16)[0]


def rha_div_q12(num_s: int, den_u: int, sat_sym: bool = False) -> Tuple[int, int, int]:
    if den_u == 0:
        return 0, 0, 1
    an = abs(int(num_s)) << 12
    mag = (2 * an + den_u) // (2 * den_u)
    q = -mag if num_s < 0 else mag
    q_cl, sat = sat_s(q, 16, sym=sat_sym)
    return q_cl, sat, 0


def eq_mirror(y_i: int, y_q: int, h_i: int, h_q: int, sigma2: int, mode_mmse: int, sat_sym: bool = False):
    num_r = h_i * y_i + h_q * y_q
    num_i = h_i * y_q - h_q * y_i
    hp2 = h_i * h_i + h_q * h_q
    den = hp2 + (sigma2 if mode_mmse else 0)
    xr, sr, dzr = rha_div_q12(num_r, den, sat_sym=sat_sym)
    xi, si, dzi = rha_div_q12(num_i, den, sat_sym=sat_sym)
    return xr, xi, hp2, (sr or si), (dzr or dzi)


def mrc_mirror(
    y0_i: int, y0_q: int, h0_i: int, h0_q: int,
    y1_i: int, y1_q: int, h1_i: int, h1_q: int,
    sigma2: int, mode_mmse: int, sat_sym: bool = False,
):
    num_r = (h0_i * y0_i + h0_q * y0_q) + (h1_i * y1_i + h1_q * y1_q)
    num_i = (h0_i * y0_q - h0_q * y0_i) + (h1_i * y1_q - h1_q * y1_i)
    hp2_sum = (h0_i * h0_i + h0_q * h0_q) + (h1_i * h1_i + h1_q * h1_q)
    den = hp2_sum + (sigma2 if mode_mmse else 0)
    xr, sr, dzr = rha_div_q12(num_r, den, sat_sym=sat_sym)
    xi, si, dzi = rha_div_q12(num_i, den, sat_sym=sat_sym)
    return xr, xi, hp2_sum, (sr or si), (dzr or dzi)


class FixedSmootherMirror:
    """Bit-exact pure-stdlib Python mirror of rtl/phy_dl_ch_est_smoother.sv."""

    def __init__(self):
        self.active = pa.dl_active_bins()
        self.active_fft = [b % N_FFT for b in self.active]
        self.base_idx = [self.active.index(b) for b in pa.DL_PILOTS]

        # Build A (184 x 20), Gram G = A^H A + reg*I (20 x 20), solve G * pinv = A^H
        a_mat = [
            [cmath.exp(-2j * math.pi * k * n / N_FFT) for n in range(N_CP)]
            for k in self.active_fft
        ]
        ah = [[a_mat[m][n].conjugate() for m in range(N_ACTIVE)] for n in range(N_CP)]
        gram = [[0j] * N_CP for _ in range(N_CP)]
        for i in range(N_CP):
            for j in range(N_CP):
                s = sum(ah[i][m] * a_mat[m][j] for m in range(N_ACTIVE))
                if i == j:
                    s += REG_TIKHONOV
                gram[i][j] = s
        pinv = solve_complex_multi_rhs(gram, ah)

        self.pinv_r = [[0] * N_ACTIVE for _ in range(N_CP)]
        self.pinv_i = [[0] * N_ACTIVE for _ in range(N_CP)]
        for n in range(N_CP):
            for m in range(N_HALF):
                hr = round_half_even(pinv[n][m].real * (1 << Q_PINV))
                hi = round_half_even(pinv[n][m].imag * (1 << Q_PINV))
                self.pinv_r[n][m] = hr
                self.pinv_i[n][m] = hi
                self.pinv_r[n][N_ACTIVE - 1 - m] = hr
                self.pinv_i[n][N_ACTIVE - 1 - m] = -hi

        tw_r = [round_half_even(math.cos(-2.0 * math.pi * q / N_FFT) * 32767.0) for q in range(N_FFT)]
        tw_i = [round_half_even(math.sin(-2.0 * math.pi * q / N_FFT) * 32767.0) for q in range(N_FFT)]
        self.synth_r = [[tw_r[(b * n) & 255] for n in range(N_CP)] for b in self.active]
        self.synth_i = [[tw_i[(b * n) & 255] for n in range(N_CP)] for b in self.active]
        self.reset()

    def reset(self):
        self.obs_i = [0] * N_ACTIVE
        self.obs_q = [0] * N_ACTIVE
        self.h_iir_i = [0] * N_ACTIVE
        self.h_iir_q = [0] * N_ACTIVE
        self.have_iir = False

    def _blend(self, a: int, b: int, w_b_q15: int) -> int:
        wb = min(32768, int(w_b_q15))
        wa = 32768 - wb
        return sat_s(rha_sh(wa * int(a) + wb * int(b), 15), 16)[0]

    def run_job(self, obs_list, pilot_mode: int, stag_en: int, sym_idx: int,
                iir_en: int, iir_commit: int, alpha: int, lam: int, reset_before: int):
        if reset_before:
            self.reset()
        alpha = min(32768, int(alpha))
        lam = min(32768, int(lam))
        for raw_idx, oi, oq in obs_list:
            eff_idx = None
            if pilot_mode and stag_en:
                if 0 <= raw_idx < 14:
                    eff_idx = (self.base_idx[raw_idx] + 2 * (sym_idx & 7)) % N_ACTIVE
            elif 0 <= raw_idx < N_ACTIVE:
                eff_idx = raw_idx
            if eff_idx is not None:
                if pilot_mode:
                    self.obs_i[eff_idx] = self._blend(self.obs_i[eff_idx], oi, alpha)
                    self.obs_q[eff_idx] = self._blend(self.obs_q[eff_idx], oq, alpha)
                else:
                    self.obs_i[eff_idx] = oi
                    self.obs_q[eff_idx] = oq

        sat = 0
        cir_i = [0] * N_CP
        cir_q = [0] * N_CP
        for n in range(N_CP):
            pr_row = self.pinv_r[n]
            pi_row = self.pinv_i[n]
            ar = sum(pr_row[m] * self.obs_i[m] - pi_row[m] * self.obs_q[m] for m in range(N_ACTIVE))
            ai = sum(pr_row[m] * self.obs_q[m] + pi_row[m] * self.obs_i[m] for m in range(N_ACTIVE))
            ci, s1 = sat_s(rha_sh(ar, SH_ANAL), 18)
            cq, s2 = sat_s(rha_sh(ai, SH_ANAL), 18)
            cir_i[n] = ci
            cir_q[n] = cq
            sat |= s1 | s2

        h_out_i = [0] * N_ACTIVE
        h_out_q = [0] * N_ACTIVE
        for m in range(N_ACTIVE):
            sr_row = self.synth_r[m]
            si_row = self.synth_i[m]
            hr = sum(sr_row[n] * cir_i[n] - si_row[n] * cir_q[n] for n in range(N_CP))
            hi = sum(sr_row[n] * cir_q[n] + si_row[n] * cir_i[n] for n in range(N_CP))
            hei, s1 = sat_s(rha_sh(hr, SH_SYNTH), 16)
            heq, s2 = sat_s(rha_sh(hi, SH_SYNTH), 16)
            sat |= s1 | s2
            self.obs_i[m] = hei
            self.obs_q[m] = heq
            if iir_en and self.have_iir:
                hoi = self._blend(self.h_iir_i[m], hei, 32768 - lam)
                hoq = self._blend(self.h_iir_q[m], heq, 32768 - lam)
            else:
                hoi, hoq = hei, heq
            h_out_i[m] = hoi
            h_out_q[m] = hoq
            if iir_commit:
                self.h_iir_i[m] = hoi
                self.h_iir_q[m] = hoq
        if iir_commit:
            self.have_iir = True
        return h_out_i, h_out_q, cir_i, cir_q, sat


def _s16(hx: str) -> int:
    v = int(hx, 16) & 0xFFFF
    return v - 0x10000 if v >= 0x8000 else v


def _s18(hx: str) -> int:
    v = int(hx, 16) & 0x3FFFF
    return v - 0x40000 if v >= 0x20000 else v


def _energy_nmse_db(num: float, den: float) -> float:
    return 10.0 * math.log10(max(num / max(den, 1e-300), 1e-30))


class PhyEqMrcTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        if shutil.which(IVERILOG) is None or shutil.which(VVP) is None:
            raise unittest.SkipTest("iverilog/vvp not found on PATH")
        for f in RTL_FILES + (TB_FILE,):
            if not f.is_file():
                raise unittest.SkipTest(f"missing source: {f}")

        # Zero-fallback parameter load from params/*.yaml
        cls.params = ParamStore(ROOT)
        cls.params.require(REQUIRED_PARAMS)
        assert cls.params.fallback_count == 0
        assert int(cls.params.get("fft_n")) == N_FFT
        assert int(cls.params.get("cp_samples")) == N_CP
        assert int(cls.params.get("active_sc_dl")) == N_ACTIVE
        assert int(cls.params.get("dl_pilot_stagger_step")) == 2
        assert pa.DL_PILOT_STAGGER_STEP == 2
        assert zs.N_FFT == N_FFT and zs.N_CP == N_CP and zs.N_ZC == N_ACTIVE

        cls.ts_ns = 1e9 / float(cls.params.get("f_s"))
        cls.sym_samples = int(cls.params.get("sym_samples"))
        cls.guard_samples = int(cls.params.get("guard_samples"))
        cls.n_data_sym = int(cls.params.get("n_sym_dl_data"))
        cls.n_symbols = int(cls.params.get("n_sym_dl_sync")) + cls.n_data_sym
        cls.zc_roots = tuple(int(r) for r in cls.params.get("zc_roots"))
        cls.gate_nmse_db = float(cls.params.get("dl_nmse_gate_db"))
        cls.gate_tau_max_ns = float(cls.params.get("dl_est_tau_rms_max_ns"))
        cls.snr_nominal_db = float(cls.params.get("dl_snr_nominal_db"))

        cls.mirror = FixedSmootherMirror()
        cls.nat_fft = cls.mirror.active_fft
        cls._tmp = tempfile.TemporaryDirectory(prefix="phy_eq_mrc_")
        cls.build = Path(cls._tmp.name)

        cls._build_vectors()
        cls._compile()
        cls.run1 = cls._run_sim()

    @classmethod
    def tearDownClass(cls):
        tmp = getattr(cls, "_tmp", None)
        if tmp is not None:
            tmp.cleanup()

    @classmethod
    def _build_vectors(cls):
        cls.sm_jobs = []
        cls.eq_jobs = []
        cls.mrc_jobs = []
        cls._mrc_raw = []

        sm_hdr_lines: List[str] = []
        sm_obs_lines: List[str] = []

        def add_sm_job(tag, obs_list, pilot_mode=0, stag_en=0, sym_idx=0,
                       iir_en=0, iir_commit=0, alpha=ALPHA_DEF_Q15,
                       lam=LAMBDA_DEF_Q15, reset_before=1, h_true=None,
                       raw_err=None, extra=None):
            flags = (
                (pilot_mode & 1)
                | ((stag_en & 1) << 1)
                | ((iir_en & 1) << 2)
                | ((iir_commit & 1) << 3)
                | ((reset_before & 1) << 4)
                | ((sym_idx & 0xF) << 8)
            )
            sm_hdr_lines.append(f"{flags:04x}{alpha:04x}{lam:04x}{len(obs_list):04x}{0:04x}")
            for idx, oi, oq in obs_list:
                sm_obs_lines.append(f"{idx & 0xFF:02x}{oi & 0xFFFF:04x}{oq & 0xFFFF:04x}")
            ehi, ehq, eci, ecq, esat = cls.mirror.run_job(
                obs_list, pilot_mode, stag_en, sym_idx, iir_en, iir_commit, alpha, lam, reset_before
            )
            cls.sm_jobs.append({
                "tag": tag, "exp_h_i": ehi, "exp_h_q": ehq,
                "exp_c_i": eci, "exp_c_q": ecq, "exp_sat": esat,
                "h_true": h_true, "raw_err": raw_err, "extra": extra or {},
            })
            return len(cls.sm_jobs) - 1

        def sim_frame(tau_ns: float, snr_db: float, k_db: Optional[float], seed_t: int, scen_idx: int):
            pdp = make_pdp(tau_ns, cls.ts_ns)
            rng = random.Random((42 << 16) ^ (scen_idx << 8) ^ seed_t)
            h = draw_channel(pdp, k_db, rng)
            h_pad = h + [0j] * (N_FFT - len(h))
            h_full = fft_radix2(h_pad, inverse=False)
            h_true = [h_full[b] for b in cls.nat_fft]
            root = cls.zc_roots[seed_t % len(cls.zc_roots)]
            tx, grids = build_frame(rng, root, cls.n_data_sym, cls.guard_samples)
            y = receive_frame(tx, h, snr_db, rng, cls.guard_samples, cls.sym_samples, cls.n_symbols)
            ls0 = [y[0][b] * grids[0][b].conjugate() for b in cls.nat_fft]
            obs0 = [(m, *quant_q12(ls0[m])) for m in range(N_ACTIVE)]
            raw_err = sum(abs(ls0[m] - h_true[m]) ** 2 for m in range(N_ACTIVE))
            return h_true, raw_err, obs0, y, grids

        # (A) Full 9-symbol frames (Sym0 init + Sym1..8 staggered pilot refine)
        cls.frame_eq_data = None
        for sc_i, snr_db in enumerate((cls.snr_nominal_db, SNR_LOW_DB)):
            h_true, raw_err, obs0, y, grids = sim_frame(cls.gate_tau_max_ns, snr_db, 0.0, 0, sc_i)
            j0 = add_sm_job(
                f"frame_{snr_db:g}_s0", obs0, pilot_mode=0, stag_en=0, sym_idx=0,
                reset_before=1, h_true=h_true, raw_err=raw_err,
                extra={"scen": f"frame_{snr_db:g}", "stage": "sym0"},
            )
            for s in range(1, cls.n_symbols):
                p_bins = [cls.mirror.active[(cls.mirror.base_idx[p] + 2 * (s & 7)) % N_ACTIVE]
                          for p in range(len(cls.mirror.base_idx))]
                assert set(p_bins) == set(pa.dl_pilots_for_symbol(s))
                obs_p = []
                for p, b in enumerate(p_bins):
                    fb = b % N_FFT
                    z = y[s][fb] / grids[s][fb]
                    obs_p.append((p, *quant_q12(z)))
                stage = "refined" if s == cls.n_symbols - 1 else f"s{s}"
                add_sm_job(
                    f"frame_{snr_db:g}_s{s}", obs_p, pilot_mode=1, stag_en=1, sym_idx=s,
                    reset_before=0, h_true=h_true, raw_err=raw_err,
                    extra={"scen": f"frame_{snr_db:g}", "stage": stage},
                )
            if snr_db == cls.snr_nominal_db:
                cls.frame_eq_data = (j0, h_true, snr_db)

        # (B) Explicit-index pilot update (stagger_idx_en=0) + DL IIR lambda=0.9
        h_f1, raw1, obs1, _, _ = sim_frame(100.0, cls.snr_nominal_db, 0.0, 1, 10)
        h_f2, raw2, obs2, _, _ = sim_frame(100.0, cls.snr_nominal_db, 0.0, 2, 10)
        add_sm_job("iir_f1", obs1, pilot_mode=0, iir_en=1, iir_commit=1,
                   lam=LAMBDA_DEF_Q15, reset_before=1, h_true=h_f1, raw_err=raw1)
        add_sm_job("iir_f2", obs2, pilot_mode=0, iir_en=1, iir_commit=1,
                   lam=LAMBDA_DEF_Q15, reset_before=0, h_true=h_f2, raw_err=raw2)
        pil_direct = [(m, *quant_q12(complex(1.2, -0.4))) for m in (0, 10, 91, 92, 150, 183)]
        add_sm_job("direct_pilot", pil_direct, pilot_mode=1, stag_en=0, sym_idx=2,
                   iir_en=0, iir_commit=0, alpha=ALPHA_DEF_Q15, reset_before=0)

        # (C) Multipath NMSE sweep: in-gate (25, 100, 200 ns + 250 ns) & 1200 ns stress
        sweep_specs = (
            ("tau25_42dB", 25.0, cls.snr_nominal_db, 0.0, 4, "in_gate"),
            ("tau100_42dB", 100.0, cls.snr_nominal_db, 0.0, 4, "in_gate"),
            ("tau200_42dB", cls.gate_tau_max_ns, cls.snr_nominal_db, 0.0, 6, "in_gate"),
            ("tau200_30dB", cls.gate_tau_max_ns, SNR_LOW_DB, 0.0, 4, "in_gate"),
            ("tau250_42dB", 250.0, cls.snr_nominal_db, 0.0, 4, "beyond_gate"),
            ("tau1200_42dB_stress", 1200.0, cls.snr_nominal_db, 0.0, 4, "stress"),
        )
        for sidx, (sname, tau, snr, kdb, ntr, region) in enumerate(sweep_specs):
            for t in range(ntr):
                h_t, r_e, obs0, _, _ = sim_frame(tau, snr, kdb, t, 20 + sidx)
                add_sm_job(
                    f"{sname}_t{t}", obs0, pilot_mode=0, reset_before=1,
                    h_true=h_t, raw_err=r_e, extra={"scen": sname, "region": region},
                )

        # (D) Saturation safety stress on smoother: alternating rail inputs
        rail_obs = [(m, 32767 if (m & 1) else -32768, -32768 if (m & 1) else 32767)
                    for m in range(N_ACTIVE)]
        add_sm_job("sm_sat_stress", rail_obs, pilot_mode=0, reset_before=1,
                   extra={"scen": "sat_stress"})

        # ---------------- EQ vectors (phy_eq_1tap) ----------------
        def add_eq(tag, y_i, y_q, h_i, h_q, sigma2, mode_mmse, meta=None):
            cls.eq_jobs.append({
                "tag": tag, "y": (y_i, y_q), "h": (h_i, h_q),
                "sigma2": sigma2, "mode": mode_mmse,
                "exp0": eq_mirror(y_i, y_q, h_i, h_q, sigma2, mode_mmse, sat_sym=False),
                "exp1": eq_mirror(y_i, y_q, h_i, h_q, sigma2, mode_mmse, sat_sym=True),
                "meta": meta or {},
            })

        eq_edges = [
            ("zf_div0", 4096, -2048, 0, 0, 0, 0),
            ("mmse_h0", 4096, -2048, 0, 0, 16777216, 1),
            ("zf_unit", 4096, -4096, 4096, 0, 0, 0),
            ("zf_rot90", 0, 4096, 0, 4096, 0, 0),
            ("zf_sat_pos", 4096, -4096, 1, 0, 0, 0),
            ("zf_exact_min", -8, 8, 1, 0, 0, 0),
            ("zf_neg_over", -9, 9, 1, 0, 0, 0),
            ("zf_all_rail", -32768, -32768, -32768, -32768, 0, 0),
            ("mmse_max_sig", -32768, 32767, -32768, -32768, 0xFFFFFFFF, 1),
            ("zf_round_sat_pos", 8224, 0, 255, 0, 197119, 1),
            ("zf_round_sat_neg", -8224, 0, 255, 0, 197119, 1),
            ("zf_tiny_h_sat", 32767, -32768, 1, 1, 0, 0),
            ("mmse_tiny_h_safe", 32767, -32768, 1, 1, 16777216, 1),
        ]
        for args in eq_edges:
            add_eq(*args)

        py_rng = random.Random(2026)
        for idx in range(60):
            mode = idx & 1
            hi = py_rng.randint(-12000, 12000)
            hq = py_rng.randint(-12000, 12000)
            yi = py_rng.randint(-20000, 20000)
            yq = py_rng.randint(-20000, 20000)
            sig2 = py_rng.choice([0, 1, 965, 16777, 167772, 16777216, 0xFFFFFFFF])
            add_eq(f"eq_rand_{idx}", yi, yq, hi, hq, sig2, mode)

        # End-to-end 16-QAM DL chain using RTL smoother's own estimated H
        j0, h_true, snr_db = cls.frame_eq_data
        est_h_i = cls.sm_jobs[j0]["exp_h_i"]
        est_h_q = cls.sm_jobs[j0]["exp_h_q"]
        sig2_dl = int(round((10.0 ** (-snr_db / 10.0)) * (1 << 24)))
        qam_levels = tuple(v / math.sqrt(10.0) for v in (-3.0, -1.0, 1.0, 3.0))
        q_rng = random.Random(2027)
        noise_std_dl = math.sqrt((10.0 ** (-snr_db / 10.0)) / 2.0)
        cls.dl_qam_start = len(cls.eq_jobs)
        for m in range(N_ACTIVE):
            x_true = complex(qam_levels[q_rng.randrange(4)], qam_levels[q_rng.randrange(4)])
            w = complex(q_rng.gauss(0.0, noise_std_dl), q_rng.gauss(0.0, noise_std_dl))
            yi, yq = quant_q12(h_true[m] * x_true + w)
            add_eq(
                f"dl16qam_m{m}", yi, yq, est_h_i[m], est_h_q[m],
                sig2_dl, 1, meta={"x_true": x_true, "h_true_pow2": abs(h_true[m]) ** 2},
            )
        cls.dl_qam_end = len(cls.eq_jobs)

        # ---------------- MRC vectors (phy_ul_mrc_2x2) ----------------
        def add_mrc(tag, y0i, y0q, h0i, h0q, y1i, y1q, h1i, h1q, sigma2, mode_mmse, meta=None):
            cls.mrc_jobs.append({
                "tag": tag,
                "exp0": mrc_mirror(y0i, y0q, h0i, h0q, y1i, y1q, h1i, h1q, sigma2, mode_mmse, False),
                "exp1": mrc_mirror(y0i, y0q, h0i, h0q, y1i, y1q, h1i, h1q, sigma2, mode_mmse, True),
                "meta": meta or {},
            })
            cls._mrc_raw.append((mode_mmse, y0i, y0q, h0i, h0q, y1i, y1q, h1i, h1q, sigma2))

        mrc_edges = [
            ("mrc_zf_div0", 4096, -2048, 0, 0, 4096, 2048, 0, 0, 0, 0),
            ("mrc_mmse_h0", 4096, -2048, 0, 0, 4096, 2048, 0, 0, 16777216, 1),
            ("mrc_only_ant1", 32767, -32768, 0, 0, 2048, -4096, 4096, 0, 0, 0),
            ("mrc_only_ant0", 2048, -4096, 4096, 0, 32767, -32768, 0, 0, 0, 0),
            ("mrc_zf_sat", 4096, -4096, 1, 0, 4096, -4096, 1, 0, 0, 0),
            ("mrc_exact_min", -8, 8, 1, 0, 0, 0, 0, 0, 0, 0),
            ("mrc_neg_over", -9, 9, 1, 0, -9, 9, 1, 0, 0, 0),
            ("mrc_all_rail", -32768, -32768, -32768, -32768, -32768, -32768, -32768, -32768, 0, 0),
            ("mrc_all_rail_sig", -32768, -32768, -32768, -32768, -32768, -32768, -32768, -32768, 0xFFFFFFFF, 1),
            ("mrc_round_pos", 8224, 0, 255, 0, 0, 0, 0, 0, 197119, 1),
            ("mrc_round_neg", -8224, 0, 255, 0, 0, 0, 0, 0, 197119, 1),
        ]
        for args in mrc_edges:
            add_mrc(*args)

        for idx in range(60):
            mode = idx & 1
            vals = [py_rng.randint(-12000, 12000) for _ in range(8)]
            sig2 = py_rng.choice([0, 1, 965, 16777, 167772, 16777216, 0xFFFFFFFF])
            add_mrc(f"mrc_rand_{idx}", *vals, sig2, mode)

        # UL 2x2 MRC diversity test vs 1-ant EQ across 200 ns K=0 dB multipath
        cls.mrc_div_ranges = {}
        cls.eq1_div_ranges = {}
        pdp_ul = make_pdp(cls.gate_tau_max_ns, cls.ts_ns)
        for snr_ul in (15.0, 30.0):
            m_start = len(cls.mrc_jobs)
            e_start = len(cls.eq_jobs)
            sig2_ul = int(round((10.0 ** (-snr_ul / 10.0)) * (1 << 24)))
            noise_std = math.sqrt((10.0 ** (-snr_ul / 10.0)) / 2.0)
            for t in range(3):
                ur = random.Random((99 << 16) ^ (int(snr_ul) << 8) ^ t)
                h0_t = draw_channel(pdp_ul, 0.0, ur)
                h1_t = draw_channel(pdp_ul, 0.0, ur)
                h0_f = fft_radix2(h0_t + [0j] * (N_FFT - len(h0_t)), inverse=False)
                h1_f = fft_radix2(h1_t + [0j] * (N_FFT - len(h1_t)), inverse=False)
                for m, fb in enumerate(cls.nat_fft):
                    ang = math.pi / 4.0 + ur.randrange(4) * (math.pi / 2.0)
                    x_s = complex(math.cos(ang), math.sin(ang))
                    w0 = complex(ur.gauss(0.0, noise_std), ur.gauss(0.0, noise_std))
                    w1 = complex(ur.gauss(0.0, noise_std), ur.gauss(0.0, noise_std))
                    y0i, y0q = quant_q12(h0_f[fb] * x_s + w0)
                    h0i, h0q = quant_q12(h0_f[fb])
                    y1i, y1q = quant_q12(h1_f[fb] * x_s + w1)
                    h1i, h1q = quant_q12(h1_f[fb])
                    add_mrc(f"ul_mrc_{snr_ul:g}_t{t}_m{m}", y0i, y0q, h0i, h0q, y1i, y1q, h1i, h1q,
                            sig2_ul, 1, meta={"x_true": x_s})
                    add_eq(f"ul_1ant_{snr_ul:g}_t{t}_m{m}", y0i, y0q, h0i, h0q,
                           sig2_ul, 1, meta={"x_true": x_s})
            cls.mrc_div_ranges[snr_ul] = (m_start, len(cls.mrc_jobs))
            cls.eq1_div_ranges[snr_ul] = (e_start, len(cls.eq_jobs))

        # Write stimulus .mem files into temporary build dir
        (cls.build / "sm_hdr.mem").write_text("\n".join(sm_hdr_lines) + "\n", encoding="ascii")
        (cls.build / "sm_obs.mem").write_text("\n".join(sm_obs_lines) + "\n", encoding="ascii")
        eq_lines = [
            f"{j['mode']:02x}{j['y'][0] & 0xFFFF:04x}{j['y'][1] & 0xFFFF:04x}"
            f"{j['h'][0] & 0xFFFF:04x}{j['h'][1] & 0xFFFF:04x}{j['sigma2']:08x}"
            for j in cls.eq_jobs
        ]
        (cls.build / "eq_vec.mem").write_text("\n".join(eq_lines) + "\n", encoding="ascii")
        mrc_lines = [
            f"{r[0]:02x}{r[1] & 0xFFFF:04x}{r[2] & 0xFFFF:04x}{r[3] & 0xFFFF:04x}{r[4] & 0xFFFF:04x}"
            f"{r[5] & 0xFFFF:04x}{r[6] & 0xFFFF:04x}{r[7] & 0xFFFF:04x}{r[8] & 0xFFFF:04x}{r[9]:08x}"
            for r in cls._mrc_raw
        ]
        (cls.build / "mrc_vec.mem").write_text("\n".join(mrc_lines) + "\n", encoding="ascii")

    @classmethod
    def _compile(cls):
        cls.image = cls.build / "tb_phy_eq_mrc.vvp"
        cmd = [IVERILOG, "-g2012", "-Wall", "-s", "tb_phy_eq_mrc", "-o", str(cls.image)]
        cmd += [str(p) for p in RTL_FILES] + [str(TB_FILE)]
        proc = subprocess.run(cmd, cwd=str(cls.build), capture_output=True,
                              text=True, timeout=COMPILE_TIMEOUT)
        cls.compile_out = (proc.stdout + proc.stderr).strip()
        if proc.returncode != 0:
            raise AssertionError(f"iverilog -g2012 -Wall failed (rc={proc.returncode}):\n{cls.compile_out}")

    @classmethod
    def _run_sim(cls):
        plusargs = [
            f"+n_sm={len(cls.sm_jobs)}",
            f"+n_eq={len(cls.eq_jobs)}",
            f"+n_mrc={len(cls.mrc_jobs)}",
        ]
        proc = subprocess.run([VVP, str(cls.image)] + plusargs, cwd=str(cls.build),
                              capture_output=True, text=True, timeout=SIM_TIMEOUT)
        if proc.returncode != 0:
            raise AssertionError(f"vvp failed (rc={proc.returncode}):\n{proc.stdout}{proc.stderr}")
        sm_h = (cls.build / "sm_out_h.hex").read_text(encoding="ascii").splitlines()
        sm_c = (cls.build / "sm_out_cir.hex").read_text(encoding="ascii").splitlines()
        sm_f = (cls.build / "sm_out_flg.hex").read_text(encoding="ascii").splitlines()
        eq_o = (cls.build / "eq_out.hex").read_text(encoding="ascii").splitlines()
        mrc_o = (cls.build / "mrc_out.hex").read_text(encoding="ascii").splitlines()
        return {
            "log": proc.stdout + proc.stderr,
            "sm_h": sm_h, "sm_c": sm_c, "sm_f": sm_f,
            "eq_o": eq_o, "mrc_o": mrc_o,
        }

    def test_clean_wall_elaboration(self):
        self.assertEqual(self.compile_out, "", f"iverilog -g2012 -Wall emitted warnings:\n{self.compile_out}")

    def test_tb_pass_marker_and_coverage(self):
        log = self.run1["log"]
        self.assertNotIn("FAIL", log)
        self.assertIn("PASS: tb_phy_eq_mrc complete", log)
        self.assertEqual(log.count("PASS:"), 1)
        self.assertIn("cyc=1661", log)
        self.assertIn("reset=4", log)
        self.assertIn("oob=2", log)
        self.assertIn("stall=1", log)
        self.assertIn("x=0", log)

    def test_smoother_bit_exact_and_cp_support(self):
        sm_h = self.run1["sm_h"]
        sm_c = self.run1["sm_c"]
        sm_f = self.run1["sm_f"]
        self.assertEqual(len(sm_h), len(self.sm_jobs) * N_ACTIVE)
        self.assertEqual(len(sm_c), len(self.sm_jobs) * N_CP)
        self.assertEqual(len(sm_f), len(self.sm_jobs))

        sat_seen = False
        for j, job in enumerate(self.sm_jobs):
            _, sat = (int(x) for x in sm_f[j].split())
            self.assertEqual(sat, job["exp_sat"], f"{job['tag']}: sat mismatch")
            if job["tag"] == "sm_sat_stress":
                self.assertEqual(sat, 1, "saturation stress must assert sat_flag")
                sat_seen = True

            for m in range(N_ACTIVE):
                ri_s, rq_s = sm_h[j * N_ACTIVE + m].split()
                ri, rq = _s16(ri_s), _s16(rq_s)
                self.assertEqual((ri, rq), (job["exp_h_i"][m], job["exp_h_q"][m]),
                                 f"{job['tag']} h[{m}] mismatch")
                self.assertGreaterEqual(ri, -32768)
                self.assertLessEqual(ri, 32767)
                self.assertGreaterEqual(rq, -32768)
                self.assertLessEqual(rq, 32767)

            for n in range(N_CP):
                ci_s, cq_s = sm_c[j * N_CP + n].split()
                ci, cq = _s18(ci_s), _s18(cq_s)
                self.assertEqual((ci, cq), (job["exp_c_i"][n], job["exp_c_q"][n]),
                                 f"{job['tag']} cir[{n}] mismatch")
                self.assertGreaterEqual(ci, -131072)
                self.assertLessEqual(ci, 131071)
                self.assertGreaterEqual(cq, -131072)
                self.assertLessEqual(cq, 131071)
        self.assertTrue(sat_seen)

    def test_smoother_multipath_nmse_and_sr1_gate(self):
        gate_db = self.gate_nmse_db
        self.assertEqual(self.params.fallback_count, 0)
        sm_h = self.run1["sm_h"]

        acc: Dict[Tuple[str, str], List[float]] = {}
        for j, job in enumerate(self.sm_jobs):
            if job["h_true"] is None:
                continue
            sc = job["extra"].get("scen")
            stage = job["extra"].get("stage")
            if sc is None:
                continue
            key = (sc, stage) if stage else (sc, "sym0")
            h_rtl = [
                complex(_s16(sm_h[j * N_ACTIVE + m].split()[0]),
                        _s16(sm_h[j * N_ACTIVE + m].split()[1])) / 4096.0
                for m in range(N_ACTIVE)
            ]
            err = sum(abs(h_rtl[m] - job["h_true"][m]) ** 2 for m in range(N_ACTIVE))
            den = sum(abs(job["h_true"][m]) ** 2 for m in range(N_ACTIVE))
            prev = acc.get(key, [0.0, 0.0, 0.0])
            prev[0] += err
            prev[1] += den
            prev[2] += job["raw_err"]
            acc[key] = prev

        for key in (
            ("frame_42.4", "sym0"), ("frame_42.4", "refined"),
            ("frame_30", "sym0"), ("frame_30", "refined"),
            ("tau25_42dB", "sym0"), ("tau100_42dB", "sym0"),
            ("tau200_42dB", "sym0"), ("tau200_30dB", "sym0"),
            ("tau250_42dB", "sym0"),
        ):
            err, den, raw_e = acc[key]
            nmse_db = _energy_nmse_db(err, den)
            raw_db = _energy_nmse_db(raw_e, den)
            self.assertLessEqual(nmse_db, -20.0, f"{key}: {nmse_db:.2f} dB > -20 dB")
            self.assertLessEqual(nmse_db, gate_db, f"{key}: {nmse_db:.2f} dB > SR-1 {gate_db} dB")
            self.assertLess(nmse_db, raw_db, f"{key}: no smoothing gain ({nmse_db:.2f} >= {raw_db:.2f})")

        n_s0_30 = _energy_nmse_db(acc[("frame_30", "sym0")][0], acc[("frame_30", "sym0")][1])
        n_ref_30 = _energy_nmse_db(acc[("frame_30", "refined")][0], acc[("frame_30", "refined")][1])
        self.assertLess(n_ref_30, n_s0_30, f"30 dB refine {n_ref_30:.2f} >= sym0 {n_s0_30:.2f}")

        s_err, s_den, _ = acc[("tau1200_42dB_stress", "sym0")]
        stress_db = _energy_nmse_db(s_err, s_den)
        self.assertGreater(stress_db, gate_db, f"1200 ns stress unexpectedly passed: {stress_db:.2f} dB")

        # Strict [0..CP-1] CIR time-support check
        j0 = self.frame_eq_data[0]
        h_rtl_200 = [
            complex(_s16(sm_h[j0 * N_ACTIVE + m].split()[0]),
                    _s16(sm_h[j0 * N_ACTIVE + m].split()[1])) / 4096.0
            for m in range(N_ACTIVE)
        ]
        cir_rtl = [
            complex(_s18(self.run1["sm_c"][j0 * N_CP + n].split()[0]),
                    _s18(self.run1["sm_c"][j0 * N_CP + n].split()[1])) / 8192.0
            for n in range(N_CP)
        ]
        h_full = fft_radix2(cir_rtl + [0j] * (N_FFT - N_CP), inverse=False)
        td = fft_radix2(h_full, inverse=True)
        self.assertLess(max(abs(v) for v in td[N_CP:]), 1e-12)
        max_bin_err = max(abs(h_rtl_200[m] - h_full[self.nat_fft[m]]) for m in range(N_ACTIVE))
        self.assertLess(max_bin_err, 5e-4)

    def test_eq_1tap_bit_exact_and_dl_16qam(self):
        eq_o = self.run1["eq_o"]
        self.assertEqual(len(eq_o), len(self.eq_jobs))
        for i, job in enumerate(self.eq_jobs):
            toks = eq_o[i].split()
            got0 = (_s16(toks[0]), _s16(toks[1]), int(toks[2], 16), int(toks[3]), int(toks[4]))
            got1 = (_s16(toks[5]), _s16(toks[6]), int(toks[2], 16), int(toks[7]), int(toks[8]))
            self.assertEqual(got0, job["exp0"], f"{job['tag']} SAT_SYM=0 mismatch")
            self.assertEqual(got1, job["exp1"], f"{job['tag']} SAT_SYM=1 mismatch")

        err = den = 0.0
        sym_errs = 0
        qam_levels = tuple(v / math.sqrt(10.0) for v in (-3.0, -1.0, 1.0, 3.0))
        max_hp2_err = 0.0
        for i in range(self.dl_qam_start, self.dl_qam_end):
            toks = eq_o[i].split()
            xh = complex(_s16(toks[0]), _s16(toks[1])) / 4096.0
            hp2 = int(toks[2], 16) / float(1 << 24)
            xt = self.eq_jobs[i]["meta"]["x_true"]
            err += abs(xh - xt) ** 2
            den += abs(xt) ** 2
            dec_r = min(qam_levels, key=lambda lv: abs(lv - xh.real))
            dec_i = min(qam_levels, key=lambda lv: abs(lv - xh.imag))
            if abs(dec_r - xt.real) > 1e-9 or abs(dec_i - xt.imag) > 1e-9:
                sym_errs += 1
            max_hp2_err = max(max_hp2_err, abs(hp2 - self.eq_jobs[i]["meta"]["h_true_pow2"]))
        evm_db = _energy_nmse_db(err, den)
        self.assertLessEqual(evm_db, -20.0, f"16-QAM DL EQ EVM {evm_db:.2f} dB > -20 dB")
        self.assertEqual(sym_errs, 0, f"16-QAM symbol errors: {sym_errs}")
        self.assertLess(max_hp2_err, 0.02, f"|H|^2 error {max_hp2_err}")

    def test_ul_mrc_2x2_bit_exact_and_diversity_gain(self):
        mrc_o = self.run1["mrc_o"]
        eq_o = self.run1["eq_o"]
        self.assertEqual(len(mrc_o), len(self.mrc_jobs))
        for i, job in enumerate(self.mrc_jobs):
            toks = mrc_o[i].split()
            got0 = (_s16(toks[0]), _s16(toks[1]), int(toks[2], 16), int(toks[3]), int(toks[4]))
            got1 = (_s16(toks[5]), _s16(toks[6]), int(toks[2], 16), int(toks[7]), int(toks[8]))
            self.assertEqual(got0, job["exp0"], f"{job['tag']} SAT_SYM=0 mismatch")
            self.assertEqual(got1, job["exp1"], f"{job['tag']} SAT_SYM=1 mismatch")

        for snr_ul in (15.0, 30.0):
            ms, me = self.mrc_div_ranges[snr_ul]
            es, ee = self.eq1_div_ranges[snr_ul]
            m_err = m_den = e_err = e_den = 0.0
            for i in range(ms, me):
                t = mrc_o[i].split()
                xh = complex(_s16(t[0]), _s16(t[1])) / 4096.0
                xt = self.mrc_jobs[i]["meta"]["x_true"]
                m_err += abs(xh - xt) ** 2
                m_den += abs(xt) ** 2
            for i in range(es, ee):
                t = eq_o[i].split()
                xh = complex(_s16(t[0]), _s16(t[1])) / 4096.0
                xt = self.eq_jobs[i]["meta"]["x_true"]
                e_err += abs(xh - xt) ** 2
                e_den += abs(xt) ** 2
            mrc_db = _energy_nmse_db(m_err, m_den)
            eq1_db = _energy_nmse_db(e_err, e_den)
            self.assertLess(mrc_db, eq1_db - 2.0,
                            f"SNR={snr_ul}: MRC {mrc_db:.2f} dB did not beat 1-ant {eq1_db:.2f} dB by >2 dB")
            if snr_ul == 30.0:
                self.assertLessEqual(mrc_db, -20.0, f"UL MRC 30 dB NMSE {mrc_db:.2f} dB > -20 dB")

    def test_deterministic_rerun(self):
        run2 = self._run_sim()
        self.assertEqual(self.run1["log"], run2["log"])
        self.assertEqual(self.run1["sm_h"], run2["sm_h"])
        self.assertEqual(self.run1["sm_c"], run2["sm_c"])
        self.assertEqual(self.run1["eq_o"], run2["eq_o"])
        self.assertEqual(self.run1["mrc_o"], run2["mrc_o"])


if __name__ == "__main__":
    unittest.main()
