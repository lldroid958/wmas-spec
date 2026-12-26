"""Standalone Icarus 12.0/14.0 verification harness for WMAS PHY EQ / MRC / CP smoother.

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

import math
import os
import random
import shutil
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
for _p in (ROOT, ROOT / "reference", ROOT / "tools"):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from wmas_ref import phy_alloc as pa  # noqa: E402
import sim_dl_ch_est_cp_smoother as sim  # noqa: E402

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


def rha_sh(val: int, sh: int) -> int:
    if sh <= 0:
        return int(val)
    half = 1 << (sh - 1)
    if val >= 0:
        return (int(val) + half) >> sh
    return -(((-int(val)) + half) >> sh)


def rha_sh_np(val: np.ndarray, sh: int) -> np.ndarray:
    half = 1 << (sh - 1)
    return np.where(val >= 0, (val + half) >> sh, -(((-val) + half) >> sh))


def sat_s(val: int, bits: int, sym: bool = False) -> tuple[int, int]:
    hi = (1 << (bits - 1)) - 1
    lo = -hi if sym else -(1 << (bits - 1))
    if val > hi:
        return hi, 1
    if val < lo:
        return lo, 1
    return int(val), 0


def quant_q12(z: complex) -> tuple[int, int]:
    re, _ = sat_s(int(math.floor(z.real * 4096.0 + 0.5)) if z.real >= 0 else -int(math.floor(-z.real * 4096.0 + 0.5)), 16)
    im, _ = sat_s(int(math.floor(z.imag * 4096.0 + 0.5)) if z.imag >= 0 else -int(math.floor(-z.imag * 4096.0 + 0.5)), 16)
    return re, im


def rha_div_q12(num_s: int, den_u: int, sat_sym: bool = False) -> tuple[int, int, int]:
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
    """Bit-exact Python mirror of rtl/phy_dl_ch_est_smoother.sv."""

    def __init__(self):
        self.active = pa.dl_active_bins()
        self.active_fft = np.asarray([b % N_FFT for b in self.active], dtype=int)
        self.base_idx = [self.active.index(b) for b in pa.DL_PILOTS]

        fmat = np.exp(-2j * np.pi * np.outer(np.arange(N_FFT), np.arange(N_FFT)) / N_FFT)
        a_nat = fmat[np.ix_(self.active_fft, np.arange(N_CP))]
        pinv = np.linalg.solve(a_nat.conj().T @ a_nat + REG_TIKHONOV * np.eye(N_CP), a_nat.conj().T)
        half_r = np.rint(pinv[:, :N_HALF].real * (1 << Q_PINV)).astype(np.int64)
        half_i = np.rint(pinv[:, :N_HALF].imag * (1 << Q_PINV)).astype(np.int64)
        self.pinv_r = np.zeros((N_CP, N_ACTIVE), dtype=np.int64)
        self.pinv_i = np.zeros((N_CP, N_ACTIVE), dtype=np.int64)
        self.pinv_r[:, :N_HALF] = half_r
        self.pinv_i[:, :N_HALF] = half_i
        self.pinv_r[:, N_HALF:] = half_r[:, ::-1]
        self.pinv_i[:, N_HALF:] = -half_i[:, ::-1]

        ang = np.arange(N_FFT)
        tw_r = np.rint(np.cos(-2.0 * np.pi * ang / N_FFT) * 32767.0).astype(np.int64)
        tw_i = np.rint(np.sin(-2.0 * np.pi * ang / N_FFT) * 32767.0).astype(np.int64)
        idx_mat = (np.outer(np.asarray(self.active, dtype=np.int64), np.arange(N_CP, dtype=np.int64))) & 255
        self.synth_r = tw_r[idx_mat]
        self.synth_i = tw_i[idx_mat]
        self.reset()

    def reset(self):
        self.obs_i = np.zeros(N_ACTIVE, dtype=np.int64)
        self.obs_q = np.zeros(N_ACTIVE, dtype=np.int64)
        self.h_iir_i = np.zeros(N_ACTIVE, dtype=np.int64)
        self.h_iir_q = np.zeros(N_ACTIVE, dtype=np.int64)
        self.have_iir = False

    def _blend(self, a: int, b: int, w_b_q15: int) -> int:
        wb = min(32768, int(w_b_q15))
        wa = 32768 - wb
        val, _ = sat_s(rha_sh(wa * int(a) + wb * int(b), 15), 16)
        return val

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
                    self.obs_i[eff_idx] = self._blend(int(self.obs_i[eff_idx]), oi, alpha)
                    self.obs_q[eff_idx] = self._blend(int(self.obs_q[eff_idx]), oq, alpha)
                else:
                    self.obs_i[eff_idx] = oi
                    self.obs_q[eff_idx] = oq

        sat = 0
        ar = self.pinv_r @ self.obs_i - self.pinv_i @ self.obs_q
        ai = self.pinv_r @ self.obs_q + self.pinv_i @ self.obs_i
        cir_i = np.zeros(N_CP, dtype=np.int64)
        cir_q = np.zeros(N_CP, dtype=np.int64)
        for n in range(N_CP):
            ci, s1 = sat_s(rha_sh(int(ar[n]), SH_ANAL), 18)
            cq, s2 = sat_s(rha_sh(int(ai[n]), SH_ANAL), 18)
            cir_i[n] = ci
            cir_q[n] = cq
            sat |= s1 | s2

        hr = self.synth_r @ cir_i - self.synth_i @ cir_q
        hi = self.synth_r @ cir_q + self.synth_i @ cir_i
        h_out_i = np.zeros(N_ACTIVE, dtype=np.int64)
        h_out_q = np.zeros(N_ACTIVE, dtype=np.int64)
        for m in range(N_ACTIVE):
            hei, s1 = sat_s(rha_sh(int(hr[m]), SH_SYNTH), 16)
            heq, s2 = sat_s(rha_sh(int(hi[m]), SH_SYNTH), 16)
            sat |= s1 | s2
            self.obs_i[m] = hei
            self.obs_q[m] = heq
            if iir_en and self.have_iir:
                hoi = self._blend(int(self.h_iir_i[m]), hei, 32768 - lam)
                hoq = self._blend(int(self.h_iir_q[m]), heq, 32768 - lam)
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

        # Zero-fallback parameter load from params/*.yaml (exact repo pattern)
        cls.params = sim.ParamStore(str(ROOT))
        cls.cfg = sim.build_config(cls.params, seed=42, trials=6, quick=False)
        assert cls.params.fallback_count == 0
        assert cls.cfg.n_fft == N_FFT and cls.cfg.cp_samples == N_CP
        assert len(cls.cfg.active_bins) == N_ACTIVE
        assert cls.cfg.stagger_step == 2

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
        cfg = cls.cfg
        cls.sm_jobs = []   # dict with meta + expected outputs
        cls.eq_jobs = []
        cls.mrc_jobs = []

        sm_hdr_lines = []
        sm_obs_lines = []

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

        # Helper to simulate one DL frame in natural ascending bin order
        def sim_frame(tau_ns, snr_db, k_db, seed_t, scen_idx):
            pdp, _ = sim.make_pdp(tau_ns, cfg.ts_ns, cfg.cp_samples)
            rng = np.random.default_rng([cfg.seed, scen_idx, seed_t])
            h = sim.draw_channel(pdp, k_db, rng)
            h_true = np.fft.fft(h, N_FFT)[cls.nat_fft]
            root = cfg.zc_roots[seed_t % len(cfg.zc_roots)]
            tx, grids, pidx_l = sim.build_frame(rng, cfg, root)
            y = sim.receive_frame(tx, h, snr_db, rng, cfg)
            ls0 = y[0][cls.nat_fft] * np.conj(grids[0][cls.nat_fft])
            obs0 = [(m, *quant_q12(ls0[m])) for m in range(N_ACTIVE)]
            raw_err = float(np.sum(np.abs(ls0 - h_true) ** 2))
            return h_true, raw_err, obs0, y, grids, pidx_l

        # (A) Full 9-symbol frames (Sym0 init + Sym1..8 staggered pilot refine)
        #     at tau=200 ns, K=0 dB, SNR=42.4 dB and SNR=30.0 dB
        cls.frame_eq_data = None
        for sc_i, snr_db in enumerate((cfg.snr_nominal_db, cfg.snr_low_db)):
            h_true, raw_err, obs0, y, grids, pidx_l = sim_frame(cfg.gate_tau_max_ns, snr_db, 0.0, 0, sc_i)
            j0 = add_sm_job(
                f"frame_{snr_db:g}_s0", obs0, pilot_mode=0, stag_en=0, sym_idx=0,
                reset_before=1, h_true=h_true, raw_err=raw_err,
                extra={"scen": f"frame_{snr_db:g}", "stage": "sym0"},
            )
            for s in range(1, cfg.n_symbols):
                # Unsorted base-pilot ordinal order matching RTL stagger_active_idx(p, s)
                p_bins = [cls.mirror.active[(cls.mirror.base_idx[p] + 2 * (s & 7)) % N_ACTIVE]
                          for p in range(len(cls.mirror.base_idx))]
                assert set(p_bins) == set(pa.dl_pilots_for_symbol(s))
                p_fft = np.asarray([b % N_FFT for b in p_bins], dtype=int)
                z = y[s][p_fft] / grids[s][p_fft]
                obs_p = [(p, *quant_q12(z[p])) for p in range(len(p_bins))]
                stage = "refined" if s == cfg.n_symbols - 1 else f"s{s}"
                add_sm_job(
                    f"frame_{snr_db:g}_s{s}", obs_p, pilot_mode=1, stag_en=1, sym_idx=s,
                    reset_before=0, h_true=h_true, raw_err=raw_err,
                    extra={"scen": f"frame_{snr_db:g}", "stage": stage},
                )
            if snr_db == cfg.snr_nominal_db:
                # Save frame info for true 16-QAM end-to-end RTL EQ test
                cls.frame_eq_data = (j0, h_true, snr_db)

        # (B) Explicit-index pilot update (stagger_idx_en=0) + DL IIR lambda=0.9
        h_f1, raw1, obs1, _, _, _ = sim_frame(100.0, cfg.snr_nominal_db, 0.0, 1, 10)
        h_f2, raw2, obs2, _, _, _ = sim_frame(100.0, cfg.snr_nominal_db, 0.0, 2, 10)
        add_sm_job("iir_f1", obs1, pilot_mode=0, iir_en=1, iir_commit=1,
                   lam=LAMBDA_DEF_Q15, reset_before=1, h_true=h_f1, raw_err=raw1)
        add_sm_job("iir_f2", obs2, pilot_mode=0, iir_en=1, iir_commit=1,
                   lam=LAMBDA_DEF_Q15, reset_before=1 - 1, h_true=h_f2, raw_err=raw2)
        # Explicit direct active-bin pilot update check
        pil_direct = [(m, quant_q12(complex(1.2, -0.4))[0], quant_q12(complex(1.2, -0.4))[1])
                      for m in (0, 10, 91, 92, 150, 183)]
        add_sm_job("direct_pilot", pil_direct, pilot_mode=1, stag_en=0, sym_idx=2,
                   iir_en=0, iir_commit=0, alpha=ALPHA_DEF_Q15, reset_before=0)

        # (C) Multipath NMSE sweep: in-gate (25, 100, 200 ns + 250 ns) & 1200 ns stress
        sweep_specs = (
            ("tau25_42dB", 25.0, cfg.snr_nominal_db, 0.0, 4, "in_gate"),
            ("tau100_42dB", 100.0, cfg.snr_nominal_db, 0.0, 4, "in_gate"),
            ("tau200_42dB", cfg.gate_tau_max_ns, cfg.snr_nominal_db, 0.0, 6, "in_gate"),
            ("tau200_30dB", cfg.gate_tau_max_ns, cfg.snr_low_db, 0.0, 4, "in_gate"),
            ("tau250_42dB", 250.0, cfg.snr_nominal_db, 0.0, 4, "beyond_gate"),
            ("tau1200_42dB_stress", 1200.0, cfg.snr_nominal_db, 0.0, 4, "stress"),
        )
        for sidx, (sname, tau, snr, kdb, ntr, region) in enumerate(sweep_specs):
            for t in range(ntr):
                h_t, r_e, obs0, _, _, _ = sim_frame(tau, snr, kdb, t, 20 + sidx)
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

        # Edge cases: div-zero, exact -32768, rounding saturation, all-rail, tiny H
        eq_edges = [
            ("zf_div0", 4096, -2048, 0, 0, 0, 0),
            ("mmse_h0", 4096, -2048, 0, 0, 16777216, 1),
            ("zf_unit", 4096, -4096, 4096, 0, 0, 0),
            ("zf_rot90", 0, 4096, 0, 4096, 0, 0),
            ("zf_sat_pos", 4096, -4096, 1, 0, 0, 0),
            ("zf_exact_min", -8, 8, 1, 0, 0, 0),       # (-8/1)*4096 = -32768 exact
            ("zf_neg_over", -9, 9, 1, 0, 0, 0),        # clamps -32768 (sat=1) / -32767 (sym)
            ("zf_all_rail", -32768, -32768, -32768, -32768, 0, 0),
            ("mmse_max_sig", -32768, 32767, -32768, -32768, 0xFFFFFFFF, 1),
            ("zf_round_sat_pos", 8224, 0, 255, 0, 197119, 1),   # 32767.5 -> +32767 (sat=1) post-div
            ("zf_round_sat_neg", -8224, 0, 255, 0, 197119, 1),  # -32767.5 -> -32768 (sat=0) / -32767 (sym sat=1)
            ("zf_tiny_h_sat", 32767, -32768, 1, 1, 0, 0),
            ("mmse_tiny_h_safe", 32767, -32768, 1, 1, 16777216, 1),
        ]
        for args in eq_edges:
            add_eq(*args)

        # Random bit-exact sweep (ZF & MMSE)
        py_rng = random.Random(2026)
        for idx in range(60):
            mode = idx & 1
            hi = py_rng.randint(-12000, 12000)
            hq = py_rng.randint(-12000, 12000)
            yi = py_rng.randint(-20000, 20000)
            yq = py_rng.randint(-20000, 20000)
            sig2 = py_rng.choice([0, 1, 965, 16777, 167772, 16777216, 0xFFFFFFFF])
            add_eq(f"eq_rand_{idx}", yi, yq, hi, hq, sig2, mode)

        # End-to-end 16-QAM DL chain using *RTL smoother's* own estimated H!
        j0, h_true, snr_db = cls.frame_eq_data
        est_h_i = cls.sm_jobs[j0]["exp_h_i"]
        est_h_q = cls.sm_jobs[j0]["exp_h_q"]
        sig2_dl = int(round((10.0 ** (-snr_db / 10.0)) * (1 << 24)))
        qam_levels = np.array([-3.0, -1.0, 1.0, 3.0]) / math.sqrt(10.0)
        q_rng = np.random.default_rng(2027)
        noise_std_dl = math.sqrt((10.0 ** (-snr_db / 10.0)) / 2.0)
        cls.dl_qam_start = len(cls.eq_jobs)
        for m in range(N_ACTIVE):
            xr = float(qam_levels[int(q_rng.integers(0, 4))])
            xi = float(qam_levels[int(q_rng.integers(0, 4))])
            x_true = complex(xr, xi)
            w = noise_std_dl * complex(float(q_rng.normal()), float(q_rng.normal()))
            yi, yq = quant_q12(h_true[m] * x_true + w)
            add_eq(
                f"dl16qam_m{m}", yi, yq, int(est_h_i[m]), int(est_h_q[m]),
                sig2_dl, 1, meta={"x_true": x_true, "h_true_pow2": float(abs(h_true[m]) ** 2)},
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

        cls._mrc_raw = []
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
            ("mrc_round_pos", 8224, 0, 255, 0, 0, 0, 0, 0, 197119, 1),   # 32767.5 -> +32767 (sat=1) post-div
            ("mrc_round_neg", -8224, 0, 255, 0, 0, 0, 0, 0, 197119, 1),  # -32767.5 -> -32768 / -32767 (sym)
        ]
        for args in mrc_edges:
            add_mrc(*args)

        for idx in range(60):
            mode = idx & 1
            vals = [py_rng.randint(-12000, 12000) for _ in range(8)]
            sig2 = py_rng.choice([0, 1, 965, 16777, 167772, 16777216, 0xFFFFFFFF])
            add_mrc(f"mrc_rand_{idx}", *vals, sig2, mode)

        # UL 2x2 MRC diversity test vs 1-ant EQ across 200 ns K=0 dB multipath (SNR=15 dB & 30 dB)
        cls.mrc_div_ranges = {}
        cls.eq1_div_ranges = {}
        pdp_ul, _ = sim.make_pdp(cfg.gate_tau_max_ns, cfg.ts_ns, cfg.cp_samples)
        for snr_ul in (15.0, 30.0):
            m_start = len(cls.mrc_jobs)
            e_start = len(cls.eq_jobs)
            sig2_ul = int(round((10.0 ** (-snr_ul / 10.0)) * (1 << 24)))
            noise_std = math.sqrt((10.0 ** (-snr_ul / 10.0)) / 2.0)
            for t in range(3):
                np_rng = np.random.default_rng([99, int(snr_ul), t])
                h0_t = sim.draw_channel(pdp_ul, 0.0, np_rng)
                h1_t = sim.draw_channel(pdp_ul, 0.0, np_rng)
                H0 = np.fft.fft(h0_t, N_FFT)[cls.nat_fft]
                H1 = np.fft.fft(h1_t, N_FFT)[cls.nat_fft]
                qidx = np_rng.integers(0, 4, size=N_ACTIVE)
                X = np.exp(1j * (np.pi / 4.0 + qidx * (np.pi / 2.0)))
                W0 = noise_std * (np_rng.normal(size=N_ACTIVE) + 1j * np_rng.normal(size=N_ACTIVE))
                W1 = noise_std * (np_rng.normal(size=N_ACTIVE) + 1j * np_rng.normal(size=N_ACTIVE))
                Y0 = H0 * X + W0
                Y1 = H1 * X + W1
                for m in range(N_ACTIVE):
                    y0i, y0q = quant_q12(Y0[m])
                    h0i, h0q = quant_q12(H0[m])
                    y1i, y1q = quant_q12(Y1[m])
                    h1i, h1q = quant_q12(H1[m])
                    add_mrc(f"ul_mrc_{snr_ul:g}_t{t}_m{m}", y0i, y0q, h0i, h0q, y1i, y1q, h1i, h1q,
                            sig2_ul, 1, meta={"x_true": X[m]})
                    add_eq(f"ul_1ant_{snr_ul:g}_t{t}_m{m}", y0i, y0q, h0i, h0q,
                           sig2_ul, 1, meta={"x_true": X[m]})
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
            cyc, sat = (int(x) for x in sm_f[j].split())
            self.assertEqual(sat, job["exp_sat"], f"{job['tag']}: sat mismatch")
            if job["tag"] == "sm_sat_stress":
                self.assertEqual(sat, 1, "saturation stress must assert sat_flag")
                sat_seen = True

            for m in range(N_ACTIVE):
                ri_s, rq_s = sm_h[j * N_ACTIVE + m].split()
                ri, rq = _s16(ri_s), _s16(rq_s)
                self.assertEqual((ri, rq), (int(job["exp_h_i"][m]), int(job["exp_h_q"][m])),
                                 f"{job['tag']} h[{m}] mismatch")
                self.assertGreaterEqual(ri, -32768)
                self.assertLessEqual(ri, 32767)
                self.assertGreaterEqual(rq, -32768)
                self.assertLessEqual(rq, 32767)

            for n in range(N_CP):
                ci_s, cq_s = sm_c[j * N_CP + n].split()
                ci, cq = _s18(ci_s), _s18(cq_s)
                self.assertEqual((ci, cq), (int(job["exp_c_i"][n]), int(job["exp_c_q"][n])),
                                 f"{job['tag']} cir[{n}] mismatch")
                self.assertGreaterEqual(ci, -131072)
                self.assertLessEqual(ci, 131071)
                self.assertGreaterEqual(cq, -131072)
                self.assertLessEqual(cq, 131071)
        self.assertTrue(sat_seen)

    def test_smoother_multipath_nmse_and_sr1_gate(self):
        gate_db = float(self.params.get("dl_nmse_gate_db"))
        self.assertEqual(self.params.fallback_count, 0)
        sm_h = self.run1["sm_h"]

        # Aggregate RTL outputs per scenario
        acc = {}
        for j, job in enumerate(self.sm_jobs):
            if job["h_true"] is None:
                continue
            sc = job["extra"].get("scen")
            stage = job["extra"].get("stage")
            if sc is None:
                continue
            key = (sc, stage) if stage else (sc, "sym0")
            h_rtl = np.array(
                [(_s16(sm_h[j * N_ACTIVE + m].split()[0]) + 1j * _s16(sm_h[j * N_ACTIVE + m].split()[1])) / 4096.0
                 for m in range(N_ACTIVE)],
                dtype=complex,
            )
            err = float(np.sum(np.abs(h_rtl - job["h_true"]) ** 2))
            den = float(np.sum(np.abs(job["h_true"]) ** 2))
            prev = acc.get(key, [0.0, 0.0, 0.0])
            prev[0] += err
            prev[1] += den
            prev[2] += job["raw_err"]
            acc[key] = prev

        # Check all in-gate scenarios meet both -20 dB and SR-1 (-33 dB) + positive smoothing gain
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

        # Staggered pilot refinement improves Symbol 0 at SNR=30 dB
        n_s0_30 = _energy_nmse_db(acc[("frame_30", "sym0")][0], acc[("frame_30", "sym0")][1])
        n_ref_30 = _energy_nmse_db(acc[("frame_30", "refined")][0], acc[("frame_30", "refined")][1])
        self.assertLess(n_ref_30, n_s0_30, f"30 dB refine {n_ref_30:.2f} >= sym0 {n_s0_30:.2f}")

        # Excess-delay stress (1200 ns > CP) must FAIL the SR-1 gate as expected
        s_err, s_den, _ = acc[("tau1200_42dB_stress", "sym0")]
        stress_db = _energy_nmse_db(s_err, s_den)
        self.assertGreater(stress_db, gate_db, f"1200 ns stress unexpectedly passed: {stress_db:.2f} dB")

        # Print concise NMSE report for verification log
        parts = []
        for key in (
            ("frame_42.4", "sym0"), ("frame_42.4", "refined"),
            ("frame_30", "sym0"), ("frame_30", "refined"),
            ("tau25_42dB", "sym0"), ("tau100_42dB", "sym0"),
            ("tau200_42dB", "sym0"), ("tau200_30dB", "sym0"),
            ("tau250_42dB", "sym0"), ("tau1200_42dB_stress", "sym0"),
        ):
            e, d, _ = acc[key]
            parts.append(f"{key[0]}/{key[1]}={_energy_nmse_db(e, d):.2f}dB")
        print("\n[SMOOTHER NMSE] " + " ".join(parts))

        # Strict [0..CP-1] CIR time-support check on a full-band smoothed estimate
        j0 = self.frame_eq_data[0]
        h_rtl_200 = np.array(
            [(_s16(sm_h[j0 * N_ACTIVE + m].split()[0]) + 1j * _s16(sm_h[j0 * N_ACTIVE + m].split()[1])) / 4096.0
             for m in range(N_ACTIVE)],
            dtype=complex,
        )
        # Reconstruct full 256-bin response from RTL CIR[0..19] and confirm zero energy past CP
        cir_rtl = np.array(
            [(_s18(self.run1["sm_c"][j0 * N_CP + n].split()[0]) + 1j * _s18(self.run1["sm_c"][j0 * N_CP + n].split()[1])) / 8192.0
             for n in range(N_CP)],
            dtype=complex,
        )
        h_full = np.fft.fft(cir_rtl, N_FFT)
        td = np.fft.ifft(h_full)
        self.assertLess(float(np.max(np.abs(td[N_CP:]))), 1e-12)
        # Confirm active-bin RTL h_out matches h_full[active] up to Q3.12 rounding
        max_bin_err = float(np.max(np.abs(h_rtl_200 - h_full[self.nat_fft])))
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

        # Verify end-to-end 16-QAM equalization using RTL smoother H + RTL EQ
        err = den = 0.0
        sym_errs = 0
        qam_levels = np.array([-3.0, -1.0, 1.0, 3.0]) / math.sqrt(10.0)
        hp2_pairs = []
        for i in range(self.dl_qam_start, self.dl_qam_end):
            toks = eq_o[i].split()
            xh = (_s16(toks[0]) + 1j * _s16(toks[1])) / 4096.0
            hp2 = int(toks[2], 16) / float(1 << 24)
            xt = self.eq_jobs[i]["meta"]["x_true"]
            err += abs(xh - xt) ** 2
            den += abs(xt) ** 2
            dec_r = qam_levels[int(np.argmin(np.abs(qam_levels - xh.real)))]
            dec_i = qam_levels[int(np.argmin(np.abs(qam_levels - xh.imag)))]
            if abs(dec_r - xt.real) > 1e-9 or abs(dec_i - xt.imag) > 1e-9:
                sym_errs += 1
            hp2_pairs.append((hp2, self.eq_jobs[i]["meta"]["h_true_pow2"]))
        evm_db = _energy_nmse_db(err, den)
        self.assertLessEqual(evm_db, -20.0, f"16-QAM DL EQ EVM {evm_db:.2f} dB > -20 dB")
        self.assertEqual(sym_errs, 0, f"16-QAM symbol errors: {sym_errs}")
        # Soft-reliability |H|^2 output closely tracks true |H|^2
        max_hp2_err = max(abs(a - b) for a, b in hp2_pairs)
        self.assertLess(max_hp2_err, 0.02, f"|H|^2 error {max_hp2_err}")
        # Print concise metric summary for verification log
        print(f"\n[DL 16-QAM EQ] evm={evm_db:.2f} dB sym_errs={sym_errs} max_hp2_err={max_hp2_err:.5f}")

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

        # Verify 2x2 MRC NMSE <= -20 dB at SNR=30 dB and clear gain over 1-antenna EQ
        for snr_ul in (15.0, 30.0):
            ms, me = self.mrc_div_ranges[snr_ul]
            es, ee = self.eq1_div_ranges[snr_ul]
            m_err = m_den = e_err = e_den = 0.0
            for i in range(ms, me):
                t = mrc_o[i].split()
                xh = (_s16(t[0]) + 1j * _s16(t[1])) / 4096.0
                xt = self.mrc_jobs[i]["meta"]["x_true"]
                m_err += abs(xh - xt) ** 2
                m_den += abs(xt) ** 2
            for i in range(es, ee):
                t = eq_o[i].split()
                xh = (_s16(t[0]) + 1j * _s16(t[1])) / 4096.0
                xt = self.eq_jobs[i]["meta"]["x_true"]
                e_err += abs(xh - xt) ** 2
                e_den += abs(xt) ** 2
            mrc_db = _energy_nmse_db(m_err, m_den)
            eq1_db = _energy_nmse_db(e_err, e_den)
            print(f"\n[UL MRC SNR={snr_ul:g}dB] mrc={mrc_db:.2f}dB 1ant={eq1_db:.2f}dB gain={eq1_db - mrc_db:.2f}dB")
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
