#!/usr/bin/env python3
"""Three-Condition DL PER vs. Physical RF Input SNR Simulation Harness (M3-RF-1 / Area 3).

Measures WMAS Downlink Packet Error Rate (PER) and Bit Error Rate (BER) versus
physical RF input thermal SNR while explicitly accounting for effective SINR:

    1 / SINR_eff = 1 / SNR_thermal + 10^(EVM_dB / 10) + NMSE_est

Three isolated channel regimes:
  1. awgn             : Flat channel, thermal AWGN sweep with optional RF/PHY EVM floor.
  2. multipath        : Exponentially decaying TDL multipath (configurable RMS delay spread
                        up to dl_est_tau_rms_max_ns = 200 ns, Rician K = 0 dB), comparing
                        ideal CSI vs. DFT CP-windowed estimator ([0..cp_samples-1] support
                        + Symbol 0 ZC-184 + +2-bin staggered pilots across DL symbols 1..8).
  3. multipath_shadow : Regime 2 combined with time-varying moving body shadowing
                        parameterized around dl_body_loss_db (15.0 dB).

Operating modes compared (reusing reference/wmas_ref/phy_alloc.py directly):
  - 10pair : R=3/4 16-QAM, 4 clusters/pair/sym = 128 SC/frame -> 512 coded -> 384 info (0 spare)
  - 8pair  : R=2/3 16-QAM, 5 clusters/pair/sym = 160 SC/frame -> 640 coded -> 426 info (42 spare,
             SR-2 known-zero Viterbi path pruning, PREREQ-1 cross-frame cluster rotation)

Dependencies: Python standard library + numpy only (no scipy required).
Reads normative parameters directly from params/*.yaml via tools/params.py (with a minimal
stdlib YAML-subset fallback only if PyYAML is unavailable in the host Python environment).
"""
from __future__ import annotations

import argparse
import ast
import csv
import glob
import math
import os
import re
import sys
import time
from dataclasses import dataclass
from fractions import Fraction
from typing import Any

import numpy as np

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if REPO_ROOT not in sys.path:
    sys.path.insert(0, REPO_ROOT)
REF_DIR = os.path.join(REPO_ROOT, "reference")
if REF_DIR not in sys.path:
    sys.path.insert(0, REF_DIR)

from wmas_ref.phy_alloc import (  # noqa: E402
    dl_active_bins,
    dl_assign_10pair,
    dl_assign_8pair,
    dl_partition,
    dl_pilots_for_symbol,
)
from wmas_ref.zc_sync import (  # noqa: E402
    N_CP as ZC_N_CP,
    N_FFT as ZC_N_FFT,
    N_ZC as ZC_N_ZC,
    zc_sequence,
)

CSV_COLUMNS = [
    "regime",
    "mode",
    "rf_snr_db",
    "eff_sinr_db",
    "est_nmse_db",
    "ber",
    "per",
    "frames_run",
    "frame_errors",
]


# ---------------------------------------------------------------------------
# Parameter loading from params/*.yaml (no silently hard-coded magic numbers)
# ---------------------------------------------------------------------------

def _fallback_parse_param_yaml(path: str) -> dict[str, dict[str, Any]]:
    """Minimal stdlib parser for params/*.yaml flat `{value: ..., unit: ..., spec: ...}` maps.

    Used ONLY when PyYAML is unavailable so tools/params.py cannot be imported.
    """
    out: dict[str, dict[str, Any]] = {}
    line_re = re.compile(r"^([A-Za-z0-9_]+)\s*:\s*\{(.+)\}\s*$")
    val_re = re.compile(r"value\s*:\s*(\[[^\]]*\]|\"[^\"]*\"|'[^']*'|[^,}]+)")
    unit_re = re.compile(r"unit\s*:\s*([^,}]+)")
    with open(path, encoding="utf-8") as fh:
        for raw in fh:
            line = raw.strip()
            if not line or line.startswith("#"):
                continue
            m = line_re.match(line)
            if not m:
                continue
            name, body = m.group(1), m.group(2)
            vm = val_re.search(body)
            if not vm:
                continue
            raw_val = vm.group(1).strip()
            um = unit_re.search(body)
            unit = um.group(1).strip().strip("\"'") if um else ""
            if raw_val.lower() == "true":
                val: Any = True
            elif raw_val.lower() == "false":
                val = False
            else:
                try:
                    val = ast.literal_eval(raw_val)
                except (ValueError, SyntaxError):
                    val = raw_val.strip("\"'")
            if isinstance(val, str) and "/" in val and unit == "ratio":
                num_s, den_s = val.split("/")
                val = Fraction(int(num_s), int(den_s))
            out[name] = {"value": val, "unit": unit, "file": os.path.basename(path)}
    return out


def load_wmas_params(root: str = REPO_ROOT) -> dict[str, dict[str, Any]]:
    """Load params/*.yaml using tools/params.py (falling back to stdlib parser if PyYAML missing)."""
    try:
        from tools.params import load_params as _repo_load_params

        return _repo_load_params(root)
    except ModuleNotFoundError:
        out: dict[str, dict[str, Any]] = {}
        for path in sorted(glob.glob(os.path.join(root, "params", "*.yaml"))):
            if os.path.basename(path) == "reconciliation.yaml":
                continue
            parsed = _fallback_parse_param_yaml(path)
            out.update(parsed)
        return out


@dataclass(frozen=True)
class PhyParams:
    """Normative WMAS DL PHY & link-budget parameters loaded from params/*.yaml."""

    f_s: float
    fft_n: int
    scs: float
    cp_samples: int
    superframe_us: float
    n_sym_dl_data: int
    active_sc_dl: int
    pilots_dl: int
    data_sc_dl: int
    cluster_size_dl: int
    clusters_dl: int
    clusters_per_pair_10: int
    clusters_per_pair_8: int
    zc_len: int
    zc_root: int
    n_pairs_nominal: int
    n_pairs_fallback: int
    bits_per_sym_16qam: int
    rate_r34: Fraction
    rate_r23: Fraction
    dl_pilot_stagger_step: int
    tail_bits: int
    dl_required_bits_total: int
    dl_info_bits_10pair_r34: int
    dl_info_bits_8pair_r23: int
    dl_spare_10pair_r34: int
    dl_spare_8pair_r23: int
    dl_snr_nominal_db: float
    dl_evm_floor_db: float
    dl_nmse_gate_db: float
    dl_est_nmse_200ns_k0_db: float
    dl_sinr_sr1_gate_db: float
    dl_sinr_dft_ceiling_db: float
    dl_est_tau_rms_max_ns: float
    dl_body_loss_db: float
    dl_rician_k_min_db: float

    @classmethod
    def from_repo(cls, root: str = REPO_ROOT) -> "PhyParams":
        p = load_wmas_params(root)
        v = lambda k: p[k]["value"]
        roots = v("zc_roots")
        zc_root = int(roots[0]) if isinstance(roots, (list, tuple)) else int(roots)
        return cls(
            f_s=float(v("f_s")),
            fft_n=int(v("fft_n")),
            scs=float(v("scs")),
            cp_samples=int(v("cp_samples")),
            superframe_us=float(v("superframe_us")),
            n_sym_dl_data=int(v("n_sym_dl_data")),
            active_sc_dl=int(v("active_sc_dl")),
            pilots_dl=int(v("pilots_dl")),
            data_sc_dl=int(v("data_sc_dl")),
            cluster_size_dl=int(v("cluster_size_dl")),
            clusters_dl=int(v("clusters_dl")),
            clusters_per_pair_10=int(v("clusters_per_pair_10")),
            clusters_per_pair_8=int(v("clusters_per_pair_8")),
            zc_len=int(v("zc_len")),
            zc_root=zc_root,
            n_pairs_nominal=int(v("n_pairs_nominal")),
            n_pairs_fallback=int(v("n_pairs_fallback")),
            bits_per_sym_16qam=int(v("bits_per_sym_16qam")),
            rate_r34=v("rate_r34"),
            rate_r23=v("rate_r23"),
            dl_pilot_stagger_step=int(v("dl_pilot_stagger_step")),
            tail_bits=int(v("tail_bits")),
            dl_required_bits_total=int(v("dl_required_bits_total")),
            dl_info_bits_10pair_r34=int(v("dl_info_bits_10pair_r34")),
            dl_info_bits_8pair_r23=int(v("dl_info_bits_8pair_r23")),
            dl_spare_10pair_r34=int(v("dl_spare_10pair_r34")),
            dl_spare_8pair_r23=int(v("dl_spare_8pair_r23")),
            dl_snr_nominal_db=float(v("dl_snr_nominal_db")),
            dl_evm_floor_db=float(v("dl_evm_floor_db")),
            dl_nmse_gate_db=float(v("dl_nmse_gate_db")),
            dl_est_nmse_200ns_k0_db=float(v("dl_est_nmse_200ns_k0_db")),
            dl_sinr_sr1_gate_db=float(v("dl_sinr_sr1_gate_db")),
            dl_sinr_dft_ceiling_db=float(v("dl_sinr_dft_ceiling_db")),
            dl_est_tau_rms_max_ns=float(v("dl_est_tau_rms_max_ns")),
            dl_body_loss_db=float(v("dl_body_loss_db")),
            dl_rician_k_min_db=float(v("dl_rician_k_min_db")),
        )


# ---------------------------------------------------------------------------
# Effective SINR accounting (LINK-05 / LINK-12 / B §10)
# ---------------------------------------------------------------------------

def compute_effective_sinr_db(
    rf_snr_db: float,
    evm_floor_db: float | None = None,
    est_nmse_db: float | None = None,
) -> float:
    """Compute effective SINR (dB) from physical RF thermal SNR, EVM floor, and estimation NMSE.

    Implements spec B §10 / reconciliation.yaml LINK-05 & LINK-12:
        1 / SINR_eff = 10^(-rf_snr_db / 10) + 10^(evm_floor_db / 10) + 10^(est_nmse_db / 10)

    Pass None or -inf for evm_floor_db or est_nmse_db to omit that impairment term.
    """
    inv_snr = 0.0 if math.isinf(rf_snr_db) and rf_snr_db > 0 else 10.0 ** (-rf_snr_db / 10.0)
    evm_lin = (
        0.0
        if (evm_floor_db is None or (math.isinf(evm_floor_db) and evm_floor_db < 0))
        else 10.0 ** (evm_floor_db / 10.0)
    )
    nmse_lin = (
        0.0
        if (est_nmse_db is None or (math.isinf(est_nmse_db) and est_nmse_db < 0))
        else 10.0 ** (est_nmse_db / 10.0)
    )
    inv_sinr = inv_snr + evm_lin + nmse_lin
    if inv_sinr <= 0.0:
        return float("inf")
    return -10.0 * math.log10(inv_sinr)


# ---------------------------------------------------------------------------
# Exact K=7 [171, 133]_8 punctured convolutional codec + soft Viterbi (B §8)
# ---------------------------------------------------------------------------

class ConvCodecK7:
    """Exact 64-state K=7 [171, 133]_8 punctured convolutional encoder & soft Viterbi decoder."""

    # Standard Yasuda (1984) puncturing masks matching WMAS-NOTE-D1-SNR-REV1.1 §2:
    #   R=3/4 (d_free=5): period 3, 4 coded bits per 3 info bits
    #   R=2/3 (d_free=6): period 2, 3 coded bits per 2 info bits
    # ASSUMPTION: Exact Yasuda puncturing matrices [[1,1,0],[1,0,1]] (R=3/4) and
    # [[1,1],[1,0]] (R=2/3) are used as the normative [171,133]_8 puncturing patterns.
    PUNC_PATTERNS = {
        Fraction(3, 4): np.array([[1, 1], [1, 0], [0, 1]], dtype=np.int8),
        Fraction(2, 3): np.array([[1, 1], [1, 0]], dtype=np.int8),
    }

    def __init__(self) -> None:
        g0 = 0o171
        g1 = 0o133
        self.next_state = np.zeros((64, 2), dtype=np.int32)
        self.out_bits = np.zeros((64, 2, 2), dtype=np.int8)
        self.prev_state = np.zeros((64, 2), dtype=np.int32)
        self.prev_out = np.zeros((64, 2, 2), dtype=np.int8)
        counts = np.zeros(64, dtype=np.int32)
        for s in range(64):
            for u in (0, 1):
                reg = (u << 6) | s
                ns = reg >> 1  # (u << 5) | (s >> 1) -> MSB of ns equals input bit u
                b0 = bin(reg & g0).count("1") & 1
                b1 = bin(reg & g1).count("1") & 1
                self.next_state[s, u] = ns
                self.out_bits[s, u, 0] = b0
                self.out_bits[s, u, 1] = b1
                c = counts[ns]
                self.prev_state[ns, c] = s
                self.prev_out[ns, c, 0] = b0
                self.prev_out[ns, c, 1] = b1
                counts[ns] += 1
        # Map output bits {0, 1} -> {+1, -1} to correlate with LLR = log(P(0)/P(1))
        self.prev_sign = 1.0 - 2.0 * self.prev_out.astype(np.float64)

    def _punc_indices(self, n_info: int, rate: Fraction) -> tuple[np.ndarray, int]:
        pat = self.PUNC_PATTERNS[rate]
        period = pat.shape[0]
        reps = (n_info + period - 1) // period
        mask = np.tile(pat, (reps, 1))[:n_info, :]  # (n_info, 2)
        flat_idx = np.flatnonzero(mask.reshape(-1))
        return flat_idx, int(flat_idx.size)

    def encode_punctured(
        self,
        info_bits: np.ndarray,
        rate: Fraction,
        target_coded_len: int,
    ) -> np.ndarray:
        """Encode (B, n_info) bits and puncture/rate-match to (B, target_coded_len)."""
        B, n_info = info_bits.shape
        mother = np.empty((B, n_info, 2), dtype=np.int8)
        state = np.zeros(B, dtype=np.int32)
        for t in range(n_info):
            u = info_bits[:, t]
            mother[:, t, :] = self.out_bits[state, u, :]
            state = self.next_state[state, u]
        flat_idx, n_punc = self._punc_indices(n_info, rate)
        punc = mother.reshape(B, 2 * n_info)[:, flat_idx]
        if n_punc == target_coded_len:
            return punc
        if n_punc + 1 == target_coded_len:
            # ASSUMPTION: For 8-pair R=2/3 (426 info bits -> 639 punctured bits into
            # 640 coded bit slots across 160 16-QAM SCs), circularly repeat coded bit 0
            # into slot 639 (and combine its LLR back into bit 0 at the receiver).
            return np.concatenate([punc, punc[:, :1]], axis=1)
        raise ValueError(f"Unsupported rate-match length: {n_punc} -> {target_coded_len}")

    def decode_punctured(
        self,
        coded_llrs: np.ndarray,
        n_info: int,
        rate: Fraction,
        forced_zero_mask: np.ndarray | None = None,
    ) -> np.ndarray:
        """Soft-decision 64-state Viterbi decoder with SR-2 known-zero path pruning.

        coded_llrs: (B, target_coded_len) float64 with LLR > 0 favoring bit 0.
        forced_zero_mask: optional (n_info,) bool array where True forces u_t = 0.
        """
        B, target_len = coded_llrs.shape
        flat_idx, n_punc = self._punc_indices(n_info, rate)
        eff_llrs = coded_llrs[:, :n_punc].copy()
        if target_len == n_punc + 1:
            # Combine the circularly repeated 640th coded bit LLR into coded bit 0
            eff_llrs[:, 0] += coded_llrs[:, n_punc]
        elif target_len != n_punc:
            raise ValueError(f"Unexpected coded LLR length {target_len} vs {n_punc}")

        llrs_depunc = np.zeros((B, 2 * n_info), dtype=np.float64)
        llrs_depunc[:, flat_idx] = eff_llrs
        llrs_depunc = llrs_depunc.reshape(B, n_info, 2)

        neg_inf = -1e18
        pm = np.full((B, 64), neg_inf, dtype=np.float64)
        pm[:, 0] = 0.0
        survivors = np.empty((n_info, B, 64), dtype=np.uint8)

        ps0 = self.prev_state[:, 0]
        ps1 = self.prev_state[:, 1]
        s00 = self.prev_sign[:, 0, 0]
        s01 = self.prev_sign[:, 0, 1]
        s10 = self.prev_sign[:, 1, 0]
        s11 = self.prev_sign[:, 1, 1]

        for t in range(n_info):
            l0 = llrs_depunc[:, t, 0:1]
            l1 = llrs_depunc[:, t, 1:2]
            m0 = pm[:, ps0] + l0 * s00 + l1 * s01
            m1 = pm[:, ps1] + l0 * s10 + l1 * s11
            choose1 = m1 > m0
            pm = np.where(choose1, m1, m0)
            survivors[t] = choose1.astype(np.uint8)
            if forced_zero_mask is not None and forced_zero_mask[t]:
                # States 32..63 have MSB == 1 (input bit u_t == 1): prune per SR-2 / tail
                pm[:, 32:] = neg_inf

        # Terminated in state 0 via 6 zero tail bits
        state = np.zeros(B, dtype=np.int32)
        decoded = np.empty((B, n_info), dtype=np.int8)
        b_idx = np.arange(B)
        for t in range(n_info - 1, -1, -1):
            decoded[:, t] = (state >> 5).astype(np.int8)
            c = survivors[t, b_idx, state]
            state = self.prev_state[state, c]
        return decoded


# ---------------------------------------------------------------------------
# Depth-128 per-pair block interleaver & Gray 16-QAM mapper / soft demapper
# ---------------------------------------------------------------------------

def build_depth128_interleaver(n_coded: int) -> tuple[np.ndarray, np.ndarray]:
    """Build deterministic depth-128 block interleaver permutation and its inverse.

    ASSUMPTION: Spec B §8 pins a depth-128 per-pair interleaver (covering 32 SC = 8 clusters
    per 128-bit window per WMAS-NOTE-D1-SNR-REV1.1 §4.4) without freezing the exact matrix
    permutation. Within each 128-bit block (8 clusters x 4 SC/cluster x 4 bits/SC), we write
    row-wise into (16 rows x 8 cluster columns) and read column-wise so consecutive coded bits
    disperse across all 8 distinct clusters and alternate across 16-QAM MSB/LSB bit positions.
    """
    if n_coded % 128 != 0:
        raise ValueError(f"n_coded ({n_coded}) must be a multiple of 128")
    n_blocks = n_coded // 128
    block_perm = np.empty(128, dtype=np.int32)
    for k in range(128):
        cluster_in_blk = k % 8
        row = k // 8  # 0..15
        sc_in_cluster = row % 4
        qam_bit = (row // 4 + cluster_in_blk) % 4  # rotate MSB/LSB across clusters
        tx_pos = cluster_in_blk * 16 + sc_in_cluster * 4 + qam_bit
        block_perm[k] = tx_pos
    perm = np.concatenate([blk * 128 + block_perm for blk in range(n_blocks)])
    inv_perm = np.empty_like(perm)
    inv_perm[perm] = np.arange(n_coded, dtype=np.int32)
    return perm, inv_perm


# Gray-coded 16-QAM normalized to unit average energy E[|X|^2] = 1
# 2-bit Gray PAM-4 map: 00 -> -3, 01 -> -1, 11 -> +1, 10 -> +3 (scaled by 1/sqrt(10))
_PAM4_SCALE = 1.0 / math.sqrt(10.0)
_PAM4_LEVELS = np.array([-3.0, -1.0, 3.0, 1.0], dtype=np.float64) * _PAM4_SCALE  # idx = 2*b0 + b1


def qam16_gray_modulate(bits: np.ndarray) -> np.ndarray:
    """Modulate (B, 4*N_sc) binary array into (B, N_sc) unit-energy Gray 16-QAM symbols."""
    B, n_bits = bits.shape
    b = bits.reshape(B, n_bits // 4, 4)
    i_idx = (b[:, :, 0] << 1) | b[:, :, 1]
    q_idx = (b[:, :, 2] << 1) | b[:, :, 3]
    return _PAM4_LEVELS[i_idx] + 1j * _PAM4_LEVELS[q_idx]


def qam16_gray_soft_demap(
    rx_sym: np.ndarray,
    h_est: np.ndarray,
    sigma2_eff: np.ndarray | float,
    quantize_3bit: bool = False,
) -> np.ndarray:
    """Compute |H_k|^2-weighted max-log-MAP LLRs for Gray 16-QAM (B §8 / §10).

    rx_sym: (B, N_sc) complex received frequency-domain symbols
    h_est : (B, N_sc) complex channel estimate
    sigma2_eff: scalar or broadcastable noise+impairment variance per subcarrier
    Returns (B, 4*N_sc) float64 LLRs where LLR > 0 favors bit 0.
    """
    h_pow = np.abs(h_est) ** 2
    safe_pow = np.maximum(h_pow, 1e-12)
    z = (rx_sym * np.conj(h_est)) / safe_pow
    weight = h_pow / np.maximum(sigma2_eff, 1e-15)

    d1 = 1.0 * _PAM4_SCALE
    d3 = 3.0 * _PAM4_SCALE

    def pam4_llrs(v: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        d_m3 = (v + d3) ** 2
        d_m1 = (v + d1) ** 2
        d_p1 = (v - d1) ** 2
        d_p3 = (v - d3) ** 2
        llr0 = weight * (np.minimum(d_p1, d_p3) - np.minimum(d_m3, d_m1))
        llr1 = weight * (np.minimum(d_m1, d_p1) - np.minimum(d_m3, d_p3))
        return llr0, llr1

    l0, l1 = pam4_llrs(z.real)
    l2, l3 = pam4_llrs(z.imag)
    llrs = np.stack([l0, l1, l2, l3], axis=-1).reshape(rx_sym.shape[0], -1)

    if quantize_3bit:
        # ASSUMPTION: Optional 3-bit signed LLR quantization per B §8 (symmetric 7-level
        # mid-tread [-3..+3] normalized to 95th-percentile LLR scale per frame).
        scale = np.maximum(np.percentile(np.abs(llrs), 95, axis=-1, keepdims=True) / 3.0, 1e-6)
        llrs = np.clip(np.round(llrs / scale), -3.0, 3.0) * scale
    return llrs


# ---------------------------------------------------------------------------
# Multipath PDP, DFT CP-windowed channel estimator, & moving body shadowing
# ---------------------------------------------------------------------------

def build_exponential_pdp(tau_rms_ns: float, f_s: float, cp_samples: int) -> np.ndarray:
    """Build normalized discrete exponential PDP on [0..cp_samples-1] matching tau_rms_ns."""
    if tau_rms_ns <= 0.0:
        p = np.zeros(cp_samples, dtype=np.float64)
        p[0] = 1.0
        return p
    ts_ns = 1e9 / f_s
    t = np.arange(cp_samples, dtype=np.float64) * ts_ns
    max_rms = math.sqrt(float(np.var(t)))
    if tau_rms_ns >= max_rms:
        return np.full(cp_samples, 1.0 / cp_samples, dtype=np.float64)

    def _rms(tau_d: float) -> float:
        w = np.exp(-t / tau_d)
        w /= np.sum(w)
        mu = float(np.sum(w * t))
        return math.sqrt(max(0.0, float(np.sum(w * (t - mu) ** 2))))

    lo, hi = 1.0, 1e7
    for _ in range(64):
        mid = 0.5 * (lo + hi)
        if _rms(mid) < tau_rms_ns:
            lo = mid
        else:
            hi = mid
    w = np.exp(-t / hi)
    w /= np.sum(w)
    return w


class DftCpChannelEstimator:
    """WMAS DL DFT CP-windowed channel estimator (Symbol 0 ZC-184 + +2 staggered pilots).

    Follows reference/wmas_ref/zc_sync.py ([0..cp_samples-1] CP-length DFT support) and
    reference/wmas_ref/phy_alloc.py (+2 active-bin staggered pilots across DL symbols 1..8,
    14 pilots/sym -> 112 unique bins/frame at +3 dB boost per spec B §7 & §10).
    """

    def __init__(self, params: PhyParams, dft_mode: str = "wls", pg_iters: int = 20) -> None:
        self.params = params
        self.dft_mode = dft_mode
        self.pg_iters = pg_iters
        self.active_bins = dl_active_bins()
        self.active_fft_idx = np.array([b % params.fft_n for b in self.active_bins], dtype=np.int32)
        self.zc_seq = np.array(zc_sequence(params.zc_root, params.zc_len), dtype=np.complex128)

        bin_to_pos = {b: i for i, b in enumerate(self.active_bins)}
        self.pilot_pos_per_sym = [
            np.array([bin_to_pos[b] for b in dl_pilots_for_symbol(s)], dtype=np.int32)
            for s in range(params.n_sym_dl_data)
        ]
        self.pilot_hit_count = np.zeros(len(self.active_bins), dtype=np.int32)
        for pos_arr in self.pilot_pos_per_sym:
            self.pilot_hit_count[pos_arr] += 1

        # Per-bin MRC observation weight: Sym0 ZC has weight 1.0; each +3 dB boosted pilot has weight 2.0
        self.bin_weights = 1.0 + 2.0 * self.pilot_hit_count.astype(np.float64)

        # ASSUMPTION: Default 'wls' computes the exact closed-form fixed point (iters -> inf)
        # of the [0..cp_samples-1] DFT CP-window projection with Sym0 + +3 dB staggered-pilot
        # weighting, eliminating finite-iteration Papoulis-Gerchberg truncation error across
        # the 72 nulled DC/guard bins so single-frame NMSE clears SR-1 (<= -33 dB) at high SNR.
        # Set dft_mode='iter' to run the finite-iteration projection loop from zc_sync.py.
        k_col = self.active_fft_idx[:, None].astype(np.float64)
        n_row = np.arange(params.cp_samples, dtype=np.float64)[None, :]
        F_cp = np.exp(-2j * np.pi * k_col * n_row / float(params.fft_n))
        w = self.bin_weights
        gram = F_cp.conj().T @ (w[:, None] * F_cp)
        self.P_wls = F_cp @ np.linalg.solve(gram, F_cp.conj().T * w[None, :])

    def smooth_iter_np(self, h_obs_2d: np.ndarray, iters: int | None = None) -> np.ndarray:
        """Vectorized NumPy implementation matching reference/wmas_ref/zc_sync.dl_dft_cp_smooth."""
        n_iters = self.pg_iters if iters is None else iters
        n_fft = self.params.fft_n
        n_cp = self.params.cp_samples
        h_in = np.atleast_2d(h_obs_2d)
        grid = np.zeros((h_in.shape[0], n_fft), dtype=np.complex128)
        grid[:, self.active_fft_idx] = h_in
        h_est_all = grid
        for it in range(n_iters):
            ht = np.fft.ifft(grid, n=n_fft, axis=-1)
            ht[:, n_cp:] = 0.0
            h_est_all = np.fft.fft(ht, n=n_fft, axis=-1)
            if it < n_iters - 1:
                grid = h_est_all.copy()
                grid[:, self.active_fft_idx] = h_in
        return h_est_all[:, self.active_fft_idx]

    def estimate_batch(
        self,
        h_true: np.ndarray,
        sigma2_total: np.ndarray | float,
        rng: np.random.Generator,
    ) -> tuple[np.ndarray, np.ndarray]:
        """Simulate Symbol 0 ZC-184 + Symbols 1..8 staggered pilots and run DFT CP smoother."""
        B, n_act = h_true.shape
        sig_arr = np.broadcast_to(np.asarray(sigma2_total, dtype=np.float64), (B, 1))
        std_sym0 = np.sqrt(sig_arr / 2.0)

        # Symbol 0: full-band ZC-184 LS observation
        n0 = (rng.standard_normal((B, n_act)) + 1j * rng.standard_normal((B, n_act))) * std_sym0
        y0 = h_true * self.zc_seq[None, :] + n0
        h_accum = y0 * np.conj(self.zc_seq[None, :])

        # Symbols 1..8: +2-bin staggered BPSK pilots (+sqrt(2), +3 dB boost per B §7)
        pilot_amp = math.sqrt(2.0)
        for pos_arr in self.pilot_pos_per_sym:
            np_sym = (
                rng.standard_normal((B, pos_arr.size)) + 1j * rng.standard_normal((B, pos_arr.size))
            ) * std_sym0
            y_p = h_true[:, pos_arr] * pilot_amp + np_sym
            h_ls_p = y_p / pilot_amp
            h_accum[:, pos_arr] += 2.0 * h_ls_p

        h_comb = h_accum / self.bin_weights[None, :]

        # ASSUMPTION: Single-frame DFT CP-windowed smoothing (without cross-frame IIR lambda=0.9)
        # is evaluated per superframe so Regime 2 i.i.d. snapshots and Regime 3 moving-shadowing
        # transitions are assessed conservatively without stale-CSI lag.
        if self.dft_mode == "wls":
            h_est = h_comb @ self.P_wls.T
        elif self.dft_mode == "iter":
            h_est = self.smooth_iter_np(h_comb, iters=self.pg_iters)
        else:
            raise ValueError(f"Unknown dft_mode: {self.dft_mode}")

        err_pow = np.sum(np.abs(h_est - h_true) ** 2, axis=-1)
        sig_pow = np.maximum(np.sum(np.abs(h_true) ** 2, axis=-1), 1e-15)
        nmse = err_pow / sig_pow
        return h_est, nmse


def generate_multipath_channels(
    n_frames: int,
    params: PhyParams,
    tau_rms_ns: float,
    rician_k_db: float,
    rng: np.random.Generator,
) -> np.ndarray:
    """Generate (n_frames, 184) i.i.d. exponentially decaying Rician multipath channels."""
    pdp = build_exponential_pdp(tau_rms_ns, params.f_s, params.cp_samples)
    active_fft_idx = np.array([b % params.fft_n for b in dl_active_bins()], dtype=np.int32)
    h_t = np.zeros((n_frames, params.fft_n), dtype=np.complex128)

    if math.isinf(rician_k_db) and rician_k_db < 0:
        k_lin = 0.0
    else:
        k_lin = 10.0 ** (rician_k_db / 10.0)
    los_amp = math.sqrt(k_lin / (k_lin + 1.0))
    scat_scale = np.sqrt((1.0 / (k_lin + 1.0)) * pdp / 2.0)

    phi0 = rng.uniform(0.0, 2.0 * math.pi, size=n_frames)
    h_t[:, 0] = los_amp * np.exp(1j * phi0)
    h_t[:, : params.cp_samples] += (
        rng.standard_normal((n_frames, params.cp_samples))
        + 1j * rng.standard_normal((n_frames, params.cp_samples))
    ) * scat_scale[None, :]

    return np.fft.fft(h_t, n=params.fft_n, axis=-1)[:, active_fft_idx]


def generate_multipath_shadow_channels(
    n_frames: int,
    params: PhyParams,
    tau_rms_ns: float,
    body_loss_db: float,
    rng: np.random.Generator,
    shadow_duty: float = 0.30,
    mean_shadow_dwell_ms: float = 5.0,
    shadow_sigma_db: float = 3.0,
    shadow_corr_ms: float = 20.0,
    doppler_hz: float = 3.25,
) -> tuple[np.ndarray, np.ndarray]:
    """Generate time-correlated multipath + moving body-shadowing sequence across n_frames.

    ASSUMPTION (Regime 3 moving body shadowing model):
      - Two-state Markov (Gilbert-Elliott) body-obstruction process evolving at the 500 us
        superframe rate (2000 frames/s):
          * State 0 (Unshadowed LOS): 0 dB body attenuation, Rician K = dl_rician_k_min_db (6 dB).
          * State 1 (Body-Shadowed NLOS): mean attenuation = dl_body_loss_db (15.0 dB) plus
            AR(1) correlated log-normal shadow fluctuation (sigma = 3.0 dB, tau_corr = 20 ms),
            with Rician K collapsing to 0 dB per spec B §11.3.
        Stationary shadowed probability = 0.30, mean shadowed burst = 5.0 ms (10 frames,
        comparable to the C6 > 2 ms outage timescale).
      - Underlying multipath taps evolve via first-order Gauss-Markov AR(1) temporal correlation
        rho_d = exp(-2*pi*f_d*T_frame) with f_d = 3.25 Hz (~1.5 m/s performer at 650 MHz).
      - Channel amplitude scaling g[f] = 10^(-shadow_loss_db[f] / 20) is applied directly to
        H_true[f] so rf_snr_db represents the nominal unshadowed physical RF input SNR.
    """
    t_frame_s = params.superframe_us * 1e-6
    t_frame_ms = params.superframe_us * 1e-3
    pdp = build_exponential_pdp(tau_rms_ns, params.f_s, params.cp_samples)
    active_fft_idx = np.array([b % params.fft_n for b in dl_active_bins()], dtype=np.int32)

    mean_dwell_frames = max(1.0, mean_shadow_dwell_ms / t_frame_ms)
    p10 = min(0.95, 1.0 / mean_dwell_frames)
    p01 = min(0.95, p10 * shadow_duty / max(1.0 - shadow_duty, 1e-6))

    states = np.zeros(n_frames, dtype=np.int8)
    state = 1 if rng.random() < shadow_duty else 0
    for f in range(n_frames):
        states[f] = state
        u = rng.random()
        if state == 0 and u < p01:
            state = 1
        elif state == 1 and u < p10:
            state = 0

    alpha_s = math.exp(-t_frame_ms / max(shadow_corr_ms, 1e-3))
    innov_s = shadow_sigma_db * math.sqrt(max(0.0, 1.0 - alpha_s * alpha_s))
    ln_var = np.empty(n_frames, dtype=np.float64)
    cur = rng.normal(0.0, shadow_sigma_db)
    for f in range(n_frames):
        ln_var[f] = cur
        cur = alpha_s * cur + rng.normal(0.0, innov_s)

    shadow_loss_db = np.where(states == 1, np.maximum(0.0, body_loss_db + ln_var), 0.0)

    rho_d = math.exp(-2.0 * math.pi * doppler_hz * t_frame_s)
    innov_d = math.sqrt(max(0.0, 1.0 - rho_d * rho_d))
    n_cp = params.cp_samples
    scat_unit = np.empty((n_frames, n_cp), dtype=np.complex128)
    tap_std = np.sqrt(pdp / 2.0)
    z = (rng.standard_normal(n_cp) + 1j * rng.standard_normal(n_cp)) * tap_std
    for f in range(n_frames):
        scat_unit[f] = z
        w = (rng.standard_normal(n_cp) + 1j * rng.standard_normal(n_cp)) * tap_std
        z = rho_d * z + innov_d * w

    k_los = 10.0 ** (params.dl_rician_k_min_db / 10.0)
    k_shd = 1.0  # K = 0 dB collapse under body shadow (B §11.3)
    k_arr = np.where(states == 1, k_shd, k_los)
    los_amp = np.sqrt(k_arr / (k_arr + 1.0))
    scat_amp = np.sqrt(1.0 / (k_arr + 1.0))
    phi0 = rng.uniform(0.0, 2.0 * math.pi)
    los_phases = phi0 + 2.0 * math.pi * doppler_hz * t_frame_s * np.arange(n_frames)

    h_t = np.zeros((n_frames, params.fft_n), dtype=np.complex128)
    h_t[:, :n_cp] = scat_amp[:, None] * scat_unit
    h_t[:, 0] += los_amp * np.exp(1j * los_phases)

    shadow_gain = 10.0 ** (-shadow_loss_db / 20.0)
    h_t *= shadow_gain[:, None]
    h_active = np.fft.fft(h_t, n=params.fft_n, axis=-1)[:, active_fft_idx]
    return h_active, shadow_loss_db


# ---------------------------------------------------------------------------
# Precomputed per-frame subcarrier trajectories using exact phy_alloc.py APIs
# ---------------------------------------------------------------------------

def build_pair0_sc_indices(mode: str, n_frames: int, params: PhyParams) -> np.ndarray:
    """Return (n_frames, n_sc_per_frame) active-bin positions for pair 0 across n_frames.

    Directly calls dl_partition(s), dl_assign_10pair(n), and dl_assign_8pair(n) from
    reference/wmas_ref/phy_alloc.py so +2-bin staggered pilots and PREREQ-1 cross-frame
    rotation are exact.

    ASSUMPTION: Pair index p = 0 is simulated as the representative DL IEM pair across
    superframes f = 0..n_frames-1 (all pairs are statistically identical by bijection).
    """
    active = dl_active_bins()
    bin_to_pos = {b: i for i, b in enumerate(active)}
    partitions = [dl_partition(s) for s in range(params.n_sym_dl_data)]
    assign_fn = dl_assign_10pair if mode == "10pair" else dl_assign_8pair
    n_clusters_per_sym = (
        params.clusters_per_pair_10 if mode == "10pair" else params.clusters_per_pair_8
    )
    n_sc = params.n_sym_dl_data * n_clusters_per_sym * params.cluster_size_dl

    period = 5 if mode == "10pair" else 8
    table = np.empty((period, n_sc), dtype=np.int32)
    for f in range(period):
        pos_list: list[int] = []
        for s in range(params.n_sym_dl_data):
            _, _, clusters = partitions[s]
            n_global = params.n_sym_dl_data * f + s
            js = assign_fn(n_global)[0]
            for j in js:
                for b in clusters[j]:
                    pos_list.append(bin_to_pos[b])
        table[f] = np.array(pos_list, dtype=np.int32)
    return table[np.arange(n_frames) % period]


# ---------------------------------------------------------------------------
# Core single-point Monte Carlo runner
# ---------------------------------------------------------------------------

@dataclass
class SimResult:
    regime: str
    mode: str
    rf_snr_db: float
    eff_sinr_db: float
    est_nmse_db: float
    ber: float
    per: float
    frames_run: int
    frame_errors: int

    def as_dict(self) -> dict[str, Any]:
        return {
            "regime": self.regime,
            "mode": self.mode,
            "rf_snr_db": round(self.rf_snr_db, 4),
            "eff_sinr_db": round(self.eff_sinr_db, 4) if math.isfinite(self.eff_sinr_db) else self.eff_sinr_db,
            "est_nmse_db": round(self.est_nmse_db, 4) if math.isfinite(self.est_nmse_db) else self.est_nmse_db,
            "ber": self.ber,
            "per": self.per,
            "frames_run": self.frames_run,
            "frame_errors": self.frame_errors,
        }


def simulate_point(
    regime_label: str,
    channel_type: str,
    csi_type: str,
    mode: str,
    rf_snr_db: float,
    frames: int,
    seed: int,
    params: PhyParams,
    evm_floor_db: float | None,
    tau_rms_ns: float,
    rician_k_db: float,
    body_loss_db: float,
    codec: ConvCodecK7,
    estimator: DftCpChannelEstimator,
    quantize_3bit: bool = False,
    batch_size: int = 128,
) -> SimResult:
    """Run deterministic seeded Monte Carlo simulation for one (regime, mode, rf_snr_db) point.

    Uses Common Random Numbers (CRN): the channel realization stream is seeded purely from
    `seed` (shared across SNR points, ideal-vs-DFT CSI, and 10pair-vs-8pair comparisons)
    while payload/noise draws use an independent deterministic sub-stream derived from `seed`.
    """
    ch_rng = np.random.default_rng(seed & 0xFFFFFFFF)
    tx_rng = np.random.default_rng(((seed ^ 0x9E3779B9) + (0 if mode == "10pair" else 17)) & 0xFFFFFFFF)

    if mode == "10pair":
        n_info = params.dl_info_bits_10pair_r34
        rate = params.rate_r34
        n_sc = params.n_sym_dl_data * params.clusters_per_pair_10 * params.cluster_size_dl
    elif mode == "8pair":
        n_info = params.dl_info_bits_8pair_r23
        rate = params.rate_r23
        n_sc = params.n_sym_dl_data * params.clusters_per_pair_8 * params.cluster_size_dl
    else:
        raise ValueError(f"Unsupported mode: {mode}")

    n_coded = n_sc * params.bits_per_sym_16qam
    n_payload = params.dl_required_bits_total - params.tail_bits  # 378 active payload bits
    forced_zero_mask = np.zeros(n_info, dtype=bool)
    forced_zero_mask[n_payload:] = True  # SR-2 spare bits + 6 zero tail bits

    perm, inv_perm = build_depth128_interleaver(n_coded)
    sc_indices_all = build_pair0_sc_indices(mode, frames, params)

    sigma2_th = 0.0 if (math.isinf(rf_snr_db) and rf_snr_db > 0) else 10.0 ** (-rf_snr_db / 10.0)
    sigma2_evm = (
        0.0
        if (evm_floor_db is None or (math.isinf(evm_floor_db) and evm_floor_db < 0))
        else 10.0 ** (evm_floor_db / 10.0)
    )

    if channel_type == "multipath_shadow":
        h_all, shadow_loss_all = generate_multipath_shadow_channels(
            frames, params, tau_rms_ns, body_loss_db, ch_rng
        )
    elif channel_type == "multipath":
        h_all = generate_multipath_channels(frames, params, tau_rms_ns, rician_k_db, ch_rng)
        shadow_loss_all = np.zeros(frames, dtype=np.float64)
    elif channel_type == "awgn":
        h_all = np.ones((frames, params.active_sc_dl), dtype=np.complex128)
        shadow_loss_all = np.zeros(frames, dtype=np.float64)
    else:
        raise ValueError(f"Unknown channel_type: {channel_type}")

    total_bit_errors = 0
    total_frame_errors = 0
    nmse_accum = 0.0

    for start in range(0, frames, batch_size):
        end = min(start + batch_size, frames)
        B = end - start

        info_bits = np.zeros((B, n_info), dtype=np.int8)
        info_bits[:, :n_payload] = tx_rng.integers(0, 2, size=(B, n_payload), dtype=np.int8)

        coded = codec.encode_punctured(info_bits, rate, n_coded)
        interleaved = coded[:, perm]
        tx_syms = qam16_gray_modulate(interleaved)

        h_batch = h_all[start:end]
        sc_idx = sc_indices_all[start:end]
        row_idx = np.arange(B)[:, None]
        h_data = h_batch[row_idx, sc_idx]

        # ASSUMPTION: Combined RF/PHY EVM floor (-34.0 dB) is modeled as circular complex
        # Gaussian distortion proportional to local received signal power |H_k|^2 (TX EVM
        # passes through channel; RX EVM scales with AGC-normalized signal), while thermal
        # AWGN has fixed variance sigma2_th = 10^(-rf_snr_db / 10).
        mean_h_pow = np.mean(np.abs(h_batch) ** 2, axis=-1, keepdims=True)
        evm_var_frame = sigma2_evm * mean_h_pow
        total_var_frame = sigma2_th + evm_var_frame

        if csi_type == "ideal":
            h_est_batch = h_batch
            nmse_batch = np.zeros(B, dtype=np.float64)
        elif csi_type == "dft":
            h_est_batch, nmse_batch = estimator.estimate_batch(h_batch, total_var_frame, tx_rng)
        else:
            raise ValueError(f"Unknown csi_type: {csi_type}")

        nmse_accum += float(np.sum(nmse_batch))
        h_est_data = h_est_batch[row_idx, sc_idx]

        noise_std = np.sqrt((sigma2_th + sigma2_evm * np.abs(h_data) ** 2) / 2.0)
        noise = (tx_rng.standard_normal(tx_syms.shape) + 1j * tx_rng.standard_normal(tx_syms.shape)) * noise_std
        rx_syms = h_data * tx_syms + noise

        csi_err_var = nmse_batch[:, None] * mean_h_pow
        sigma2_llr = sigma2_th + sigma2_evm * np.abs(h_est_data) ** 2 + csi_err_var

        llrs_interleaved = qam16_gray_soft_demap(
            rx_syms, h_est_data, sigma2_llr, quantize_3bit=quantize_3bit
        )
        llrs_coded = llrs_interleaved[:, inv_perm]

        dec_bits = codec.decode_punctured(
            llrs_coded, n_info, rate, forced_zero_mask=forced_zero_mask
        )

        bit_errs_per_frame = np.sum(dec_bits[:, :n_payload] != info_bits[:, :n_payload], axis=-1)
        total_bit_errors += int(np.sum(bit_errs_per_frame))
        total_frame_errors += int(np.sum(bit_errs_per_frame > 0))

    mean_nmse = nmse_accum / max(frames, 1)
    est_nmse_db = float("-inf") if mean_nmse <= 0.0 else 10.0 * math.log10(mean_nmse)

    if channel_type == "multipath_shadow":
        mean_shadow_gain_lin = float(np.mean(10.0 ** (-shadow_loss_all / 10.0)))
        eff_rf_snr_db = rf_snr_db + 10.0 * math.log10(max(mean_shadow_gain_lin, 1e-15))
    else:
        eff_rf_snr_db = rf_snr_db

    eff_sinr_db = compute_effective_sinr_db(
        eff_rf_snr_db,
        evm_floor_db=evm_floor_db,
        est_nmse_db=None if math.isinf(est_nmse_db) else est_nmse_db,
    )

    ber = total_bit_errors / float(frames * n_payload)
    per = total_frame_errors / float(frames)
    return SimResult(
        regime=regime_label,
        mode=mode,
        rf_snr_db=rf_snr_db,
        eff_sinr_db=eff_sinr_db,
        est_nmse_db=est_nmse_db,
        ber=ber,
        per=per,
        frames_run=frames,
        frame_errors=total_frame_errors,
    )


# ---------------------------------------------------------------------------
# Sweep orchestration, CLI, and formatted stdout / CSV reporting
# ---------------------------------------------------------------------------

def _parse_evm_arg(raw: str | None, default_db: float) -> float | None:
    if raw is None:
        return default_db
    s = raw.strip().lower()
    if s in ("none", "off", "disable", "disabled", "-inf"):
        return None
    return float(s)


def _snr_grid(snr_min: float, snr_max: float, snr_step: float) -> list[float]:
    if snr_step <= 0:
        raise ValueError("--snr-step must be > 0")
    n_pts = int(math.floor((snr_max - snr_min) / snr_step + 1e-9)) + 1
    return [round(snr_min + i * snr_step, 6) for i in range(max(1, n_pts))]


def run_sweep(
    regime: str,
    mode: str,
    snr_points: list[float],
    frames: int,
    seed: int,
    params: PhyParams,
    evm_floor_db: float | None,
    compare_no_evm: bool = False,
    csi_option: str = "auto",
    tau_rms_ns: float | None = None,
    rician_k_db: float = 0.0,
    body_loss_db: float | None = None,
    dft_mode: str = "wls",
    quantize_3bit: bool = False,
) -> list[SimResult]:
    """Execute the configured sweep across regimes, modes, and SNR points."""
    tau = params.dl_est_tau_rms_max_ns if tau_rms_ns is None else tau_rms_ns
    bloss = params.dl_body_loss_db if body_loss_db is None else body_loss_db

    modes = ["10pair", "8pair"] if mode == "both" else [mode]
    regimes_req = (
        ["awgn", "multipath", "multipath_shadow"] if regime == "all" else [regime]
    )

    tasks: list[tuple[str, str, str, float | None]] = []
    for reg in regimes_req:
        if reg == "awgn":
            if compare_no_evm:
                tasks.append(("awgn_thermal", "awgn", "ideal", None))
                tasks.append(("awgn_evm", "awgn", "ideal", evm_floor_db))
            else:
                tasks.append(("awgn", "awgn", "ideal", evm_floor_db))
        elif reg == "multipath":
            if csi_option in ("auto", "both"):
                tasks.append(("multipath_ideal", "multipath", "ideal", evm_floor_db))
                tasks.append(("multipath_dft", "multipath", "dft", evm_floor_db))
            elif csi_option == "ideal":
                tasks.append(("multipath_ideal", "multipath", "ideal", evm_floor_db))
            else:
                tasks.append(("multipath_dft", "multipath", "dft", evm_floor_db))
        elif reg == "multipath_shadow":
            if csi_option == "both":
                tasks.append(("multipath_shadow_ideal", "multipath_shadow", "ideal", evm_floor_db))
                tasks.append(("multipath_shadow_dft", "multipath_shadow", "dft", evm_floor_db))
            elif csi_option == "ideal":
                tasks.append(("multipath_shadow_ideal", "multipath_shadow", "ideal", evm_floor_db))
            else:
                tasks.append(("multipath_shadow", "multipath_shadow", "dft", evm_floor_db))
        else:
            raise ValueError(f"Unknown regime: {reg}")

    codec = ConvCodecK7()
    estimator = DftCpChannelEstimator(params, dft_mode=dft_mode)
    results: list[SimResult] = []

    for label, ch_type, csi_type, evm_val in tasks:
        for m in modes:
            for snr_db in snr_points:
                res = simulate_point(
                    regime_label=label,
                    channel_type=ch_type,
                    csi_type=csi_type,
                    mode=m,
                    rf_snr_db=snr_db,
                    frames=frames,
                    seed=seed,
                    params=params,
                    evm_floor_db=evm_val,
                    tau_rms_ns=tau,
                    rician_k_db=rician_k_db,
                    body_loss_db=bloss,
                    codec=codec,
                    estimator=estimator,
                    quantize_3bit=quantize_3bit,
                )
                results.append(res)
    return results


def write_results_csv(path: str, results: list[SimResult]) -> None:
    """Write simulation results to CSV with documented schema."""
    parent = os.path.dirname(os.path.abspath(path))
    if parent:
        os.makedirs(parent, exist_ok=True)
    with open(path, "w", newline="", encoding="utf-8") as fh:
        writer = csv.DictWriter(fh, fieldnames=CSV_COLUMNS)
        writer.writeheader()
        for r in results:
            writer.writerow(r.as_dict())


def format_summary_table(results: list[SimResult], params: PhyParams, evm_floor_db: float | None) -> str:
    """Render readable stdout table separating physical RF SNR from effective SINR."""
    sinr_sr1 = compute_effective_sinr_db(
        params.dl_snr_nominal_db, params.dl_evm_floor_db, params.dl_nmse_gate_db
    )
    sinr_dft = compute_effective_sinr_db(
        params.dl_snr_nominal_db, params.dl_evm_floor_db, params.dl_est_nmse_200ns_k0_db
    )
    evm_str = "OFF (thermal-only)" if evm_floor_db is None else f"{evm_floor_db:.1f} dB"
    lines = [
        "=== WMAS M3-RF-1 Downlink PER vs. Physical RF Input SNR (with Effective SINR Accounting) ===",
        f"Normative anchors (params/link_budget.yaml): RF_SNR_nom={params.dl_snr_nominal_db:.1f} dB | "
        f"EVM_floor={params.dl_evm_floor_db:.1f} dB | SR-1 SINR={sinr_sr1:.1f} dB (spec {params.dl_sinr_sr1_gate_db:.1f}) | "
        f"DFT Ceiling SINR={sinr_dft:.1f} dB (spec {params.dl_sinr_dft_ceiling_db:.1f})",
        f"Active run EVM floor setting: {evm_str}",
        "",
        f"{'regime':<22} {'mode':<7} {'rf_snr_db':>9} {'eff_sinr_db':>11} {'est_nmse_db':>11} "
        f"{'ber':>10} {'per':>10} {'frames':>7} {'errs':>6}",
        "-" * 101,
    ]
    for r in results:
        nmse_s = "-inf" if math.isinf(r.est_nmse_db) else f"{r.est_nmse_db:11.2f}"
        sinr_s = "inf" if math.isinf(r.eff_sinr_db) else f"{r.eff_sinr_db:11.2f}"
        lines.append(
            f"{r.regime:<22} {r.mode:<7} {r.rf_snr_db:9.2f} {sinr_s:>11} {nmse_s:>11} "
            f"{r.ber:10.3e} {r.per:10.3e} {r.frames_run:7d} {r.frame_errors:6d}"
        )
    return "\n".join(lines)


def build_arg_parser(params: PhyParams) -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(
        description="WMAS M3-RF-1 Three-Condition DL PER vs. Physical RF Input SNR Harness"
    )
    p.add_argument(
        "--regime",
        choices=["awgn", "multipath", "multipath_shadow", "all"],
        default="all",
        help="Channel regime to simulate (default: all).",
    )
    p.add_argument(
        "--mode",
        choices=["10pair", "8pair", "both"],
        default="both",
        help="DL operating mode: 10pair (R=3/4) or 8pair (R=2/3 PREREQ-1) (default: both).",
    )
    p.add_argument("--snr-min", type=float, default=6.0, help="Min physical RF input SNR (dB).")
    p.add_argument("--snr-max", type=float, default=42.0, help="Max physical RF input SNR (dB).")
    p.add_argument("--snr-step", type=float, default=6.0, help="RF SNR sweep step (dB).")
    p.add_argument("--frames", type=int, default=200, help="Monte Carlo superframes per SNR point.")
    p.add_argument("--seed", type=int, default=20261216, help="Deterministic PRNG seed.")
    p.add_argument("--out-csv", type=str, default=None, help="Optional CSV output file path.")
    p.add_argument(
        "--evm-floor-db",
        type=str,
        default=str(params.dl_evm_floor_db),
        help=(
            f"Combined RF/PHY EVM floor in dB (default {params.dl_evm_floor_db} from "
            "params/link_budget.yaml; pass 'none' or use --no-evm-floor for thermal-only)."
        ),
    )
    p.add_argument(
        "--no-evm-floor",
        action="store_true",
        help="Disable the EVM impairment floor (equivalent to --evm-floor-db none).",
    )
    p.add_argument(
        "--compare-evm",
        action="store_true",
        help="In AWGN regime, output both thermal-only (awgn_thermal) and EVM-limited (awgn_evm).",
    )
    p.add_argument(
        "--csi",
        choices=["auto", "dft", "ideal", "both"],
        default="auto",
        help=(
            "Channel estimation mode for multipath regimes: 'auto' runs ideal+dft on multipath "
            "and dft on multipath_shadow (default: auto)."
        ),
    )
    p.add_argument(
        "--dft-mode",
        choices=["wls", "iter"],
        default="wls",
        help="DFT CP smoother solver: 'wls' (closed-form CP subspace projection) or 'iter' (PG loop).",
    )
    p.add_argument(
        "--tau-rms-ns",
        type=float,
        default=params.dl_est_tau_rms_max_ns,
        help=f"Multipath RMS delay spread in ns (default {params.dl_est_tau_rms_max_ns} from params).",
    )
    p.add_argument(
        "--rician-k-db",
        type=float,
        default=0.0,
        help="Multipath Rician K factor in dB for Regime 2 (default: 0.0 dB per B §10).",
    )
    p.add_argument(
        "--body-loss-db",
        type=float,
        default=params.dl_body_loss_db,
        help=f"Mean shadowed-state body loss in dB for Regime 3 (default {params.dl_body_loss_db}).",
    )
    p.add_argument(
        "--llr-3bit",
        action="store_true",
        help="Enable optional 3-bit LLR quantization per spec B §8.",
    )
    p.add_argument(
        "--quick",
        action="store_true",
        help="Fast smoke-test preset (< 10 s locally: 50 frames/pt, SNR 8..32 dB step 8 dB).",
    )
    return p


def main(argv: list[str] | None = None) -> int:
    params = PhyParams.from_repo()
    parser = build_arg_parser(params)
    args = parser.parse_args(argv)

    if args.quick:
        snr_points = [8.0, 16.0, 24.0, 32.0]
        frames = 50
    else:
        snr_points = _snr_grid(args.snr_min, args.snr_max, args.snr_step)
        frames = args.frames

    evm_floor_db = None if args.no_evm_floor else _parse_evm_arg(args.evm_floor_db, params.dl_evm_floor_db)

    t0 = time.perf_counter()
    results = run_sweep(
        regime=args.regime,
        mode=args.mode,
        snr_points=snr_points,
        frames=frames,
        seed=args.seed,
        params=params,
        evm_floor_db=evm_floor_db,
        compare_no_evm=args.compare_evm,
        csi_option=args.csi,
        tau_rms_ns=args.tau_rms_ns,
        rician_k_db=args.rician_k_db,
        body_loss_db=args.body_loss_db,
        dft_mode=args.dft_mode,
        quantize_3bit=args.llr_3bit,
    )
    elapsed = time.perf_counter() - t0

    print(format_summary_table(results, params, evm_floor_db))
    print(f"\nCompleted {len(results)} SNR points ({frames} frames/pt) in {elapsed:.2f} s.")
    if args.out_csv:
        write_results_csv(args.out_csv, results)
        print(f"Wrote CSV results to {args.out_csv}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
