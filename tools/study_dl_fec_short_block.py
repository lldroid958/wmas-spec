#!/usr/bin/env python3
"""WMAS Area-2 short-block FEC trade study (AWGN only).

Compares, at the exact WMAS DL block size (378 payload bits + 6 overhead = 384
information bits):

  * Baseline : punctured K=7 convolutional code, G = [171o, 133o], soft Viterbi.
  * Candidate: CRC-aided polar (mother N=512), SC or SCL(L) decoding,
             repetition rate-matched to N=640 for the 8-pair R=2/3 case.
  * Benchmark: Polyanskiy-Poor-Verdu normal approximation (finite blocklength),
             both BI-AWGN (apples-to-apples with the BPSK-mapped simulation)
             and unconstrained real AWGN.  Analytic, NOT simulated.

Scope guard rails (task brief):
  * AWGN + independent per-bit noise only.  NO multipath / shadowing / block
    fading harness here (that is Task 1).  No spec/, params/, rtl/, freeze/
    writes: params/*.yaml are only READ (regex scalar extraction, no PyYAML).
  * stdlib + numpy only.

Study mapping (documented deviations from the live PHY):
  # ASSUMPTION: coded bits are BPSK-mapped on AWGN (modulation-neutral Es/N0
    study).  The live DL uses Gray 16-QAM; at equal soft-demapper Es/N0 the
    FEC-only ranking carries over to first order.
  # ASSUMPTION: equal-K comparison.  Both codes carry 378 payload bits + 6
    overhead bits (K7: 6 zero tail bits; polar: CRC-6).  Live 8-pair R=2/3
    instead uses K=426 with 42 KNOWN zero spare bits (SR-2) + 0.5 dB padding
    credit (dl_pad_credit_8pair_db).  Here the 64 surplus channel bits at
    (K=384, N=640) are spent on repetition for BOTH codes instead; known-zero
    padding would be strictly stronger for either code, so this is a
    controlled, slightly pessimistic comparison for the 8-pair mode.
  # ASSUMPTION: Eb/N0 references the 384 information bits (overhead included),
    identical accounting for both codes.  BER/BLER are measured on the 378
    payload bits only.

Puncturing patterns (mother R=1/2, output order x0 y0 x1 y1 ...):
  R=1/2 : X=[1],   Y=[1]      (keep all)                    384 -> 768 bits
  R=2/3 : X=[1,1], Y=[1,0]    (classic period-2, drop y1)   384 -> 576 bits
  R=3/4 : X=[1,1,0],Y=[1,0,1] (classic period-3, 802.11-style) 384 -> 512 bits
Rate matching to the exact WMAS channel-bit counts:
  r34: N=512 (puncture only, exact).
  r23: N=640 = 576 punctured + 64 repetitions, uniform stride 9 over the
       punctured stream; receiver adds repeated LLRs (Chase-style combining).
Polar rate matching:
  r34: mother N=512, K=384, no rate matching.
  r23: mother N=512 + 128 repetitions, uniform stride 4 (K/N=0.6 >= 9/16, so
       3GPP TS 38.212 would also select the 512 mother with repetition;
       # ASSUMPTION: uniform-stride repeat instead of 3GPP head-repeat).

Decoder notes:
  * Viterbi: exact soft ACS, 64 states, known start/end state 0 (6 tail bits),
    full traceback.  Punctured positions get LLR=0.  Generator window presents
    delay 0..6 at bits 6..0 (state bits bit-reversed into the window) so the
    implemented code is the true 171o/133o (dfree=10), not its reciprocal.
  * Polar SC: exact boxplus f(a,b) (log-domain, numerically stable), g=b+(1-2s)a.
  * Polar SCL: LLR-based path metric (Balatsoukas-Stimming), Tal-Vardy-style
    path activation (only path 0 starts active, others at PM=inf), list
    pruning at every information leaf, frozen-bit penalty included; CRC-6
    aided final selection, fallback to min-PM if no candidate passes.
  # ASSUMPTION: CRC-6 polynomial x^6 + x^5 + 1 (0x61, 3GPP g_CRC6), MSB-first,
    systematic, placed in the last 6 information positions.  CRC-6 is weak
    (false-accept ~2^-6 per wrong candidate); the live payload already carries
    CRC-22 inside the 378 bits, which backstops undetected errors.
  # ASSUMPTION: polar frozen set by Gaussian-approximation density evolution
    (default) at design Eb/N0 = 2.0 dB on the mother rate 384/512; optional
    capacity-matched BEC Bhattacharyya recursion (--construction bec).

All hardware numbers printed by this tool are ANALYTIC micro-architecture
estimates (# ASSUMPTION), not synthesis or measured RTL results.
"""
from __future__ import annotations

import argparse
import csv
import math
import re
import sys
import time
from dataclasses import dataclass
from pathlib import Path

import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[1]

# --------------------------------------------------------------------------
# Read-only repo parameter extraction (regex; no PyYAML dependency).
# Fallback defaults are the values quoted in the task brief / public repo.
# --------------------------------------------------------------------------
_PARAM_SOURCES = {
    "dl_required_bits_total": ("bit_budget.yaml", 384),
    "tail_bits": ("bit_budget.yaml", 6),
    "dl_info_bits_8pair_r23": ("bit_budget.yaml", 426),
    "dl_spare_8pair_r23": ("bit_budget.yaml", 42),
    "dl_pad_credit_8pair_db": ("link_budget.yaml", 0.5),
    "dl_req_esn0_deff5_db": ("link_budget.yaml", 27.4),
    "dl_req_esn0_deff6_db": ("link_budget.yaml", 24.1),
    "dl_sinr_dft_ceiling_db": ("link_budget.yaml", 33.3),
    "dl_awgn_coding_gain_r23_db": ("link_budget.yaml", 1.2),
    "dec_fast_ms": ("latency_budget.yaml", 0.035),
    "m2_decode_max_us": ("verif_gates.yaml", 35),
}
_PARAM_KEY_ALIAS = {"dec_fast_ms": "dec_fast"}


def load_repo_params() -> tuple[dict, dict]:
    """Return (values, provenance).  Reads params/*.yaml if present; never writes."""
    vals, prov = {}, {}
    for name, (fname, default) in _PARAM_SOURCES.items():
        key = _PARAM_KEY_ALIAS.get(name, name)
        path = REPO_ROOT / "params" / fname
        got = None
        if path.is_file():
            txt = path.read_text(encoding="utf-8", errors="replace")
            m = re.search(rf"^\s*{re.escape(key)}\s*:\s*\{{\s*value:\s*([-+0-9.eE]+)",
                          txt, re.MULTILINE)
            if m is None:
                m = re.search(rf"^\s*{re.escape(key)}\s*:\s*([-+0-9.eE]+)\s*$",
                              txt, re.MULTILINE)
            if m is not None:
                got = float(m.group(1))
        if got is None:
            vals[name] = float(default)
            prov[name] = "task-brief default (repo file/key not found) # ASSUMPTION"
        else:
            vals[name] = got
            prov[name] = f"repo:params/{fname}"
    return vals, prov


# --------------------------------------------------------------------------
# K=7 convolutional code (NASA/CCSDS mother), G1=171o, G2=133o.
# --------------------------------------------------------------------------
G1, G2 = 0o171, 0o133
NSTATES = 64


def _parity7_table() -> np.ndarray:
    return np.array([bin(w).count("1") & 1 for w in range(128)], dtype=np.uint8)


_PAR7 = _parity7_table()
_S = np.arange(NSTATES, dtype=np.int64)
_PREV0 = _S >> 1
_PREV1 = (_S >> 1) + 32
_UB = (_S & 1).astype(np.int64)
# State convention: newest past bit at LSB (state = ((state<<1)|u)&63).
# The generator window must present delay 0..6 at bits 6..0, so the 6 state
# bits are bit-reversed into the window; otherwise the code becomes the
# (inferior) reciprocal-terminated code instead of true 171o/133o.
_REV6 = np.array([int(f"{s:06b}"[::-1], 2) for s in range(64)], dtype=np.int64)
_WIN = (_REV6[_S][:, None] | (np.array([0, 1])[None, :] << 6))
_O0 = _PAR7[_WIN & G1].astype(np.float64)
_O1 = _PAR7[_WIN & G2].astype(np.float64)
_SGN0 = 2.0 * _O0 - 1.0
_SGN1 = 2.0 * _O1 - 1.0

PUNCT_PATTERNS = {
    "r12": (np.array([1]), np.array([1])),
    "r23": (np.array([1, 1]), np.array([1, 0])),
    "r34": (np.array([1, 1, 0]), np.array([1, 0, 1])),
}
RATE_N = {"r12": 768, "r23": 640, "r34": 512}
K_INFO = 384
K_PAYLOAD = 378
POLAR_MOTHER = 512


def k7_encode(info: np.ndarray) -> np.ndarray:
    """(F,T) info bits -> (F,2T) mother-code bits, x_t then y_t."""
    info = np.asarray(info, dtype=np.uint8)
    F, T = info.shape
    state = np.zeros(F, dtype=np.int64)
    out = np.empty((F, 2 * T), dtype=np.uint8)
    for t in range(T):
        u = info[:, t].astype(np.int64)
        w = (u << 6) | _REV6[state]
        out[:, 2 * t] = _PAR7[w & G1]
        out[:, 2 * t + 1] = _PAR7[w & G2]
        state = ((state << 1) | u) & 63
    return out


def k7_rate_plan(rate: str, k_info: int = K_INFO) -> tuple[np.ndarray, np.ndarray]:
    """Return (keep_idx into mother stream, rep_idx into kept stream)."""
    X, Y = PUNCT_PATTERNS[rate]
    T = k_info
    mask = np.empty(2 * T, dtype=bool)
    mask[0::2] = np.tile(X, (T + len(X) - 1) // len(X))[:T]
    mask[1::2] = np.tile(Y, (T + len(Y) - 1) // len(Y))[:T]
    keep = np.flatnonzero(mask)
    n_rep = RATE_N[rate] - keep.size
    if n_rep < 0:
        raise ValueError(f"rate {rate}: punctured stream longer than N")
    if n_rep == 0:
        rep = np.empty(0, dtype=np.int64)
    else:
        stride = keep.size // n_rep
        if stride * n_rep != keep.size:
            raise ValueError("repetition stride must divide kept length exactly")
        rep = np.arange(0, keep.size, stride, dtype=np.int64)
    assert keep.size + rep.size == RATE_N[rate]
    return keep, rep


def k7_encode_frame(data: np.ndarray, rate: str) -> tuple[np.ndarray, np.ndarray]:
    """(F,378) payload -> (channel bits (F,N), trellis info (F,384))."""
    data = np.asarray(data, dtype=np.uint8)
    F = data.shape[0]
    tail = np.zeros((F, K_INFO - K_PAYLOAD), dtype=np.uint8)
    info = np.concatenate([data, tail], axis=1)
    mother = k7_encode(info)
    keep, rep = k7_rate_plan(rate)
    parts = [mother[:, keep]]
    if rep.size:
        parts.append(mother[:, keep[rep]])
    return np.concatenate(parts, axis=1), info


def k7_depuncture(llr: np.ndarray, rate: str) -> np.ndarray:
    """(F,N) channel LLRs -> (F,768) mother LLRs (0 at punctured, sum at repeats)."""
    keep, rep = k7_rate_plan(rate)
    F = llr.shape[0]
    m = np.zeros((F, 2 * K_INFO), dtype=np.float64)
    m[:, keep] = llr[:, : keep.size]
    if rep.size:
        m[:, keep[rep]] += llr[:, keep.size:]
    return m


def viterbi_decode(llr: np.ndarray, T: int = K_INFO) -> np.ndarray:
    """Batched soft Viterbi, start/end state 0.  (F,2T) LLR -> (F,T) hard bits."""
    llr = np.asarray(llr, dtype=np.float64)
    F = llr.shape[0]
    pm = np.full((F, NSTATES), np.inf)
    pm[:, 0] = 0.0
    surv = np.empty((T, F, NSTATES), dtype=bool)
    for t in range(T):
        cost = (llr[:, 2 * t][:, None, None] * _SGN0
                + llr[:, 2 * t + 1][:, None, None] * _SGN1)
        c0 = pm[:, _PREV0] + cost[:, _PREV0, _UB]
        c1 = pm[:, _PREV1] + cost[:, _PREV1, _UB]
        sel = c1 < c0
        surv[t] = sel
        pm = np.where(sel, c1, c0)
    state = np.zeros(F, dtype=np.int64)
    fidx = np.arange(F)
    uhat = np.empty((T, F), dtype=np.uint8)
    for t in range(T - 1, -1, -1):
        uhat[t] = (state & 1).astype(np.uint8)
        state = (state >> 1) | (surv[t, fidx, state].astype(np.int64) << 5)
    return uhat.T


# --------------------------------------------------------------------------
# Polar code: Kronecker F^{tensor n}, natural (non-bit-reversed) order.
# --------------------------------------------------------------------------
def polar_transform(x: np.ndarray) -> np.ndarray:
    """In-place row-wise x <- x F^{tensor n}, F=[[1,0],[1,1]]."""
    R, n = x.shape
    m = 1
    while m < n:
        v = x.reshape(R, n // (2 * m), 2, m)
        v[:, :, 0, :] ^= v[:, :, 1, :]
        m *= 2
    return x


def _phi(x: np.ndarray) -> np.ndarray:
    """GA check-node phi (Chung-style closed-form approximation)."""
    x = np.abs(np.asarray(x, dtype=np.float64))
    out = np.empty_like(x)
    s = x < 10.0
    out[s] = np.exp(-0.4527 * x[s] ** 0.86 + 0.0218)
    xl = x[~s]
    out[~s] = np.sqrt(np.pi / xl) * np.exp(-xl / 4.0) * (1.0 - 10.0 / (7.0 * xl))
    return np.clip(out, 1e-12, 1.0 - 1e-12)


def _phi_inv(y: np.ndarray) -> np.ndarray:
    y = np.asarray(y, dtype=np.float64)
    lo = np.full_like(y, 1e-10)
    hi = np.full_like(y, 1e6)
    for _ in range(80):
        mid = 0.5 * (lo + hi)
        gt = _phi(mid) > y
        lo = np.where(gt, mid, lo)
        hi = np.where(gt, hi, mid)
    return 0.5 * (lo + hi)


def polar_frozen_set(k: int = K_INFO, n: int = POLAR_MOTHER,
                     construction: str = "ga",
                     design_esn0_lin: float = 1.19) -> np.ndarray:
    """Return boolean frozen mask (True = frozen).  Worst n-k channels frozen."""
    if construction == "ga":
        # ASSUMPTION: GA initial LLR mean 4*Es/N0 (BPSK, unit symbol energy).
        m = np.array([4.0 * design_esn0_lin])
        while m.size < n:
            p = _phi(m)
            lo = _phi_inv(1.0 - (1.0 - p) ** 2)
            hi = 2.0 * m
            # Interleave (NOT concat): Arikan recursion z_{2i}=2z_i-z_i^2,
            # z_{2i+1}=z_i^2 puts the NEW split bit at the LSB, so the FIRST
            # split stays the MSB -- matching the natural-order SC tree.
            m2 = np.empty(2 * m.size)
            m2[0::2] = lo
            m2[1::2] = hi
            m = m2
        order = np.argsort(m, kind="stable")
    elif construction == "bec":
        # ASSUMPTION: capacity-matched BEC, eps = 1 - C_BIAWGN(design SNR).
        eps = 1.0 - biawgn_c_v(design_esn0_lin)[0]
        z = np.array([eps])
        while z.size < n:
            z2 = np.empty(2 * z.size)
            z2[0::2] = 2.0 * z - z * z   # worse child at even (LSB=0) index
            z2[1::2] = z * z             # better child at odd index
            z = z2
        order = np.argsort(-z, kind="stable")
    else:
        raise ValueError(construction)
    frozen = np.zeros(n, dtype=bool)
    frozen[order[: n - k]] = True
    return frozen


def crc6(bits: np.ndarray) -> np.ndarray:
    """CRC-6, poly x^6+x^5+1 (0x61), MSB-first.  (R,L) -> (R,6)."""
    b = np.asarray(bits, dtype=np.uint8)
    reg = np.zeros(b.shape[0], dtype=np.uint8)
    for i in range(b.shape[1]):
        fb = ((reg >> 5) ^ b[:, i]) & 1
        reg = ((reg << 1) & 0x3F) ^ (fb * 0x21)
    return np.stack([(reg >> s) & 1 for s in (5, 4, 3, 2, 1, 0)], axis=1)


def polar_encode(data: np.ndarray, info_idx: np.ndarray,
                 n: int = POLAR_MOTHER) -> np.ndarray:
    """(F,378) payload -> (F,n) mother codeword (CRC-6 in last 6 info positions)."""
    data = np.asarray(data, dtype=np.uint8)
    F = data.shape[0]
    assert info_idx.size == K_INFO
    u = np.zeros((F, n), dtype=np.uint8)
    u[:, info_idx[:K_PAYLOAD]] = data
    u[:, info_idx[K_PAYLOAD:]] = crc6(data)
    return polar_transform(u)


def polar_rate_match(x: np.ndarray, rate: str) -> tuple[np.ndarray, np.ndarray]:
    """Mother (F,512) -> channel bits (F,N); returns (cw, repeat_idx)."""
    n_target = RATE_N[rate]
    n_rep = n_target - x.shape[1]
    if n_rep == 0:
        return x, np.empty(0, dtype=np.int64)
    stride = x.shape[1] // n_rep
    assert stride * n_rep == x.shape[1]
    rep = np.arange(0, x.shape[1], stride, dtype=np.int64)
    return np.concatenate([x, x[:, rep]], axis=1), rep


def polar_llr_combine(llr: np.ndarray, rep: np.ndarray) -> np.ndarray:
    base = llr[:, :POLAR_MOTHER].copy()
    if rep.size:
        base[:, rep] += llr[:, POLAR_MOTHER:]
    return base


def _boxplus(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    """Exact SC f-function in the log domain (stable)."""
    ma, mb = np.abs(a), np.abs(b)
    return (np.sign(a) * np.sign(b) * np.minimum(ma, mb)
            + np.logaddexp(0.0, -(ma + mb))
            - np.logaddexp(0.0, -np.abs(ma - mb)))


def polar_sc_decode(llr: np.ndarray, frozen: np.ndarray) -> np.ndarray:
    """Batched SC decode.  (F,N) LLR -> (F,N) u-hat."""
    def rec(l: np.ndarray, fz: np.ndarray) -> np.ndarray:
        n = l.shape[1]
        if n == 1:
            if fz[0]:
                return np.zeros((l.shape[0], 1), dtype=np.uint8)
            return (l[:, :1] < 0.0).astype(np.uint8)
        h = n // 2
        a, b = l[:, :h], l[:, h:]
        u1 = rec(_boxplus(a, b), fz[:h])
        s = polar_transform(u1.copy())
        beta = b + (1.0 - 2.0 * s.astype(np.float64)) * a
        u2 = rec(beta, fz[h:])
        return np.concatenate([u1, u2], axis=1)
    return rec(np.asarray(llr, dtype=np.float64), frozen)


def polar_scl_decode(llr: np.ndarray, frozen: np.ndarray, L: int
                     ) -> tuple[np.ndarray, np.ndarray]:
    """Batched SCL, LLR-based path metric.  Returns (u (F,L,N), pm (F,L))."""
    llr = np.asarray(llr, dtype=np.float64)
    F = llr.shape[0]
    R = F * L
    base = (np.arange(F) * L)[:, None]

    def rec(l: np.ndarray, fz: np.ndarray, pm: np.ndarray):
        n = l.shape[1]
        if n == 1:
            lv = l[:, 0]
            pen0 = np.where(lv < 0.0, -lv, 0.0)
            if fz[0]:
                return (np.zeros((R, 1), dtype=np.uint8), pm + pen0, np.arange(R))
            pen1 = np.where(lv >= 0.0, lv, 0.0)
            cand = np.stack([(pm + pen0).reshape(F, L),
                             (pm + pen1).reshape(F, L)], axis=2).reshape(F, 2 * L)
            order = np.argsort(cand, axis=1, kind="stable")[:, :L]
            rows = (base + order // 2).ravel()
            bits = (order % 2).astype(np.uint8).ravel()
            pmn = np.take_along_axis(cand, order, axis=1).ravel()
            return bits[:, None], pmn, rows
        h = n // 2
        a, b = l[:, :h], l[:, h:]
        u1, pm1, perm1 = rec(_boxplus(a, b), fz[:h], pm)
        a, b = a[perm1], b[perm1]
        s = polar_transform(u1.copy())
        beta = b + (1.0 - 2.0 * s.astype(np.float64)) * a
        u2, pm2, perm2 = rec(beta, fz[h:], pm1)
        return np.concatenate([u1[perm2], u2], axis=1), pm2, perm1[perm2]

    # Tal-Vardy-style activation: only path 0 per frame starts active (PM=0);
    # the other L-1 rows start at PM=inf so duplicate children of identical
    # inactive paths can never crowd out the split of an active path.
    pm_init = np.full(R, np.inf)
    pm_init.reshape(F, L)[:, 0] = 0.0
    u, pm, _ = rec(np.repeat(llr, L, axis=0), frozen, pm_init)
    return u.reshape(F, L, -1), pm.reshape(F, L)


def polar_decode_payload(llr: np.ndarray, frozen: np.ndarray, info_idx: np.ndarray,
                         decoder: str = "scl", L: int = 8
                         ) -> tuple[np.ndarray, np.ndarray]:
    """Return (payload_hat (F,378), crc_pass (F,))."""
    if decoder == "sc":
        u = polar_sc_decode(llr, frozen)
        data = u[:, info_idx[:K_PAYLOAD]]
        ok = np.all(crc6(data) == u[:, info_idx[K_PAYLOAD:]], axis=1)
        return data, ok
    uc, pm = polar_scl_decode(llr, frozen, L)
    F = llr.shape[0]
    data_c = uc[:, :, info_idx[:K_PAYLOAD]]
    crc_rx = uc[:, :, info_idx[K_PAYLOAD:]]
    ok = np.all(crc6(data_c.reshape(F * L, K_PAYLOAD)).reshape(F, L, 6) == crc_rx,
                axis=2)
    ok &= np.isfinite(pm)          # inactive list rows can never be selected
    score = np.where(ok, pm, np.inf)
    allfail = np.all(~ok, axis=1)
    score[allfail] = pm[allfail]   # no CRC pass -> min-PM fallback
    pick = np.argmin(score, axis=1)
    fidx = np.arange(F)
    return data_c[fidx, pick], ok[fidx, pick]


# --------------------------------------------------------------------------
# Channel: BPSK + real AWGN.  Eb/N0 over the 384 information bits.
# --------------------------------------------------------------------------
def awgn_llr(cw: np.ndarray, ebn0_db: float, rng: np.random.Generator,
             k_info: int = K_INFO) -> tuple[np.ndarray, float]:
    n = cw.shape[1]
    esn0_lin = 10.0 ** (ebn0_db / 10.0) * k_info / n
    sigma2 = 1.0 / (2.0 * esn0_lin)
    x = 1.0 - 2.0 * np.asarray(cw, dtype=np.float64)
    y = x + math.sqrt(sigma2) * rng.standard_normal(x.shape)
    return 2.0 * y / sigma2, esn0_lin


# --------------------------------------------------------------------------
# PPV normal approximation (analytic benchmark; NOT a simulated curve).
#   R ~= C - sqrt(V/n) Qinv(eps) + log2(n)/(2n)   [bits per channel use]
# --------------------------------------------------------------------------
_LN2 = math.log(2.0)
_GH_X, _GH_W = np.polynomial.hermite.hermgauss(80)  # ASSUMPTION: 80-node GH quadrature


def biawgn_c_v(esn0_lin: float) -> tuple[float, float]:
    """Capacity & dispersion of BPSK-input real AWGN (Gauss-Hermite quadrature)."""
    sig = 1.0 / math.sqrt(2.0 * esn0_lin)
    y = 1.0 + math.sqrt(2.0) * sig * _GH_X
    llr = 2.0 * y / (sig * sig)
    i = 1.0 - np.logaddexp(0.0, -llr) / _LN2
    w = _GH_W / math.sqrt(math.pi)
    C = float(w @ i)
    V = max(float(w @ (i * i)) - C * C, 1e-12)
    return C, V


def ppv_zstat(ebn0_db, k: int = K_INFO, n: int = 512, constrained: bool = True):
    """Normal-approximation Q-argument z(SNR); strictly INCREASING in SNR.

    BLER = Q(z) is strictly decreasing mathematically; in float64 Q(z)
    saturates at exactly 1.0 for z < ~-8.3 and at 0.0 for z > ~26.6, so z is
    the numerically robust strictly-monotone quantity to test."""
    scalar = np.isscalar(ebn0_db)
    eb = np.atleast_1d(np.asarray(ebn0_db, dtype=np.float64))
    rho = 10.0 ** (eb / 10.0) * k / n
    out = np.empty_like(rho)
    for j, r in enumerate(rho):
        if constrained:
            C, V = biawgn_c_v(float(r))
        else:
            # Real AWGN: SNR = Es/(N0/2) = 2*r  (C = 0.5*log2(1+SNR)).
            snr = 2.0 * r
            C = 0.5 * math.log2(1.0 + snr)
            V = 0.5 * (1.0 - (1.0 + snr) ** -2) / _LN2 ** 2
        out[j] = (C + math.log2(n) / (2.0 * n) - k / n) * math.sqrt(n / V)
    return float(out[0]) if scalar else out


def ppv_bler(ebn0_db, k: int = K_INFO, n: int = 512, constrained: bool = True):
    """Normal-approximation BLER = Q(z(SNR)).  Non-increasing everywhere,
    strictly decreasing wherever the value is representable in (0, 1)."""
    scalar = np.isscalar(ebn0_db)
    z = np.atleast_1d(ppv_zstat(ebn0_db, k, n, constrained))
    out = np.array([0.5 * math.erfc(float(v) / math.sqrt(2.0)) for v in z])
    return float(out[0]) if scalar else out


def ppv_required_ebn0(k: int, n: int, target_bler: float,
                      constrained: bool = True) -> float:
    lo, hi = -10.0, 20.0
    for _ in range(80):
        mid = 0.5 * (lo + hi)
        if ppv_bler(mid, k, n, constrained) > target_bler:
            lo = mid
        else:
            hi = mid
    return 0.5 * (lo + hi)


# --------------------------------------------------------------------------
# Study driver
# --------------------------------------------------------------------------
@dataclass
class StudyConfig:
    codes: tuple = ("k7", "polar")
    rates: tuple = ("r34", "r23")
    ebn0: tuple = (1.0, 1.5, 2.0, 2.5, 3.0, 3.5, 4.0, 4.5, 5.0)
    frames: int = 1000
    seed: int = 20261222
    scl_list: int = 8
    polar_decoder: str = "scl"
    construction: str = "ga"
    design_ebn0: float = 2.0        # ASSUMPTION: polar construction design Eb/N0
    target_bler: float = 1e-2
    batch: int = 256


def run_study(cfg: StudyConfig) -> dict:
    params, prov = load_repo_params()
    assert int(params["dl_required_bits_total"]) == K_INFO
    assert int(params["tail_bits"]) == K_INFO - K_PAYLOAD

    plans = {r: k7_rate_plan(r) for r in ("r12", "r23", "r34")}
    assert plans["r12"][0].size == 768 and plans["r12"][1].size == 0
    assert plans["r34"][0].size == 512 and plans["r34"][1].size == 0
    assert plans["r23"][0].size == 576 and plans["r23"][1].size == 64

    design_esn0_lin = 10.0 ** (cfg.design_ebn0 / 10.0) * K_INFO / POLAR_MOTHER
    frozen = polar_frozen_set(K_INFO, POLAR_MOTHER, cfg.construction, design_esn0_lin)
    info_idx = np.flatnonzero(~frozen)
    assert info_idx.size == K_INFO

    rng = np.random.default_rng(cfg.seed)
    rows = []
    t0 = time.perf_counter()
    for rate in cfg.rates:                       # fixed iteration order => determinism
        for code in cfg.codes:
            for eb in cfg.ebn0:
                bit_err = blk_err = undet = done = 0
                while done < cfg.frames:
                    b = min(cfg.batch, cfg.frames - done)
                    data = rng.integers(0, 2, size=(b, K_PAYLOAD), dtype=np.uint8)
                    if code == "k7":
                        cw, _ = k7_encode_frame(data, rate)
                        llr, esn0 = awgn_llr(cw, eb, rng)
                        hat = viterbi_decode(k7_depuncture(llr, rate))
                        data_hat = hat[:, :K_PAYLOAD]
                        crc_ok = np.zeros(b, dtype=bool)
                    else:
                        x = polar_encode(data, info_idx)
                        cw, rep = polar_rate_match(x, rate)
                        llr, esn0 = awgn_llr(cw, eb, rng)
                        data_hat, crc_ok = polar_decode_payload(
                            polar_llr_combine(llr, rep), frozen, info_idx,
                            cfg.polar_decoder, cfg.scl_list)
                    err = np.any(data_hat != data, axis=1)
                    bit_err += int(np.count_nonzero(data_hat != data))
                    blk_err += int(np.count_nonzero(err))
                    undet += int(np.count_nonzero(err & ~crc_ok)) if code == "polar" \
                        else int(np.count_nonzero(err))
                    done += b
                rows.append({
                    "code": code, "rate": rate,
                    "ebn0_db": float(eb),
                    "esn0_db": float(eb + 10.0 * math.log10(K_INFO / RATE_N[rate])),
                    "k_info": K_INFO, "n_ch": RATE_N[rate], "frames": cfg.frames,
                    "bit_errors": bit_err, "block_errors": blk_err,
                    "ber": bit_err / (cfg.frames * K_PAYLOAD),
                    "bler": blk_err / cfg.frames,
                    "undetected_blocks": undet,
                    "ppv_biawgn_bler": ppv_bler(eb, K_INFO, RATE_N[rate], True),
                    "ppv_awgn_bler": ppv_bler(eb, K_INFO, RATE_N[rate], False),
                })
    meta = {
        "params": params, "provenance": prov, "config": cfg,
        "plans": plans, "frozen_count": int(np.count_nonzero(frozen)),
        "wall_s": time.perf_counter() - t0,
    }
    return {"rows": rows, "meta": meta}


def threshold_ebn0(rows: list, target: float):
    """Log-linear interpolation of the Eb/N0 where BLER crosses target.

    Zero-error points are floored at 0.5/frames for interpolation only.
    # ASSUMPTION: log-BLER linear-in-dB interpolation between grid points.
    Returns float, or None if the sweep does not bracket the target."""
    pts = sorted(rows, key=lambda r: r["ebn0_db"])
    if not pts:
        return None
    eb = [p["ebn0_db"] for p in pts]
    bl = [max(p["bler"], 0.5 / p["frames"]) for p in pts]
    if bl[0] < target:
        return None
    if bl[-1] > target:
        return None
    for i in range(len(pts) - 1):
        if bl[i] >= target >= bl[i + 1]:
            if bl[i] == bl[i + 1]:
                return eb[i]
            f = ((math.log(target) - math.log(bl[i]))
                 / (math.log(bl[i + 1]) - math.log(bl[i])))
            return eb[i] + f * (eb[i + 1] - eb[i])
    return None


# --------------------------------------------------------------------------
# Hardware feasibility (ANALYTIC estimates only -- nothing synthesized here).
# --------------------------------------------------------------------------
def hw_table(dec_budget_us: float) -> list:
    """# ASSUMPTION: all rows are analytic micro-architecture class estimates.

    Cycles assume: K7 radix-2 ACS, 384 trellis steps + 384 traceback steps;
    polar semi-parallel line architecture with P=64 PEs, ~2(N-1)=1022 node
    slots per pass, SCL multiplies LLR traffic by L and adds a 2L->L sorter
    per information leaf (384 leaves); lazy-copy path management assumed.
    BRAM18 counts assume 6-bit LLR fixed point.  No DSP needed (add/compare/
    select only).  Latency = cycles / clock; verdict vs dec_fast budget.
    """
    entries = [
        ("K7 Viterbi, serial 1-ACS lane", 24960, 26000, "0.3-0.6k", 2, 0,
         "64 ACS/state-step serialized; obviously too slow"),
        ("K7 Viterbi, 64-state parallel ACS", 800, 1200, "1.5-3k", 2, 0,
         "1 trellis step/cycle + bit-serial traceback; survivor 384x64b=24.6kb"),
        ("Polar SC, semi-parallel P=64", 1300, 2200, "2-4k", 4, 0,
         "line/tree schedule over 1022 f/g node slots"),
        ("Polar SCL4 + CRC6, P=64", 2600, 6000, "3.5-6k", 8, 0,
         "L=4 LLR banks + 8->4 sorter per info leaf"),
        ("Polar SCL8 + CRC6, P=64", 4500, 10000, "5-9k", 16, 0,
         "L=8 LLR banks + 16->8 sorter; lazy copy assumed"),
        ("QC-LDPC (512,384) min-sum, 10 it (NOT SIMULATED)", 2000, 5000,
         "3-6k", 10, 0, "z=32, base 4x16, P=32 edge lanes; analytic only"),
    ]
    out = []
    for name, clo, chi, lut, bram, dsp, note in entries:
        row = {"name": name, "cycles": (clo, chi), "lut": lut,
               "bram18": bram, "dsp": dsp, "note": note, "clocks": {}}
        for clk in (100e6, 200e6):
            us_lo, us_hi = clo / clk * 1e6, chi / clk * 1e6
            verdict = ("PASS" if us_hi <= dec_budget_us else
                       "MARGINAL" if us_lo <= dec_budget_us else "FAIL")
            row["clocks"][int(clk // 1e6)] = (us_lo, us_hi, verdict)
        out.append(row)
    return out


# --------------------------------------------------------------------------
# CLI
# --------------------------------------------------------------------------
def _fmt(x, nd=4):
    return f"{x:.{nd}g}"


def main(argv=None) -> int:
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("--code", choices=("k7", "polar", "both"), default="both")
    p.add_argument("--rate", choices=("r34", "r23", "both"), default="both")
    p.add_argument("--ebn0-min", type=float, default=1.0)
    p.add_argument("--ebn0-max", type=float, default=5.0)
    p.add_argument("--ebn0-step", type=float, default=0.5)
    p.add_argument("--frames", type=int, default=1000)
    p.add_argument("--seed", type=int, default=20261222)
    p.add_argument("--out-csv", type=str, default=None)
    p.add_argument("--quick", action="store_true",
                   help="smoke test: 32 frames at Eb/N0 = {2,3} dB (<10 s)")
    p.add_argument("--scl-list", type=int, default=8)
    p.add_argument("--polar-decoder", choices=("sc", "scl"), default="scl")
    p.add_argument("--construction", choices=("ga", "bec"), default="ga")
    p.add_argument("--design-ebn0", type=float, default=2.0)
    p.add_argument("--target-bler", type=float, default=1e-2)
    a = p.parse_args(argv)

    codes = ("k7", "polar") if a.code == "both" else (a.code,)
    rates = ("r34", "r23") if a.rate == "both" else (a.rate,)
    if a.quick:
        grid, frames = (2.0, 3.0), min(a.frames, 32)
        print("[quick] overriding sweep: frames=32, Eb/N0 in {2.0, 3.0} dB")
    else:
        npts = int(round((a.ebn0_max - a.ebn0_min) / a.ebn0_step)) + 1
        grid = tuple(round(a.ebn0_min + i * a.ebn0_step, 6) for i in range(npts))
        frames = a.frames
    cfg = StudyConfig(codes=codes, rates=rates, ebn0=grid, frames=frames,
                      seed=a.seed, scl_list=a.scl_list,
                      polar_decoder=a.polar_decoder, construction=a.construction,
                      design_ebn0=a.design_ebn0, target_bler=a.target_bler)
    res = run_study(cfg)
    rows, meta = res["rows"], res["meta"]
    params = meta["params"]
    budget_us = params["dec_fast_ms"] * 1e3

    print("\n== WMAS short-block FEC study (AWGN, BPSK-mapped coded bits) ==")
    print(f"K_info={K_INFO} (378 payload + 6 overhead), payload=378 b, "
          f"seed={a.seed}, frames/point={frames}, "
          f"polar={cfg.polar_decoder}(L={cfg.scl_list}) construction={cfg.construction} "
          f"@ design Eb/N0={cfg.design_ebn0} dB")
    print("Exact lengths: K7 mother 768; r34 -> 512 (punct 3/4); "
          "r23 -> 576 (punct 2/3) + 64 rep = 640. "
          "Polar mother 512; r23 -> 512 + 128 rep = 640.")
    print("Param provenance:",
          "; ".join(f"{k}={_fmt(v)} [{meta['provenance'][k]}]"
                    for k, v in params.items()
                    if k in ("dl_required_bits_total", "dec_fast_ms",
                             "dl_awgn_coding_gain_r23_db")))

    hdr = (f"{'code':6s} {'rate':4s} {'Eb/N0':>6s} {'Es/N0':>6s} {'BLER':>10s} "
           f"{'BER':>10s} {'blkerr':>7s} {'undet':>6s} {'PPV-BI':>10s} {'PPV-AWGN':>10s}")
    print("\n" + hdr)
    for r in rows:
        print(f"{r['code']:6s} {r['rate']:4s} {r['ebn0_db']:6.2f} {r['esn0_db']:6.2f} "
              f"{r['bler']:10.3e} {r['ber']:10.3e} {r['block_errors']:7d} "
              f"{r['undetected_blocks']:6d} {r['ppv_biawgn_bler']:10.3e} "
              f"{r['ppv_awgn_bler']:10.3e}")

    print(f"\n== Threshold summary @ BLER={cfg.target_bler:g} "
          "(sim = log-linear interpolation; PPV = analytic normal approximation) ==")
    thr = {}
    for rate in rates:
        n = RATE_N[rate]
        ppv_bi = ppv_required_ebn0(K_INFO, n, cfg.target_bler, True)
        ppv_aw = ppv_required_ebn0(K_INFO, n, cfg.target_bler, False)
        print(f"[{rate}] N={n}: PPV BI-AWGN Eb/N0={ppv_bi:.2f} dB "
              f"(Es/N0={ppv_bi + 10 * math.log10(K_INFO / n):.2f} dB); "
              f"PPV unconstrained AWGN Eb/N0={ppv_aw:.2f} dB")
        for code in codes:
            sel = [r for r in rows if r["code"] == code and r["rate"] == rate]
            t = threshold_ebn0(sel, cfg.target_bler)
            thr[(code, rate)] = t
            if t is None:
                print(f"  {code:6s}: target not bracketed by sweep "
                      f"(min BLER={min(r['bler'] for r in sel):.3e}) -- no threshold claim")
            else:
                print(f"  {code:6s}: Eb/N0={t:.2f} dB "
                      f"(Es/N0={t + 10 * math.log10(K_INFO / n):.2f} dB), "
                      f"gap to PPV-BI = {t - ppv_bi:+.2f} dB")
    for rate in rates:
        if thr.get(("k7", rate)) is not None and thr.get(("polar", rate)) is not None:
            d = thr[("k7", rate)] - thr[("polar", rate)]
            print(f"  [{rate}] polar gain over K7 = {d:+.2f} dB "
                  f"(backlog Area-2 estimate: ~1.5-2 dB)")
    if thr.get(("k7", "r34")) is not None and thr.get(("k7", "r23")) is not None:
        d = thr[("k7", "r34")] - thr[("k7", "r23")]
        print(f"  K7 r23-vs-r34 measured gain = {d:+.2f} dB "
              f"(spec dl_awgn_coding_gain_r23_db = "
              f"{params['dl_awgn_coding_gain_r23_db']:.1f} dB; note the 64-bit "
              f"repetition here is NOT the live SR-2 known-pad mapping)")

    print(f"\n== Decoder feasibility vs dec_fast = {budget_us:.0f} us "
          f"(m2_decode_max_us={params['m2_decode_max_us']:.0f}) ==")
    print("# ASSUMPTION: analytic cycle/footprint classes below; NOT synthesized.")
    print(f"{'decoder':46s} {'cycles':>12s} {'@100MHz us':>14s} {'@200MHz us':>14s} "
          f"{'LUT':>7s} {'BRAM18':>6s} {'DSP':>3s}  verdict(100/200)")
    for row in hw_table(budget_us):
        c = row["clocks"]
        print(f"{row['name']:46s} {row['cycles'][0]:6d}-{row['cycles'][1]:<6d} "
              f"{c[100][0]:6.1f}-{c[100][1]:<6.1f} {c[200][0]:6.1f}-{c[200][1]:<6.1f} "
              f"{row['lut']:>7s} {row['bram18']:6d} {row['dsp']:3d}  "
              f"{c[100][2]}/{c[200][2]}")
    print("XC7Z020 budget: 53.2k LUT / 280 BRAM18 / 220 DSP48E1 -> all rows fit;")
    print("Artix-7 35T: 20.8k LUT / 100 BRAM18 -> SCL8 ~9k LUT is ~43% of the die,")
    print("tight once the rest of the PHY is placed.  # ASSUMPTION: device totals.")

    print("\nLink-budget context (read-only): dl_req_esn0_deff5_db="
          f"{params['dl_req_esn0_deff5_db']:.1f} dB, deff6="
          f"{params['dl_req_esn0_deff6_db']:.1f} dB, DFT SINR ceiling="
          f"{params['dl_sinr_dft_ceiling_db']:.1f} dB.  AWGN coding-gain deltas map")
    print("~1:1 onto required Es/N0 at fixed BLER; fading/diversity interaction is")
    print("Task 1 scope and is NOT claimed here.")

    if a.out_csv:
        with open(a.out_csv, "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
            w.writeheader()
            w.writerows(rows)
        print(f"\nCSV written: {a.out_csv}")
    print(f"\nWall time: {meta['wall_s']:.2f} s.  Monte Carlo caveat: at BLER=1e-2 "
          f"with {frames} frames, ~{max(1, int(frames * cfg.target_bler))} block "
          f"errors/point -> ~1/sqrt(errors) relative stderr.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
