#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""WMAS Area-1 RF front-end linearity / blocker / IMD3 desense + D6 PA ACLR budget model.

Task 12 (eco/BACKLOG.adoc Area 1 + Area 3; M3-RF-1 / D6 bench-planning tool).

What it computes
----------------
1. Exact Friis NF cascade, power-sum cascade IIP3 (coherent worst case reported
   alongside), per-stage input P1dB (explicit or IIP3 - 9.6 dB default), thermal
   floors over the DL occupied BW and the UL per-mic BW, and 2-tone SFDR.
2. Blocker scenarios: equal-power 2-tone IMD3 (3:1 slope) with optional front-end
   filter attenuation, in-band nearby-mic compression via FSPL (1/2/5 m),
   out-of-band DTT/LTE-class blockers, ACS + reciprocal mixing at +/-8/16/24 MHz,
   and the co-located 2.4 GHz control mesh with a 20..60 dB isolation sweep.
3. Effective-SINR coupling reproducing params/reconciliation.yaml LINK-05
   (30.2 dB at the -33 dB SR-1 NMSE gate) and LINK-12 (33.3 dB with the -51.5 dB
   DFT CP-windowed smoother) EXACTLY at zero blockers, then extending
       1/SINR = 1/SNR_thermal + EVM^2 + NMSE_est + 1/SIR_IMD3 + 1/SIR_ACS.
4. D6 PA ACLR / OBO budget and IMDA TS SRD Issue 1 Rev 3 sub-band ERP checker
   (27a 470-534 MHz <= 50 mW ERP; 534-614 MHz <= 10 mW ERP;
    27d 614-698 MHz <= 50 mW ERP / +19.15 dBm EIRP).

Data policy
-----------
* System numbers are read LIVE from params/{link_budget,system_requirements,
  phy_numerology,verif_gates}.yaml via a stdlib-only mini YAML reader (no pyyaml,
  no scipy). Missing required keys are a HARD error, never a silent substitution;
  `fallback_count` is printed and embedded in the JSON (0 on a healthy checkout).
* Every RF component value NOT in params/ is a placeholder for M3-RF-1 bench
  calibration, tagged `# ASSUMPTION:` at its definition and listed in the JSON
  `assumptions` array. No datasheet or measured value is claimed anywhere.
* Depends only on `main`; no unmerged PR branch (#33-#44) is referenced.
  Python stdlib only (numpy is permitted by the task but not needed).

Equations (powers dBm, gains/losses dB, linear ratios lowercase)
---------------------------------------------------------------
Friis:   F = F1 + (F2-1)/g1 + (F3-1)/(g1*g2) + ...                     [1]
IIP3:    1/iip3_in = sum_k g_before_k / iip3_k        (mW, power sum)  [2]
         coherent worst case: 1/iip3 = (sum_k sqrt(g_before_k/iip3_k))^2
P1dB:    p1db_in,k = p1db_k - G_before_k(dB); cascade = min_k          [3]
         (first stage to compress; standard approximation)
IMD3:    P_IMD3 = 3*(P_b - A_filt) - 2*IIP3_cascade                    [4]
         Input-referred. A_filt is blocker-only attenuation ahead of the
         dominant nonlinearity. Exact when pre-filter in-band loss ~ 0;
         otherwise the antenna-referral error is bounded by that loss
         (documented approximation; effective IIP3 shifts by 1.5*A_filt).
Desense: D = 10*log10(1 + sum_i 10^((P_i - N)/10))                     [5]
Cap:     P_cap = N + 10*log10(10^(D/10) - 1)                           [6]
Max 2-tone blocker (per tone): P_b,max = (P_cap + 2*IIP3)/3 + A_filt   [7]
SFDR:    (2/3)*(IIP3 - N), MDS = thermal floor in the stated BW
FSPL:    32.44 + 20*log10(f_MHz) + 20*log10(d_km)   (ITU-R P.525 form)
SINR:    1/sinr = 10^(-SNR/10) + 10^(EVM_dB/10) + 10^(NMSE_dB/10)
                  + 10^(-SIR_IMD3/10) + 10^(-SIR_ACS/10)               [8]
         EVM/NMSE floors enter as power-ratio dB exactly as LINK-05/LINK-12.
ACLR:    ACLR_dBc ~= 2*(OIP3 - P_avg_out) + K_OFDM                     [9]
         Two-tone IMD3 -> OFDM ACLR proxy; K_OFDM is an ASSUMPTION to be
         replaced by the D6 / ETSI EN 300 422-1 bench measurement.

Exit codes: 0 = report written; 1 = gate violations AND --fail-on-violation;
            2 = parameter/usage error (including any missing YAML key).
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import os
import re
import sys

TOOL_VERSION = "1.0.0"
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

# ---------------------------------------------------------------------------
# Physical constants and documented conventions
# ---------------------------------------------------------------------------
BOLTZMANN_J_PER_K = 1.380649e-23           # SI exact (2019 redefinition)
# ASSUMPTION: T0 = 290 K IEEE noise-figure reference temperature (convention,
# not a component value). kT0 = -173.975 dBm/Hz; the repo floors (-99.5 dBm @
# 6.90 MHz, -108.2 dBm @ 0.9375 MHz, NF = 6.1 dB) reproduce within 0.05 dB.
T0_K = 290.0
KT_DBM_HZ = 10.0 * math.log10(BOLTZMANN_J_PER_K * T0_K * 1e3)

# NF = 6.1 dB is documented in params/link_budget.yaml comments (B §11.2
# "6.90 MHz, NF=6.1 dB" / "0.9375 MHz, NF=6.1 dB") but is not a machine-readable
# key; the tool re-derives it from BOTH repo noise floors and checks agreement
# within 0.06 dB (0.1 dB reporting grid, LINK-04-style tolerance).
NF_REPO_DOC_DB = 6.1

# ASSUMPTION: FSPL reference frequency 650 MHz, from the link_budget.yaml
# comment "FSPL at 650 MHz, 50 m" (dl_fspl_50m_db = 62.7); verified below.
FSPL_REF_FREQ_MHZ = 650.0
FSPL_CONST_DB = 32.44                      # ITU-R P.525 MHz/km engineering form

# ASSUMPTION: default input P1dB = IIP3 - 9.6 dB (task-specified rule of thumb;
# explicit per-stage p1db_dbm overrides; calibrate at M3-RF-1).
P1DB_FROM_IIP3_DB = 9.6
# ASSUMPTION: passive stages (switch/SAW/attenuator) modeled linear with
# IIP3 = +50 dBm unless the profile states otherwise.
PASSIVE_IIP3_PLACEHOLDER_DBM = 50.0
# ASSUMPTION: AGC target headroom 2.0 dB below cascade input P1dB.
AGC_HEADROOM_DB = 2.0
# ASSUMPTION: digital channel-filter ACS 40 dB (AD936x FIR + baseband channel
# filter placeholder); M3-RF-1 must measure the real combined ACS.
DIGITAL_ACS_DB = 40.0
# ASSUMPTION: AD936x-class LO phase noise placeholders (dBc/Hz) at far offsets;
# replace with M3-CLK-1 / M3-RF-1 measurements (RK-8 Option B jitter cleaner).
LO_PN_DBCHZ = {8.0: -125.0, 16.0: -132.0, 24.0: -138.0}
# ASSUMPTION: LO far-out phase-noise floor at >= 1 GHz offset (2.4 GHz mesh
# reciprocal mixing), -150 dBc/Hz placeholder.
LO_PN_FAR_DBCHZ = -150.0
# ASSUMPTION: co-located 2.4 GHz mesh TX out-of-band noise density at UHF
# (614-698 MHz) = -130 dBm/Hz at the mesh antenna port. Placeholder; must be
# measured on the actual mesh radio at M3-RF-1 (drives the isolation budget).
MESH_TX_OOB_NOISE_DBM_HZ = -130.0
# ASSUMPTION: nearby asynchronous in-band mic has no body loss at 1/2/5 m
# (clear LOS near-field case); FSPL far-field form used down to 1 m.
MIC_DISTANCES_M = (1.0, 2.0, 5.0)
# ASSUMPTION: DTT/LTE-class adjacent-blocker levels at the antenna port (dBm).
ACS_BLOCKER_LEVELS_DBM = (-30.0, -20.0, -10.0)
ACS_OFFSETS_MHZ = (8.0, 16.0, 24.0)
# ASSUMPTION: nearby LTE handset: +23 dBm EIRP at 730 MHz, 2 m (B28/n28-class
# uplink placeholder; offset 80 MHz from the 650 MHz reference).
LTE_HANDSET_EIRP_DBM = 23.0
LTE_HANDSET_FREQ_MHZ = 730.0
LTE_HANDSET_DIST_M = 2.0
# ASSUMPTION: equal-power 2-tone blocker sweep levels (dBm per tone at antenna).
TWO_TONE_LEVELS_DBM = (-40.0, -35.0, -30.0, -25.0, -20.0)
# 2.4 GHz mesh isolation sweep 20..60 dB in 5 dB steps (task-specified range).
MESH_ISOLATION_SWEEP_DB = tuple(float(x) for x in range(20, 61, 5))

# --- D6 PA placeholders (all bench-calibrated at D6 / M3-RF-1) --------------
# ASSUMPTION: 1 W-class UHF PA output P1dB = +30 dBm placeholder.
PA_OP1DB_DBM = 30.0
# ASSUMPTION: PA OIP3 = OP1dB + 9.6 dB (same rule-of-thumb as RX default).
PA_OIP3_DBM = PA_OP1DB_DBM + P1DB_FROM_IIP3_DB
# ASSUMPTION: post-PA filter/duplexer/switch loss 1.5 dB.
POST_PA_LOSS_DB = 1.5
# ASSUMPTION: OFDM PAPR sweep 9..11 dB (task range; 184-SC QPSK/16-QAM signal,
# no CFR assumed). Replace with measured CCDF at 1e-4 for the frozen PHY.
OFDM_PAPR_SWEEP_DB = (9.0, 9.5, 10.0, 10.5, 11.0)
# ASSUMPTION: adjacent-channel ( +/- tv_channel_mhz ) ACLR mask threshold
# 45 dBc PLACEHOLDER pending ETSI EN 300 422-1 / D6 bench measurement.
ACLR_MASK_DBC = 45.0
# ASSUMPTION: two-tone IMD3 -> OFDM ACLR proxy correction K_OFDM = -2 dB
# (placeholder; D6 measurement replaces the proxy entirely).
ACLR_OFDM_OFFSET_DB = -2.0

# IMDA ERP comparison tolerance: repo reports ERP on a 0.1 dB grid
# (uhf_erp_dbm = 17 <-> uhf_erp_mw = 50; reconciliation RF-03 allows < 1 mW).
# 0.05 dB = half the reporting grid keeps 17 dBm PASS and 18 dBm FAIL at 50 mW.
IMDA_DB_TOL = 0.05

NEG_INF = float("-inf")


class ParamError(RuntimeError):
    """Missing/invalid repo parameter (never silently substituted)."""


# ---------------------------------------------------------------------------
# Stdlib-only mini YAML reader for the flat `key: {value: X, ...}` param files
# ---------------------------------------------------------------------------
def _strip_comment(line: str) -> str:
    """Remove a trailing '#' comment while respecting quoted strings."""
    out, quote = [], None
    for ch in line:
        if quote:
            out.append(ch)
            if ch == quote:
                quote = None
        elif ch in ("'", '"'):
            quote = ch
            out.append(ch)
        elif ch == "#":
            break
        else:
            out.append(ch)
    return "".join(out).rstrip()


def _coerce_scalar(tok: str):
    t = tok.strip()
    if t in ("true", "True"):
        return True
    if t in ("false", "False"):
        return False
    if t in ("null", "~", ""):
        return None
    try:
        return int(t)
    except ValueError:
        pass
    try:
        return float(t)
    except ValueError:
        return t


class _FlowParser:
    """Recursive-descent parser for YAML flow mappings/sequences/scalars."""

    def __init__(self, text: str):
        self.s = text
        self.i = 0

    def _ws(self):
        while self.i < len(self.s) and self.s[self.i] in " \t":
            self.i += 1

    def parse_full(self):
        v = self.value()
        self._ws()
        if self.i != len(self.s):
            raise ValueError(f"trailing YAML content: {self.s[self.i:]!r}")
        return v

    def value(self):
        self._ws()
        if self.i >= len(self.s):
            raise ValueError("unexpected end of YAML flow value")
        c = self.s[self.i]
        if c == "{":
            return self.mapping()
        if c == "[":
            return self.sequence()
        if c in ("'", '"'):
            return self.quoted()
        return self.bare()

    def quoted(self):
        q = self.s[self.i]
        self.i += 1
        buf = []
        while self.i < len(self.s):
            c = self.s[self.i]
            if q == '"' and c == "\\" and self.i + 1 < len(self.s):
                buf.append(self.s[self.i + 1])
                self.i += 2
                continue
            if c == q:
                self.i += 1
                return "".join(buf)
            buf.append(c)
            self.i += 1
        raise ValueError("unterminated YAML quoted string")

    def bare(self):
        start = self.i
        while self.i < len(self.s) and self.s[self.i] not in ",}]":
            self.i += 1
        return _coerce_scalar(self.s[start:self.i])

    def mapping(self):
        self.i += 1  # '{'
        d = {}
        while True:
            self._ws()
            if self.i < len(self.s) and self.s[self.i] == "}":
                self.i += 1
                return d
            if self.s[self.i] in ("'", '"'):
                key = self.quoted()
            else:
                start = self.i
                while self.i < len(self.s) and self.s[self.i] != ":":
                    self.i += 1
                key = self.s[start:self.i].strip()
            self._ws()
            if self.i >= len(self.s) or self.s[self.i] != ":":
                raise ValueError(f"expected ':' after flow key {key!r}")
            self.i += 1
            d[key] = self.value()
            self._ws()
            if self.i < len(self.s) and self.s[self.i] == ",":
                self.i += 1
                continue
            if self.i < len(self.s) and self.s[self.i] == "}":
                self.i += 1
                return d
            raise ValueError("expected ',' or '}' in flow mapping")

    def sequence(self):
        self.i += 1  # '['
        out = []
        while True:
            self._ws()
            if self.i < len(self.s) and self.s[self.i] == "]":
                self.i += 1
                return out
            out.append(self.value())
            self._ws()
            if self.i < len(self.s) and self.s[self.i] == ",":
                self.i += 1
                continue
            if self.i < len(self.s) and self.s[self.i] == "]":
                self.i += 1
                return out
            raise ValueError("expected ',' or ']' in flow sequence")


def parse_yaml_flat(path: str) -> dict:
    """Parse a flat `key: {value: X, unit: ..., spec: "..."}` params YAML file.

    Supports flow dicts, flow lists, quoted strings, ints/floats (incl. 1.0e-7),
    booleans and comments. Block-style YAML is rejected loudly (the four param
    files consumed here are flat by repo convention).
    """
    entries = {}
    with open(path, encoding="utf-8") as fh:
        for lineno, raw in enumerate(fh, 1):
            line = _strip_comment(raw)
            if not line.strip() or line.strip() in ("---", "..."):
                continue
            m = re.match(r"^([A-Za-z_][A-Za-z0-9_]*):\s*(.*)$", line)
            if not m or not m.group(2).strip():
                raise ParamError(f"{os.path.basename(path)}:{lineno}: unsupported "
                                 f"YAML line (flat flow style required): {raw.rstrip()!r}")
            key, rest = m.group(1), m.group(2)
            if key in entries:
                raise ParamError(f"{os.path.basename(path)}:{lineno}: duplicate key {key!r}")
            entries[key] = _FlowParser(rest).parse_full()
    return entries


REQUIRED_KEYS = {
    "link_budget.yaml": (
        "dl_noise_floor_dbm", "ul_noise_floor_dbm",
        "dl_rx_port_nominal_dbm", "ul_rx_port_dbm",
        "dl_snr_nominal_db", "ul_snr_db",
        "dl_evm_floor_db", "dl_nmse_gate_db", "dl_est_nmse_200ns_k0_db",
        "dl_sinr_sr1_gate_db", "dl_sinr_dft_ceiling_db",
        "dl_req_esn0_deff5_db", "dl_req_esn0_deff6_db",
        "dl_fspl_50m_db", "dl_body_loss_db",
        "dl_rx_div_gain_db", "ul_rx_div_gain_db",
        "ul_erp_dbm", "ul_eirp_dbm",
        "dl_sinr_margin_sr1_deff5_db", "dl_sinr_margin_dft_deff5_db",
    ),
    "system_requirements.yaml": (
        "uhf_erp_dbm", "uhf_erp_mw", "uhf_eirp_dbm", "dipole_gain_dbi",
        "uhf_low_mhz", "uhf_high_mhz",
        "imda_27a_low_mhz", "imda_27a_high_mhz",
        "imda_mid_low_mhz", "imda_mid_high_mhz", "imda_mid_erp_mw",
        "ctrl_band_ghz", "ctrl_24ghz_eirp_dbm",
    ),
    "phy_numerology.yaml": (
        "occupied_bw_mhz", "tv_channel_mhz", "scs", "active_sc_dl",
        "ul_occupied_bw_mhz", "ul_slots_per_mic", "ul_slot_data_sc",
    ),
    "verif_gates.yaml": (
        "m3_desense_max_db",
    ),
}


def load_repo_params(repo_root: str = ROOT):
    """Return (values, provenance, fallback_count). Raises ParamError on ANY
    missing required key -- zero silent YAML fallbacks."""
    docs, missing = {}, []
    for fn in REQUIRED_KEYS:
        path = os.path.join(repo_root, "params", fn)
        if not os.path.isfile(path):
            raise ParamError(f"missing params file: {path}")
        docs[fn] = parse_yaml_flat(path)
    values, provenance = {}, {}
    for fn, keys in REQUIRED_KEYS.items():
        for key in keys:
            entry = docs[fn].get(key)
            if not isinstance(entry, dict) or "value" not in entry:
                missing.append(f"{fn}:{key}")
                continue
            v = entry["value"]
            if isinstance(v, bool) or not isinstance(v, (int, float)):
                missing.append(f"{fn}:{key} (non-numeric value {v!r})")
                continue
            if key in values:
                raise ParamError(f"duplicate required key {key!r}")
            values[key] = float(v)
            provenance[key] = {"value": float(v), "file": fn,
                               "unit": entry.get("unit", ""),
                               "spec": entry.get("spec", "")}
    fallback_count = len(missing)
    if missing:
        raise ParamError(f"fallback_count={fallback_count}; required keys missing "
                         f"or invalid (no silent fallback): {', '.join(missing)}")
    return values, provenance, fallback_count


# ---------------------------------------------------------------------------
# Small dB / linear helpers
# ---------------------------------------------------------------------------
def db_to_lin(db: float) -> float:
    return 10.0 ** (db / 10.0)


def lin_to_db(lin: float) -> float:
    return 10.0 * math.log10(lin)


def linsum_dbm(powers_dbm) -> float:
    """Incoherent (power) sum of dBm values; empty -> -inf."""
    terms = [db_to_lin(p) for p in powers_dbm if p is not None and p != NEG_INF]
    if not terms:
        return NEG_INF
    return lin_to_db(sum(terms))


def thermal_floor_dbm(nf_db: float, bw_hz: float) -> float:
    return KT_DBM_HZ + 10.0 * math.log10(bw_hz) + nf_db


def fspl_db(freq_mhz: float, dist_m: float) -> float:
    """Free-space path loss, ITU-R P.525 engineering form (MHz, km)."""
    return FSPL_CONST_DB + 20.0 * math.log10(freq_mhz) + 20.0 * math.log10(dist_m / 1000.0)


# ---------------------------------------------------------------------------
# Cascade math (Friis NF, IIP3 power sum, P1dB min-rule)
# ---------------------------------------------------------------------------
def friis_nf_db(stages) -> float:
    """Friis cascade noise figure [1]. Stages: normalized dicts with
    gain_db / nf_db (passive loss L: nf_db = -gain_db = L)."""
    f_total = 0.0
    g_before = 1.0
    for k, st in enumerate(stages):
        f_k = db_to_lin(st["nf_db"])
        f_total += f_k if k == 0 else (f_k - 1.0) / g_before
        g_before *= db_to_lin(st["gain_db"])
    return lin_to_db(f_total)


def cascade_gain_db(stages) -> float:
    return sum(st["gain_db"] for st in stages)


def cascade_iip3_dbm(stages, coherent: bool = False) -> float:
    """Input-referred cascade IIP3 [2]. Power sum (nominal) or coherent
    voltage-sum worst case. iip3_k in mW at stage-k input."""
    g_before = 1.0
    acc = 0.0
    for st in stages:
        term = g_before / db_to_lin(st["iip3_dbm"])
        acc += math.sqrt(term) if coherent else term
        g_before *= db_to_lin(st["gain_db"])
    inv = acc * acc if coherent else acc
    return -lin_to_db(inv)


def cascade_p1db_dbm(stages):
    """Cascade input P1dB [3]: min over stages of (p1db_k - G_before_k).
    Returns (p1db_in_dbm, limiting_stage_name)."""
    g_before_db = 0.0
    best, limiter = None, None
    for st in stages:
        p_in = st["p1db_dbm"] - g_before_db
        if best is None or p_in < best:
            best, limiter = p_in, st["name"]
        g_before_db += st["gain_db"]
    return best, limiter


def cascade_metrics(stages, bw_dl_hz: float, bw_ul_hz: float) -> dict:
    nf = friis_nf_db(stages)
    iip3 = cascade_iip3_dbm(stages)
    iip3_coh = cascade_iip3_dbm(stages, coherent=True)
    p1db, limiter = cascade_p1db_dbm(stages)
    n_dl = thermal_floor_dbm(nf, bw_dl_hz)
    n_ul = thermal_floor_dbm(nf, bw_ul_hz)
    return {
        "gain_db": cascade_gain_db(stages),
        "nf_db": nf,
        "iip3_dbm": iip3,
        "iip3_coherent_worst_dbm": iip3_coh,
        "p1db_in_dbm": p1db,
        "p1db_limiter_stage": limiter,
        "noise_floor_dl_dbm": n_dl,
        "noise_floor_ul_dbm": n_ul,
        "sfdr_dl_db": (2.0 / 3.0) * (iip3 - n_dl),
        "nf_budget_gate": "PASS" if nf <= NF_REPO_DOC_DB + 1e-9 else "FAIL",
        "nf_margin_db": NF_REPO_DOC_DB - nf,
    }


# ---------------------------------------------------------------------------
# IMD3 / desense math
# ---------------------------------------------------------------------------
def imd3_dbm(p_blocker_dbm: float, iip3_dbm_value: float, a_filt_db: float = 0.0) -> float:
    """Input-referred 2-tone IMD3 product power [4] (equal-power tones)."""
    return 3.0 * (p_blocker_dbm - a_filt_db) - 2.0 * iip3_dbm_value


def noise_rise_db(n_floor_dbm: float, interferers_dbm) -> float:
    """Noise-floor rise [5] from incoherent in-channel interferers."""
    return lin_to_db(1.0 + sum(db_to_lin(p - n_floor_dbm)
                               for p in interferers_dbm
                               if p is not None and p != NEG_INF))


def interferer_cap_dbm(n_floor_dbm: float, rise_limit_db: float) -> float:
    """Max total in-channel interferer power for a given rise limit [6]."""
    if rise_limit_db <= 0.0:
        raise ValueError("desense limit must be > 0 dB")
    return n_floor_dbm + lin_to_db(db_to_lin(rise_limit_db) - 1.0)


def max_blocker_dbm(n_floor_dbm: float, iip3_dbm_value: float,
                    rise_limit_db: float, a_filt_db: float = 0.0) -> float:
    """Max equal-power per-tone blocker for the rise limit [7]; exact inverse
    of imd3_dbm + noise_rise_db (single IMD3 product)."""
    cap = interferer_cap_dbm(n_floor_dbm, rise_limit_db)
    return (cap + 2.0 * iip3_dbm_value) / 3.0 + a_filt_db


# ---------------------------------------------------------------------------
# Effective SINR (LINK-05 / LINK-12 parity + blocker extension)
# ---------------------------------------------------------------------------
def effective_sinr_db(snr_db: float, evm_db: float, nmse_db: float,
                      sir_imd3_db=None, sir_acs_db=None) -> float:
    """1/sinr = 10^(-SNR/10) + 10^(EVM/10) + 10^(NMSE/10)
               + 10^(-SIR_IMD3/10) + 10^(-SIR_ACS/10)   [8].
    With sir_* = None this is EXACTLY the LINK-05 / LINK-12 expression."""
    inv = db_to_lin(-snr_db) + db_to_lin(evm_db) + db_to_lin(nmse_db)
    if sir_imd3_db is not None and sir_imd3_db != NEG_INF:
        inv += db_to_lin(-sir_imd3_db)
    if sir_acs_db is not None and sir_acs_db != NEG_INF:
        inv += db_to_lin(-sir_acs_db)
    return -lin_to_db(inv)


def sinr_parity(p: dict) -> dict:
    """Reproduce reconciliation LINK-05 / LINK-12 exactly (round to 0.1 dB,
    identical to the repo expressions)."""
    sr1_raw = effective_sinr_db(p["dl_snr_nominal_db"], p["dl_evm_floor_db"],
                                p["dl_nmse_gate_db"])
    dft_raw = effective_sinr_db(p["dl_snr_nominal_db"], p["dl_evm_floor_db"],
                                p["dl_est_nmse_200ns_k0_db"])
    sr1, dft = round(sr1_raw, 1), round(dft_raw, 1)
    return {
        "LINK-05": {"raw_db": sr1_raw, "rounded_db": sr1,
                    "expect_db": p["dl_sinr_sr1_gate_db"],
                    "result": "PASS" if sr1 == p["dl_sinr_sr1_gate_db"] else "FAIL"},
        "LINK-12": {"raw_db": dft_raw, "rounded_db": dft,
                    "expect_db": p["dl_sinr_dft_ceiling_db"],
                    "result": "PASS" if dft == p["dl_sinr_dft_ceiling_db"] else "FAIL"},
    }


# ---------------------------------------------------------------------------
# Profiles (schema + 3 ASSUMPTION placeholder chains for M3-RF-1 planning)
# ---------------------------------------------------------------------------
def builtin_profiles() -> dict:
    """Three placeholder front-end chains. EVERY component value below is a
    # ASSUMPTION: placeholder for M3-RF-1 bench calibration -- NOT a datasheet
    or measured AD9361/AD9364/SAW/LNA value.
    Stage schema: name, kind (passive|active), gain_db (negative = loss),
    nf_db, iip3_dbm (stage-input-referred), p1db_dbm (optional, stage input),
    rejection_db (blocker attenuation vs offset: keys "8","16","24",... MHz
    and "2400" for the 2.4 GHz mesh; summed across stages in dB).
    """
    return {
        # ASSUMPTION: baseline_eval = antenna switch straight into AD936x at
        # mid gain (no external LNA/SAW). NF 5.5 dB / IIP3 -10 dBm / gain 30 dB
        # are RX placeholders; 10 dB 2.4 GHz rejection = internal LPF/balun.
        "baseline_eval": {
            "name": "baseline_eval",
            "description": "# ASSUMPTION: direct AD936x RX chain, no external "
                           "LNA/SAW; all values placeholders for M3-RF-1.",
            "stages": [
                {"name": "ant_switch", "kind": "passive", "gain_db": -1.0,
                 "nf_db": 1.0, "iip3_dbm": 50.0, "rejection_db": {}},
                {"name": "ad936x_rx_midgain", "kind": "active", "gain_db": 30.0,
                 "nf_db": 5.5, "iip3_dbm": -10.0,
                 "rejection_db": {"2400": 10.0}},
            ],
        },
        # ASSUMPTION: saw_protected = SAW ahead of a modest external LNA.
        # SAW IL 2.0 dB, rejection 20/35/45 dB @ 8/16/24 MHz, 40 dB @ 2.4 GHz;
        # LNA NF 1.0 dB, G 18 dB, IIP3 +10 dBm. All placeholders.
        "saw_protected": {
            "name": "saw_protected",
            "description": "# ASSUMPTION: SAW-protected external-LNA chain; "
                           "all values placeholders for M3-RF-1.",
            "stages": [
                {"name": "ant_switch", "kind": "passive", "gain_db": -1.0,
                 "nf_db": 1.0, "iip3_dbm": 50.0, "rejection_db": {}},
                {"name": "saw_bpf", "kind": "passive", "gain_db": -2.0,
                 "nf_db": 2.0, "iip3_dbm": 50.0,
                 "rejection_db": {"8": 20.0, "16": 35.0, "24": 45.0,
                                  "2400": 40.0}},
                {"name": "lna_ext", "kind": "active", "gain_db": 18.0,
                 "nf_db": 1.0, "iip3_dbm": 10.0, "rejection_db": {}},
                {"name": "ad936x_rx_midgain", "kind": "active", "gain_db": 30.0,
                 "nf_db": 5.5, "iip3_dbm": -10.0,
                 "rejection_db": {"2400": 10.0}},
            ],
        },
        # ASSUMPTION: high_linearity_lna = low-loss SAW + high-IIP3 LNA
        # (IIP3 +22 dBm, explicit input P1dB +9 dBm) + AGC attenuator (0 dB
        # nominal) + AD936x at LOW gain (NF 9 dB / IIP3 +2 dBm placeholders):
        # trades NF for blocker headroom. All placeholders.
        "high_linearity_lna": {
            "name": "high_linearity_lna",
            "description": "# ASSUMPTION: high-linearity LNA + low-gain RX "
                           "chain; all values placeholders for M3-RF-1.",
            "stages": [
                {"name": "ant_switch", "kind": "passive", "gain_db": -0.8,
                 "nf_db": 0.8, "iip3_dbm": 50.0, "rejection_db": {}},
                {"name": "saw_bpf_lowloss", "kind": "passive", "gain_db": -1.8,
                 "nf_db": 1.8, "iip3_dbm": 50.0,
                 "rejection_db": {"8": 25.0, "16": 40.0, "24": 50.0,
                                  "2400": 45.0}},
                {"name": "lna_high_linearity", "kind": "active", "gain_db": 15.0,
                 "nf_db": 1.3, "iip3_dbm": 22.0, "p1db_dbm": 9.0,
                 "rejection_db": {}},
                {"name": "agc_attenuator", "kind": "passive", "gain_db": 0.0,
                 "nf_db": 0.0, "iip3_dbm": 50.0, "rejection_db": {}},
                {"name": "ad936x_rx_lowgain", "kind": "active", "gain_db": 12.0,
                 "nf_db": 9.0, "iip3_dbm": 2.0,
                 "rejection_db": {"2400": 10.0}},
            ],
        },
    }


def normalize_profile(doc: dict, source: str = "user") -> dict:
    """Validate a user/builtin profile dict; resolve defaults loudly.
    Passive stages MUST satisfy nf_db == -gain_db within 0.05 dB (physical
    consistency at T0); violations raise instead of being silently fixed."""
    if not isinstance(doc, dict) or "stages" not in doc:
        raise ParamError("profile JSON must be an object with a 'stages' list")
    name = str(doc.get("name", "user_profile"))
    stages_in = doc["stages"]
    if not isinstance(stages_in, list) or not stages_in:
        raise ParamError(f"profile {name!r}: 'stages' must be a non-empty list")
    stages = []
    for k, st in enumerate(stages_in):
        if not isinstance(st, dict):
            raise ParamError(f"profile {name!r} stage {k}: must be an object")
        try:
            gain = float(st["gain_db"])
            nf = float(st["nf_db"])
        except (KeyError, TypeError, ValueError) as exc:
            raise ParamError(f"profile {name!r} stage {k}: gain_db/nf_db "
                             f"required numeric ({exc})") from exc
        for v in (gain, nf):
            if not math.isfinite(v):
                raise ParamError(f"profile {name!r} stage {k}: non-finite value")
        kind = st.get("kind")
        if kind is None:
            kind = "passive" if (gain <= 0.0 and abs(nf + gain) <= 0.05) else "active"
        if kind not in ("passive", "active"):
            raise ParamError(f"profile {name!r} stage {k}: kind must be "
                             f"passive|active, got {kind!r}")
        if kind == "passive":
            if gain > 0.0:
                raise ParamError(f"profile {name!r} stage {k}: passive gain > 0")
            if abs(nf + gain) > 0.05:
                raise ParamError(f"profile {name!r} stage {k}: passive NF {nf} dB "
                                 f"!= loss {-gain} dB (T0 consistency)")
            iip3 = float(st.get("iip3_dbm", PASSIVE_IIP3_PLACEHOLDER_DBM))
        else:
            if "iip3_dbm" not in st:
                raise ParamError(f"profile {name!r} stage {k}: active stage "
                                 f"requires explicit iip3_dbm (no silent default)")
            iip3 = float(st["iip3_dbm"])
        p1db = float(st["p1db_dbm"]) if st.get("p1db_dbm") is not None \
            else iip3 - P1DB_FROM_IIP3_DB
        rej = {}
        for key, val in (st.get("rejection_db") or {}).items():
            rej[str(key)] = float(val)
        stages.append({"name": str(st.get("name", f"stage{k}")), "kind": kind,
                       "gain_db": gain, "nf_db": nf, "iip3_dbm": iip3,
                       "p1db_dbm": p1db, "rejection_db": rej})
    return {"name": name, "description": doc.get("description", ""),
            "source": source, "stages": stages}


def _is_number(s: str) -> bool:
    try:
        float(s)
        return True
    except ValueError:
        return False


def profile_rejection_db(stages, offset_mhz: float):
    """Total front-end blocker attenuation at an offset (sum of stage
    rejection_db, dB). Lookup: exact key; else monotone extrapolation from the
    largest defined numeric offset <= requested (explicitly flagged); else 0 dB
    (flagged). Offsets >= 1000 MHz (2.4 GHz mesh) require an explicit '2400'
    key -- a 24 MHz skirt value is NOT extrapolated to 2.4 GHz."""
    key = str(int(offset_mhz)) if float(offset_mhz).is_integer() else str(offset_mhz)
    exact = [st["rejection_db"][key] for st in stages if key in st["rejection_db"]]
    if exact:
        return sum(exact), "profile_exact"
    if offset_mhz >= 1000.0:
        return 0.0, "zero_default_no_2400_key"
    numeric = sorted({float(k) for st in stages for k in st["rejection_db"]
                      if _is_number(k)})
    le = [x for x in numeric if x <= offset_mhz]
    if le:
        k = max(le)
        kk = str(int(k)) if k.is_integer() else str(k)
        total = sum(st["rejection_db"][kk] for st in stages if kk in st["rejection_db"])
        return total, f"extrapolated_from_{kk}MHz"
    return 0.0, "zero_default"


def lo_pn_dbchz(offset_mhz: float) -> float:
    """LO phase-noise lookup with documented flat-floor extrapolation."""
    if offset_mhz in LO_PN_DBCHZ:
        return LO_PN_DBCHZ[offset_mhz]
    keys = sorted(LO_PN_DBCHZ)
    if offset_mhz > keys[-1]:
        return LO_PN_DBCHZ[keys[-1]]      # flat far-out floor (ASSUMPTION)
    return LO_PN_DBCHZ[keys[0]]           # conservative near-in (ASSUMPTION)


# ---------------------------------------------------------------------------
# Scenario rows
# ---------------------------------------------------------------------------
_ROW_FIELDS = ("section", "case", "p_ant_dbm", "offset_mhz", "isolation_db",
               "distance_m", "filt_rej_db", "rej_source", "p1db_headroom_db",
               "agc_req_db", "agc_nf_penalty_db", "p_imd3_dbm", "p_leak_dbm",
               "desense_cascade_db", "desense_budget_db", "acs_required_db",
               "acs_achieved_db", "sinr_sr1_db", "sinr_dft_db",
               "margin_deff5_db", "margin_deff6_db", "gate_desense",
               "gate_sinr_10pair", "gate_sinr_8pair", "notes")


def _row(section, case, **kw):
    row = {k: None for k in _ROW_FIELDS}
    row.update({"section": section, "case": case, "gate_desense": "N/A",
                "gate_sinr_10pair": "N/A", "gate_sinr_8pair": "N/A", "notes": ""})
    row.update(kw)
    return row


def _finish_row(row, casc, p, limit, snr_th, interf_dbm,
                sir_imd3=None, sir_acs=None, desense_gate_applies=True):
    """Attach desense [5], SINR coupling [8] and PASS/FAIL gates to a row."""
    n_casc = casc["noise_floor_dl_dbm"]
    row["desense_cascade_db"] = noise_rise_db(n_casc, interf_dbm)
    row["desense_budget_db"] = noise_rise_db(p["dl_noise_floor_dbm"], interf_dbm)
    if desense_gate_applies:
        row["gate_desense"] = ("PASS" if row["desense_cascade_db"] <= limit + 1e-9
                               else "FAIL")
    row["sinr_sr1_db"] = effective_sinr_db(snr_th, p["dl_evm_floor_db"],
                                         p["dl_nmse_gate_db"], sir_imd3, sir_acs)
    row["sinr_dft_db"] = effective_sinr_db(snr_th, p["dl_evm_floor_db"],
                                         p["dl_est_nmse_200ns_k0_db"],
                                         sir_imd3, sir_acs)
    row["margin_deff5_db"] = row["sinr_sr1_db"] - p["dl_req_esn0_deff5_db"]
    row["margin_deff6_db"] = row["sinr_sr1_db"] - p["dl_req_esn0_deff6_db"]
    row["gate_sinr_10pair"] = ("PASS" if row["margin_deff5_db"] >= -1e-9 else "FAIL")
    row["gate_sinr_8pair"] = ("PASS" if row["margin_deff6_db"] >= -1e-9 else "FAIL")
    return row


def _compression_fields(row, casc, p_blocker_total_dbm, rej_db=0.0):
    """P1dB headroom + required AGC attenuation. Front-end rejection ahead of
    the nonlinearity raises the antenna-referred compression threshold 1:1.
    AGC NF penalty is informational (attenuation ahead of the first active
    stage degrades cascade NF ~1 dB/dB; re-run the profile with the attenuator
    engaged to see the full trade)."""
    threshold = casc["p1db_in_dbm"] + rej_db
    row["p1db_headroom_db"] = threshold - p_blocker_total_dbm
    agc = max(0.0, p_blocker_total_dbm - threshold + AGC_HEADROOM_DB)
    row["agc_req_db"] = agc
    row["agc_nf_penalty_db"] = agc
    return row


def scenario_thermal_only(casc, p, limit, snr_th):
    row = _row("thermal_only", "zero_blockers",
               notes="profile NF applied to repo DL rx port level; no blockers")
    return _finish_row(row, casc, p, limit, snr_th, [])


def scenario_mic_nearby(casc, p, limit, snr_th):
    """In-band nearby wireless mic at 1/2/5 m (FSPL, no body loss ASSUMPTION).
    TDD-synchronized own-system mics never transmit during DL slots; this rows
    models an ASYNCHRONOUS / other-system in-band mic: compression + co-channel
    SIR. Desense gate is N/A here (M3 desense gate is the 2.4 GHz coexistence
    gate); compression headroom and SINR gates carry the verdict."""
    rows = []
    for d in MIC_DISTANCES_M:
        p_ant = p["ul_eirp_dbm"] - fspl_db(FSPL_REF_FREQ_MHZ, d)
        row = _row("mic_compression", f"mic_{d:g}m", p_ant_dbm=p_ant,
                   distance_m=d, filt_rej_db=0.0, rej_source="in_band_no_rejection",
                   notes="async in-band mic (ul_eirp_dbm - FSPL, no body loss "
                         "# ASSUMPTION); co-channel SIR")
        _compression_fields(row, casc, p_ant)
        _finish_row(row, casc, p, limit, snr_th, [p_ant],
                    sir_acs=p["dl_rx_port_nominal_dbm"] - p_ant,
                    desense_gate_applies=False)
        rows.append(row)
    return rows


def scenario_two_tone(casc, p, limit, snr_th):
    """Equal-power 2-tone IMD3: f1 = fc+8 MHz, f2 = fc+16 MHz -> 2f1-f2 = fc
    (on-channel). A_filt = min(rejection@8, rejection@16). Compression check
    uses total 2-tone average power (per-tone + 3.01 dB)."""
    rej8, src8 = profile_rejection_db(casc["_stages"], 8.0)
    rej16, src16 = profile_rejection_db(casc["_stages"], 16.0)
    a_filt = min(rej8, rej16)
    src = f"min(8MHz:{src8},16MHz:{src16})"
    cap = interferer_cap_dbm(casc["noise_floor_dl_dbm"], limit)
    pb_max = max_blocker_dbm(casc["noise_floor_dl_dbm"], casc["iip3_dbm"],
                             limit, a_filt)
    rows = []
    levels = list(TWO_TONE_LEVELS_DBM) + [pb_max]
    for i, pb in enumerate(levels):
        is_max = (i == len(levels) - 1)
        imd3 = imd3_dbm(pb, casc["iip3_dbm"], a_filt)
        row = _row("two_tone_imd3",
                   "max_blocker_at_gate" if is_max else f"pb_{pb:g}dBm",
                   p_ant_dbm=pb, filt_rej_db=a_filt, rej_source=src,
                   p_imd3_dbm=imd3,
                   notes="per-tone antenna power; IMD3 = 3*(Pb-A_filt)-2*IIP3"
                         + ("; solved for desense gate" if is_max else ""))
        _compression_fields(row, casc, pb + 10.0 * math.log10(2.0), a_filt)
        _finish_row(row, casc, p, limit, snr_th, [imd3],
                    sir_imd3=p["dl_rx_port_nominal_dbm"] - imd3)
        rows.append(row)
    return rows, pb_max, cap


def scenario_acs(casc, p, limit, snr_th):
    """Single strong adjacent blocker: required total ACS vs achieved
    (analog rejection + digital ACS), floored by LO reciprocal mixing:
      P_rm   = Pb - A_analog + PN(offset) + 10log10(BW_dl)
      P_leak = Pb - A_analog - A_digital
    Total in-channel = power sum; required ACS = Pb - P_cap."""
    bwlog = 10.0 * math.log10(p["active_sc_dl"] * p["scs"])
    cap = interferer_cap_dbm(casc["noise_floor_dl_dbm"], limit)
    rows = []
    for off in ACS_OFFSETS_MHZ:
        rej, src = profile_rejection_db(casc["_stages"], off)
        pn = lo_pn_dbchz(off)
        for pb in ACS_BLOCKER_LEVELS_DBM:
            rm = pb - rej + pn + bwlog
            leak = pb - rej - DIGITAL_ACS_DB
            tot = linsum_dbm([rm, leak])
            row = _row("acs_rm", f"off{off:g}MHz_pb{pb:g}dBm",
                       p_ant_dbm=pb, offset_mhz=off, filt_rej_db=rej,
                       rej_source=src, p_leak_dbm=tot,
                       acs_required_db=pb - cap, acs_achieved_db=pb - tot,
                       notes=f"PN={pn:g} dBc/Hz (# ASSUMPTION), digital ACS="
                             f"{DIGITAL_ACS_DB:g} dB (# ASSUMPTION); "
                             f"RM={rm:.2f} dBm, leak={leak:.2f} dBm")
            _compression_fields(row, casc, pb, rej)
            _finish_row(row, casc, p, limit, snr_th, [tot],
                        sir_acs=p["dl_rx_port_nominal_dbm"] - tot)
            rows.append(row)
    return rows


def scenario_lte_nearby(casc, p, limit, snr_th):
    """Nearby LTE handset uplink (# ASSUMPTION +23 dBm EIRP, 730 MHz, 2 m):
    offset 80 MHz -> rejection extrapolated from the largest defined skirt."""
    off = LTE_HANDSET_FREQ_MHZ - FSPL_REF_FREQ_MHZ
    p_ant = LTE_HANDSET_EIRP_DBM - fspl_db(LTE_HANDSET_FREQ_MHZ, LTE_HANDSET_DIST_M)
    rej, src = profile_rejection_db(casc["_stages"], off)
    pn = lo_pn_dbchz(off)
    bwlog = 10.0 * math.log10(p["active_sc_dl"] * p["scs"])
    rm = p_ant - rej + pn + bwlog
    leak = p_ant - rej - DIGITAL_ACS_DB
    tot = linsum_dbm([rm, leak])
    cap = interferer_cap_dbm(casc["noise_floor_dl_dbm"], limit)
    row = _row("lte_nearby", "lte_handset_2m_730MHz", p_ant_dbm=p_ant,
               offset_mhz=off, distance_m=LTE_HANDSET_DIST_M, filt_rej_db=rej,
               rej_source=src, p_leak_dbm=tot,
               acs_required_db=p_ant - cap, acs_achieved_db=p_ant - tot,
               notes="# ASSUMPTION LTE EIRP/freq/dist; RM+leak as in acs_rm")
    _compression_fields(row, casc, p_ant, rej)
    _finish_row(row, casc, p, limit, snr_th, [tot],
                sir_acs=p["dl_rx_port_nominal_dbm"] - tot)
    return [row]


def scenario_mesh(casc, p, limit, snr_th):
    """Co-located 2.4 GHz control mesh (+20 dBm EIRP, repo) with isolation
    sweep 20..60 dB. Mechanisms: (a) compression after front-end 2.4 GHz
    rejection, (b) mesh TX OOB noise density falling in the DL band
    (# ASSUMPTION -130 dBm/Hz), (c) reciprocal mixing of the residual carrier
    (# ASSUMPTION far-out PN). Both (b) and (c) fall 1 dB per dB of isolation,
    so the minimum isolation for the desense gate has a closed form."""
    rej, src = profile_rejection_db(casc["_stages"], 2400.0)
    bwlog = 10.0 * math.log10(p["active_sc_dl"] * p["scs"])
    cap = interferer_cap_dbm(casc["noise_floor_dl_dbm"], limit)
    eirp = p["ctrl_24ghz_eirp_dbm"]
    mesh_noise_src = MESH_TX_OOB_NOISE_DBM_HZ + bwlog     # at mesh antenna port
    rm_src = eirp - rej + LO_PN_FAR_DBCHZ + bwlog          # at iso = 0 dB
    k_total = linsum_dbm([mesh_noise_src, rm_src])
    iso_min_desense = k_total - cap
    iso_min_comp = eirp - (casc["p1db_in_dbm"] + rej)
    rows = []
    for iso in MESH_ISOLATION_SWEEP_DB:
        p_ant = eirp - iso
        mn = mesh_noise_src - iso
        rm = rm_src - iso
        tot = linsum_dbm([mn, rm])
        row = _row("mesh_isolation", f"iso_{iso:g}dB", p_ant_dbm=p_ant,
                   isolation_db=iso, offset_mhz=2400.0, filt_rej_db=rej,
                   rej_source=src, p_leak_dbm=tot,
                   notes=f"mesh TX OOB noise {MESH_TX_OOB_NOISE_DBM_HZ:g} dBm/Hz "
                         f"(# ASSUMPTION); RM PN {LO_PN_FAR_DBCHZ:g} dBc/Hz "
                         f"(# ASSUMPTION); M3 2.4 GHz desense gate applies")
        _compression_fields(row, casc, p_ant, rej)
        _finish_row(row, casc, p, limit, snr_th, [tot],
                    sir_acs=p["dl_rx_port_nominal_dbm"] - tot)
        rows.append(row)
    summary = {"mesh_min_isolation_desense_db": iso_min_desense,
               "mesh_min_isolation_compression_db": iso_min_comp,
               "mesh_min_isolation_overall_db": max(iso_min_desense, iso_min_comp)}
    return rows, summary


def run_profile(profile, p, limit, bw_dl_hz, bw_ul_hz):
    casc = cascade_metrics(profile["stages"], bw_dl_hz, bw_ul_hz)
    casc["_stages"] = profile["stages"]          # internal handle for lookups
    casc["noise_floor_dl_delta_vs_repo_db"] = (casc["noise_floor_dl_dbm"]
                                               - p["dl_noise_floor_dbm"])
    casc["noise_floor_ul_delta_vs_repo_db"] = (casc["noise_floor_ul_dbm"]
                                               - p["ul_noise_floor_dbm"])
    snr_th = p["dl_rx_port_nominal_dbm"] - casc["noise_floor_dl_dbm"]
    rows = [scenario_thermal_only(casc, p, limit, snr_th)]
    rows += scenario_mic_nearby(casc, p, limit, snr_th)
    tt_rows, pb_max, cap = scenario_two_tone(casc, p, limit, snr_th)
    rows += tt_rows
    rows += scenario_acs(casc, p, limit, snr_th)
    rows += scenario_lte_nearby(casc, p, limit, snr_th)
    mesh_rows, mesh_summary = scenario_mesh(casc, p, limit, snr_th)
    rows += mesh_rows
    worst = max(rows, key=lambda r: r["desense_cascade_db"])
    min_sr1 = min(rows, key=lambda r: r["sinr_sr1_db"])
    summary = {
        "snr_thermal_profile_db": snr_th,
        "two_tone_max_blocker_dbm_per_tone": pb_max,
        "interferer_cap_dbm_at_gate": cap,
        "worst_desense_case": worst["section"] + "/" + worst["case"],
        "worst_desense_db": worst["desense_cascade_db"],
        "min_sinr_sr1_case": min_sr1["section"] + "/" + min_sr1["case"],
        "min_sinr_sr1_db": min_sr1["sinr_sr1_db"],
    }
    summary.update(mesh_summary)
    casc.pop("_stages")
    return {"name": profile["name"], "source": profile["source"],
            "description": profile.get("description", ""),
            "stages": profile["stages"], "cascade": casc,
            "scenarios": rows, "summary": summary}


# ---------------------------------------------------------------------------
# IMDA TS SRD Issue 1 Rev 3 sub-band ERP checker (D6 regulatory side)
# ---------------------------------------------------------------------------
def imda_bands(p: dict):
    """Band table from live params. 27a reuses uhf_erp_mw (50 mW): the
    imda_27a_* spec strings state '<= 50 mW ERP' and no separate 27a mW key
    exists in params/. Shared edges use [lo, hi) except the last band [lo, hi]."""
    return [
        {"band": "27a", "lo_mhz": p["imda_27a_low_mhz"],
         "hi_mhz": p["imda_27a_high_mhz"], "limit_mw": p["uhf_erp_mw"]},
        {"band": "mid_534_614", "lo_mhz": p["imda_mid_low_mhz"],
         "hi_mhz": p["imda_mid_high_mhz"], "limit_mw": p["imda_mid_erp_mw"]},
        {"band": "27d", "lo_mhz": p["uhf_low_mhz"],
         "hi_mhz": p["uhf_high_mhz"], "limit_mw": p["uhf_erp_mw"],
         "eirp_limit_dbm": p["uhf_eirp_dbm"]},
    ]


def imda_power_check(p: dict, freq_mhz: float, erp_dbm=None, eirp_dbm=None) -> dict:
    """Check one operating point against the sub-band ERP limit.
    Provide exactly one of erp_dbm / eirp_dbm (EIRP = ERP + dipole_gain_dbi).
    PASS if ERP <= 10log10(limit_mW) + IMDA_DB_TOL (0.05 dB half-grid tolerance
    keeps the repo's 17 dBm <-> 50 mW rounding, reconciliation RF-03 style)."""
    if (erp_dbm is None) == (eirp_dbm is None):
        raise ValueError("provide exactly one of erp_dbm / eirp_dbm")
    erp = float(erp_dbm) if erp_dbm is not None \
        else float(eirp_dbm) - p["dipole_gain_dbi"]
    bands = imda_bands(p)
    sel = None
    for i, b in enumerate(bands):
        inside = (b["lo_mhz"] <= freq_mhz < b["hi_mhz"]) if i < len(bands) - 1 \
            else (b["lo_mhz"] <= freq_mhz <= b["hi_mhz"])
        if inside:
            sel = b
            break
    if sel is None:
        return {"freq_mhz": freq_mhz, "band": None, "erp_dbm": erp,
                "limit_mw": None, "limit_dbm": None, "margin_db": None,
                "result": "FAIL", "note": "outside 470-698 MHz IMDA scope"}
    limit_dbm = 10.0 * math.log10(sel["limit_mw"])
    margin = limit_dbm + IMDA_DB_TOL - erp
    out = {"freq_mhz": freq_mhz, "band": sel["band"], "erp_dbm": erp,
           "limit_mw": sel["limit_mw"], "limit_dbm": limit_dbm,
           "margin_db": margin, "result": "PASS" if margin >= 0.0 else "FAIL",
           "note": f"tolerance +{IMDA_DB_TOL} dB (0.1 dB repo reporting grid)"}
    if "eirp_limit_dbm" in sel:
        out["eirp_dbm"] = erp + p["dipole_gain_dbi"]
        out["eirp_limit_dbm"] = sel["eirp_limit_dbm"]
        out["eirp_margin_db"] = sel["eirp_limit_dbm"] + IMDA_DB_TOL - out["eirp_dbm"]
        if out["eirp_margin_db"] < 0.0:
            out["result"] = "FAIL"
    return out


# ---------------------------------------------------------------------------
# D6 PA ACLR / OBO budget (analytical proxy -- NOT a measured ACLR)
# ---------------------------------------------------------------------------
def d6_pa_budget(p: dict) -> dict:
    """Conducted average power = ERP + post-PA loss (dipole-referenced ERP
    already excludes antenna gain). OBO is relative to OP1dB. ACLR uses the
    two-tone IMD3 proxy [9]; ALL PA numbers are # ASSUMPTION placeholders
    pending D6 / ETSI EN 300 422-1 bench measurement."""
    p_avg = p["uhf_erp_dbm"] + POST_PA_LOSS_DB
    obo_actual = PA_OP1DB_DBM - p_avg
    papr_rows = []
    for papr in OFDM_PAPR_SWEEP_DB:
        peak = p_avg + papr
        margin = PA_OP1DB_DBM - peak
        papr_rows.append({"papr_db": papr, "peak_dbm": peak,
                          "peak_margin_db": margin,
                          "gate_no_clip": "PASS" if margin >= 0.0 else "FAIL"})
    aclr_est = 2.0 * (PA_OIP3_DBM - p_avg) + ACLR_OFDM_OFFSET_DB
    aclr_margin = aclr_est - ACLR_MASK_DBC
    p_avg_max_mask = PA_OIP3_DBM - (ACLR_MASK_DBC - ACLR_OFDM_OFFSET_DB) / 2.0
    obo_req_mask = PA_OP1DB_DBM - p_avg_max_mask
    obo_req = max(obo_req_mask, max(OFDM_PAPR_SWEEP_DB))
    shortfall = max(0.0, obo_req - obo_actual)
    erp_backoff = p_avg_max_mask - POST_PA_LOSS_DB
    snr_backoff = p["dl_snr_nominal_db"] - (p["uhf_erp_dbm"] - erp_backoff)
    sinr_sr1_backoff = round(effective_sinr_db(snr_backoff, p["dl_evm_floor_db"],
                                             p["dl_nmse_gate_db"]), 1)
    return {
        "pa_op1db_dbm": PA_OP1DB_DBM, "pa_oip3_dbm": PA_OIP3_DBM,
        "post_pa_loss_db": POST_PA_LOSS_DB,
        "p_avg_conducted_dbm": p_avg, "obo_actual_db": obo_actual,
        "papr_sweep": papr_rows,
        "aclr_proxy_dbc": aclr_est, "aclr_mask_dbc": ACLR_MASK_DBC,
        "aclr_margin_db": aclr_margin,
        "aclr_offset_mhz": p["tv_channel_mhz"],
        "p_avg_max_for_mask_dbm": p_avg_max_mask,
        "obo_required_db": obo_req, "obo_shortfall_db": shortfall,
        "pa_op1db_min_dbm": p_avg + obo_req,
        "option_backoff": {
            "erp_dbm": erp_backoff,
            "erp_loss_db": p["uhf_erp_dbm"] - erp_backoff,
            "snr_db": snr_backoff, "sinr_sr1_db": sinr_sr1_backoff,
            "margin_deff5_db": round(sinr_sr1_backoff - p["dl_req_esn0_deff5_db"], 1),
        },
        "gate": "PASS" if (aclr_margin >= 0.0 and
                           all(r["gate_no_clip"] == "PASS" for r in papr_rows))
                else "FAIL",
        "note": "# ASSUMPTION proxy budget; replace with D6 bench ACLR "
                "(ETSI EN 300 422-1) before any compliance claim",
    }


# ---------------------------------------------------------------------------
# Consistency checks against live repo values
# ---------------------------------------------------------------------------
def consistency_checks(p: dict, bw_dl_hz: float, bw_ul_hz: float, parity: dict):
    def chk(cid, desc, computed, expect, tol):
        ok = abs(computed - expect) <= tol
        return {"id": cid, "desc": desc, "computed": computed,
                "expect": expect, "tol": tol,
                "result": "PASS" if ok else "FAIL"}
    nf_dl = p["dl_noise_floor_dbm"] - (KT_DBM_HZ + 10.0 * math.log10(bw_dl_hz))
    nf_ul = p["ul_noise_floor_dbm"] - (KT_DBM_HZ + 10.0 * math.log10(bw_ul_hz))
    checks = [
        chk("CONS-01", "active_sc_dl*scs == occupied_bw_mhz (PHY-15)",
            p["active_sc_dl"] * p["scs"] / 1e6, p["occupied_bw_mhz"], 1e-9),
        chk("CONS-02", "FSPL(650 MHz, 50 m) vs dl_fspl_50m_db",
            fspl_db(FSPL_REF_FREQ_MHZ, 50.0), p["dl_fspl_50m_db"], 0.05),
        chk("CONS-03", "NF derived from DL floor vs documented 6.1 dB",
            nf_dl, NF_REPO_DOC_DB, 0.06),
        chk("CONS-04", "NF derived from UL floor vs documented 6.1 dB",
            nf_ul, NF_REPO_DOC_DB, 0.06),
        chk("CONS-05", "rx port - DL floor vs dl_snr_nominal_db (LINK-04)",
            p["dl_rx_port_nominal_dbm"] - p["dl_noise_floor_dbm"],
            p["dl_snr_nominal_db"], 0.06),
        chk("CONS-06", "uhf_eirp = uhf_erp + 2.15 (RF-04)",
            p["uhf_erp_dbm"] + p["dipole_gain_dbi"], p["uhf_eirp_dbm"], 0.005),
        chk("CONS-07", "UL per-mic BW = ul_slots_per_mic*ul_slot_data_sc*scs",
            bw_ul_hz, 937500.0, 1e-6),
        {"id": "CONS-08", "desc": "LINK-05 zero-blocker parity (rounded 0.1 dB)",
         "computed": parity["LINK-05"]["rounded_db"],
         "expect": parity["LINK-05"]["expect_db"], "tol": 0.0,
         "result": parity["LINK-05"]["result"]},
        {"id": "CONS-09", "desc": "LINK-12 zero-blocker parity (rounded 0.1 dB)",
         "computed": parity["LINK-12"]["rounded_db"],
         "expect": parity["LINK-12"]["expect_db"], "tol": 0.0,
         "result": parity["LINK-12"]["result"]},
    ]
    return checks, {"nf_derived_from_dl_floor_db": nf_dl,
                    "nf_derived_from_ul_floor_db": nf_ul}


def assumption_registry() -> list:
    """Every non-repo RF value used by the tool (bench-calibration backlog)."""
    items = [
        ("T0_K", T0_K, "IEEE NF reference temperature convention"),
        ("FSPL_REF_FREQ_MHZ", FSPL_REF_FREQ_MHZ, "from dl_fspl_50m_db comment"),
        ("P1DB_FROM_IIP3_DB", P1DB_FROM_IIP3_DB, "P1dB rule of thumb"),
        ("PASSIVE_IIP3_PLACEHOLDER_DBM", PASSIVE_IIP3_PLACEHOLDER_DBM,
         "passive linearity placeholder"),
        ("AGC_HEADROOM_DB", AGC_HEADROOM_DB, "AGC compression margin"),
        ("DIGITAL_ACS_DB", DIGITAL_ACS_DB, "digital channel filter ACS"),
        ("LO_PN_DBCHZ", LO_PN_DBCHZ, "LO phase noise @ 8/16/24 MHz"),
        ("LO_PN_FAR_DBCHZ", LO_PN_FAR_DBCHZ, "LO far-out PN @ 2.4 GHz offset"),
        ("MESH_TX_OOB_NOISE_DBM_HZ", MESH_TX_OOB_NOISE_DBM_HZ,
         "mesh TX UHF OOB noise density"),
        ("MIC_DISTANCES_M/no_body_loss", MIC_DISTANCES_M,
         "nearby async mic, clear LOS, no body loss"),
        ("ACS_BLOCKER_LEVELS_DBM", ACS_BLOCKER_LEVELS_DBM, "DTT/LTE-class levels"),
        ("LTE_HANDSET", (LTE_HANDSET_EIRP_DBM, LTE_HANDSET_FREQ_MHZ,
                         LTE_HANDSET_DIST_M), "+23 dBm EIRP, 730 MHz, 2 m"),
        ("TWO_TONE_LEVELS_DBM", TWO_TONE_LEVELS_DBM, "2-tone sweep levels"),
        ("PA_OP1DB_DBM", PA_OP1DB_DBM, "1 W-class UHF PA placeholder"),
        ("PA_OIP3_DBM", PA_OIP3_DBM, "OP1dB + 9.6 dB rule"),
        ("POST_PA_LOSS_DB", POST_PA_LOSS_DB, "post-PA filter/switch loss"),
        ("OFDM_PAPR_SWEEP_DB", OFDM_PAPR_SWEEP_DB, "PAPR 9-11 dB sweep"),
        ("ACLR_MASK_DBC", ACLR_MASK_DBC,
         "mask placeholder pending ETSI EN 300 422-1 / D6"),
        ("ACLR_OFDM_OFFSET_DB", ACLR_OFDM_OFFSET_DB,
         "two-tone->OFDM ACLR proxy correction"),
        ("IMDA_DB_TOL", IMDA_DB_TOL, "0.1 dB repo ERP reporting grid"),
        ("builtin profiles", "all stage values",
         "baseline_eval / saw_protected / high_linearity_lna chains are "
         "placeholders, NOT datasheet or measured AD936x/SAW/LNA values"),
    ]
    return [{"item": k, "value": v, "tag": "ASSUMPTION",
             "calibration": "M3-RF-1 / D6 bench: " + d} for k, v, d in items]


# ---------------------------------------------------------------------------
# Report assembly / output
# ---------------------------------------------------------------------------
def _clean(obj):
    """JSON-safe: -inf -> None (no interference), recurse dicts/lists."""
    if isinstance(obj, float):
        return None if (math.isinf(obj) or math.isnan(obj)) else obj
    if isinstance(obj, dict):
        return {k: _clean(v) for k, v in obj.items()}
    if isinstance(obj, (list, tuple)):
        return [_clean(v) for v in obj]
    return obj


def build_report(p, provenance, fallback_count, profiles, limit, repo_root):
    bw_dl = p["active_sc_dl"] * p["scs"]
    bw_ul = p["ul_slots_per_mic"] * p["ul_slot_data_sc"] * p["scs"]
    parity = sinr_parity(p)
    checks, derived_nf = consistency_checks(p, bw_dl, bw_ul, parity)
    prof_results = [run_profile(pr, p, limit, bw_dl, bw_ul) for pr in profiles]
    imda_ops = [imda_power_check(p, (b["lo_mhz"] + b["hi_mhz"]) / 2.0,
                                 erp_dbm=p["uhf_erp_dbm"])
                for b in imda_bands(p)]
    d6 = d6_pa_budget(p)
    violations = []
    for c in checks:
        if c["result"] == "FAIL":
            violations.append({"profile": "(repo)", "check": c["id"],
                               "case": c["desc"], "detail": c})
    for r in imda_ops:
        if r["band"] == "27d" and r["result"] == "FAIL":
            violations.append({"profile": "(repo)", "check": "imda_27d_operating_point",
                               "case": f"{r['freq_mhz']} MHz", "detail": r})
    if d6["gate"] == "FAIL":
        violations.append({"profile": "(PA)", "check": "d6_aclr_obo",
                           "case": "placeholder mask", "detail": {
                               "aclr_margin_db": d6["aclr_margin_db"],
                               "obo_shortfall_db": d6["obo_shortfall_db"]}})
    for pr in prof_results:
        if pr["cascade"]["nf_budget_gate"] == "FAIL":
            violations.append({"profile": pr["name"], "check": "nf_budget",
                               "case": "cascade NF vs 6.1 dB",
                               "detail": {"nf_db": pr["cascade"]["nf_db"]}})
        for row in pr["scenarios"]:
            for gate, key in (("gate_desense", "desense_cascade_db"),
                              ("gate_sinr_10pair", "margin_deff5_db"),
                              ("gate_sinr_8pair", "margin_deff6_db")):
                if row[gate] == "FAIL":
                    violations.append({"profile": pr["name"], "check": gate,
                                       "case": row["section"] + "/" + row["case"],
                                       "detail": {key: row[key]}})
    return _clean({
        "tool": "budget_rf_linearity", "version": TOOL_VERSION,
        "repo_root": repo_root, "fallback_count": fallback_count,
        "desense_limit_db": limit,
        "derived": {"kt_dbm_hz": KT_DBM_HZ, "bw_dl_hz": bw_dl,
                    "bw_ul_per_mic_hz": bw_ul, **derived_nf},
        "params_provenance": provenance,
        "consistency_checks": checks,
        "sinr_parity": parity,
        "imda_operating_points": imda_ops,
        "d6_pa_budget": d6,
        "profiles": prof_results,
        "assumptions": assumption_registry(),
        "violations": violations, "violation_count": len(violations),
        "note": "FAILs under # ASSUMPTION components/levels are bench-planning "
                "flags for M3-RF-1, not spec non-compliance claims; no measured "
                "RF value is reported.",
    })


CSV_COLUMNS = ("profile",) + _ROW_FIELDS


def write_csv(report: dict, path: str):
    with open(path, "w", newline="", encoding="utf-8") as fh:
        w = csv.DictWriter(fh, fieldnames=CSV_COLUMNS, extrasaction="ignore")
        w.writeheader()
        for pr in report["profiles"]:
            for row in pr["scenarios"]:
                out = {"profile": pr["name"]}
                out.update({k: row.get(k) for k in _ROW_FIELDS})
                w.writerow(out)
        for lid, blk in report["sinr_parity"].items():
            w.writerow({"profile": "(repo)", "section": "sinr_parity", "case": lid,
                        "sinr_sr1_db": blk["rounded_db"],
                        "notes": f"expect {blk['expect_db']} -> {blk['result']}"})
        for r in report["imda_operating_points"]:
            w.writerow({"profile": "(repo)", "section": "imda", "case": r["band"],
                        "p_ant_dbm": r["erp_dbm"],
                        "notes": f"{r['freq_mhz']} MHz ERP {r['erp_dbm']} dBm "
                                 f"limit {r['limit_dbm']:.2f} dBm -> {r['result']}"})
        d6 = report["d6_pa_budget"]
        for r in d6["papr_sweep"]:
            w.writerow({"profile": "(PA)", "section": "d6_papr",
                        "case": f"papr_{r['papr_db']:g}dB",
                        "p_ant_dbm": r["peak_dbm"],
                        "p1db_headroom_db": r["peak_margin_db"],
                        "gate_desense": r["gate_no_clip"],
                        "notes": f"ACLR proxy {d6['aclr_proxy_dbc']:.1f} dBc vs "
                                 f"mask {d6['aclr_mask_dbc']:.1f} dBc "
                                 f"(# ASSUMPTION)"})


def print_summary(report: dict, out_json, out_csv):
    print(f"wmas budget_rf_linearity v{report['version']} "
          f"(Area 1 / M3-RF-1 / D6 planning model)")
    print(f"repo_root: {report['repo_root']}")
    print(f"fallback_count: {report['fallback_count']}")
    checks = report["consistency_checks"]
    npass = sum(1 for c in checks if c["result"] == "PASS")
    print(f"consistency: {npass}/{len(checks)} PASS")
    for lid in ("LINK-05", "LINK-12"):
        b = report["sinr_parity"][lid]
        print(f"{lid} parity: {b['rounded_db']:.1f} dB "
              f"(expect {b['expect_db']:.1f}) {b['result']}")
    for pr in report["profiles"]:
        c, s = pr["cascade"], pr["summary"]
        print(f"profile {pr['name']}: G={c['gain_db']:.1f} dB "
              f"NF={c['nf_db']:.2f} dB [{c['nf_budget_gate']}] "
              f"IIP3={c['iip3_dbm']:.1f} dBm P1dB,in={c['p1db_in_dbm']:.1f} dBm "
              f"N_DL={c['noise_floor_dl_dbm']:.2f} dBm SFDR={c['sfdr_dl_db']:.1f} dB")
        print(f"  2-tone max blocker @ {report['desense_limit_db']:g} dB desense: "
              f"{s['two_tone_max_blocker_dbm_per_tone']:.1f} dBm/tone; "
              f"mesh min isolation: {s['mesh_min_isolation_overall_db']:.1f} dB")
        print(f"  worst desense: {s['worst_desense_db']:.1f} dB "
              f"({s['worst_desense_case']}); min SINR(SR-1): "
              f"{s['min_sinr_sr1_db']:.1f} dB ({s['min_sinr_sr1_case']})")
    d6 = report["d6_pa_budget"]
    print(f"D6: ACLR proxy {d6['aclr_proxy_dbc']:.1f} dBc vs mask "
          f"{d6['aclr_mask_dbc']:.1f} dBc -> {d6['gate']} "
          f"(OBO actual {d6['obo_actual_db']:.1f} dB, required "
          f"{d6['obo_required_db']:.1f} dB) [# ASSUMPTION placeholders]")
    for r in report["imda_operating_points"]:
        print(f"IMDA {r['band']} @ {r['erp_dbm']:.1f} dBm ERP: {r['result']}")
    print(f"violations: {report['violation_count']} "
          f"(bench-planning flags under # ASSUMPTION components)")
    if out_json:
        print(f"json: {out_json}")
    if out_csv:
        print(f"csv: {out_csv}")


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(
        description="WMAS Area-1 RF linearity / blocker desense / D6 ACLR budget "
                    "model (reads params/*.yaml live; stdlib only).")
    ap.add_argument("--profile", default="all",
                    choices=["all", "baseline_eval", "saw_protected",
                             "high_linearity_lna"],
                    help="builtin # ASSUMPTION placeholder chain(s)")
    ap.add_argument("--profile-json", default=None,
                    help="user stage-chain JSON (object or list); overrides "
                         "--profile selection when given")
    ap.add_argument("--desense-limit-db", type=float, default=None,
                    help="desense gate (default: verif_gates m3_desense_max_db)")
    ap.add_argument("--fail-on-violation", action="store_true",
                    help="exit 1 if any modeled gate FAILs")
    ap.add_argument("--out-json", default=None)
    ap.add_argument("--out-csv", default=None)
    ap.add_argument("--repo-root", default=ROOT,
                    help="repo checkout root (default: parent of tools/)")
    args = ap.parse_args(argv)

    try:
        p, provenance, fb = load_repo_params(args.repo_root)
    except ParamError as exc:
        print(f"PARAM ERROR: {exc}", file=sys.stderr)
        return 2
    limit = args.desense_limit_db if args.desense_limit_db is not None \
        else p["m3_desense_max_db"]
    if limit <= 0.0:
        print("PARAM ERROR: --desense-limit-db must be > 0", file=sys.stderr)
        return 2

    try:
        if args.profile_json:
            with open(args.profile_json, encoding="utf-8") as fh:
                doc = json.load(fh)
            docs = doc if isinstance(doc, list) else [doc]
            profiles = [normalize_profile(d, source="user_json") for d in docs]
        else:
            builtins = builtin_profiles()
            names = list(builtins) if args.profile == "all" else [args.profile]
            profiles = [normalize_profile(builtins[n], source="builtin_assumption")
                        for n in names]
    except (ParamError, OSError, json.JSONDecodeError) as exc:
        print(f"PROFILE ERROR: {exc}", file=sys.stderr)
        return 2

    report = build_report(p, provenance, fb, profiles, limit, args.repo_root)
    for path in (args.out_json, args.out_csv):
        if path:
            os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    if args.out_json:
        with open(args.out_json, "w", encoding="utf-8") as fh:
            json.dump(report, fh, indent=2, ensure_ascii=False)
            fh.write("\n")
    if args.out_csv:
        write_csv(report, args.out_csv)
    print_summary(report, args.out_json, args.out_csv)
    if args.fail_on_violation and report["violation_count"] > 0:
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
