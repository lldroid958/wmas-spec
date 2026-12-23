#!/usr/bin/env python3
"""M3-CLK-1 (Area 1 / RK-8): CLKIN/LO phase-noise -> OFDM EVM & effective-SINR budget.

Pure stdlib + numpy.  No scipy, no PyYAML (a minimal YAML-subset reader is included
so the tool honours the repo rule "numbers live in params/" without adding deps).

Model
-----
* Profiles are SSB phase noise L(f) [dBc/Hz] at the 40 MHz CLKIN reference,
  piecewise-linear in (log10 f, dB).  Double-sideband phase PSD is
  S_phi(f) = 2 * 10^(L(f)/10)  [rad^2/Hz], so
      phi_rms^2 = integral 2*10^(L(f)/10) df   over [f_low, f_high].
  Each log-linear segment is integrated in closed form (see integrate_profile).
* Ideal frequency multiplication ref -> carrier: L_car(f) = L_ref(f) + 20*log10(N),
  N = f_carrier / f_ref (650/40 = 16.25 -> +24.217 dB).  Radian phase error scales
  by N; ABSOLUTE TIME JITTER IS INVARIANT under ideal multiplication:
      t_jitter = phi_ref / (2*pi*f_ref) = phi_car / (2*pi*f_car).
  NOTE: this is the conservative coherent-transfer model mandated by M3-CLK-1.
  The AD9361 re-synthesizes the LO with its internal RFPLL; CLKIN noise transfers
  fully only inside the RFPLL loop BW, and the VCO floor dominates outside it.
  Replace with bench LO-referred sweeps (--profile-json --json-domain carrier).
* OFDM split (first-order): offsets < scs rotate all subcarriers ~equally within a
  symbol -> Common Phase Error, removable by pilot tracking; offsets > scs leak
  across subcarriers -> ICI, an uncorrectable EVM floor.  Bands:
      OFDM total [scs/100, f_s/2], CPE [scs/100, scs], ICI [scs, f_s/2].
  Noise below scs/100 is absorbed by CFO/sync loops (residual CFO 0.01 ppm =
  6.5 Hz @ 650 MHz << 375 Hz), consistent with the CLK reconciliation items.
* EVM_pn ~= phi_rms (small angle); EVM_pn_dB = 20*log10(phi_rms_carrier).
  Exact random-phase form sqrt(2*(1-exp(-phi^2/2))) is also reported; the two
  differ by < 0.05 dB across the OFDM/ICI bands even for the raw frac-N profile.
* Combined EVM variance adds in power: EVM_tot_dB = 10*log10(sum 10^(EVM_i/10)).
* LINK-05 / LINK-12 effective SINR (exact repo formula):
      SINR_eff = -10*log10(10^(-SNR_th/10) + 10^(EVM_tot/10) + 10^(NMSE_est/10))
  With SNR=42.4, EVM=-34.0: NMSE=-33.0 -> 30.19 dB (SR-1 gate, LINK-05);
  NMSE=-51.5 -> 33.35 dB (DFT ceiling, LINK-12).

All built-in profiles are ILLUSTRATIVE ASSUMPTIONS, not datasheet or bench data.
"""
from __future__ import annotations

import argparse
import json
import math
import re
import sys
from pathlib import Path

import numpy as np

# --------------------------------------------------------------------------
# Illustrative SSB phase-noise profiles at the 40 MHz CLKIN reference.
# Knots: (offset_hz, L_dBc_per_hz), piecewise-linear in (log10 f, dB).
# --------------------------------------------------------------------------

# ASSUMPTION: illustrative profile for budgeting — replace with M3-CLK-1 bench data
# Premium local 40 MHz XO (Option A GM). Close-in/floor knots are hand-picked to be
# representative of a good XO/OCXO-class part; NOT a datasheet curve.
OPTION_A_CLEAN_XO = [
    (10.0, -105.0), (100.0, -125.0), (1.0e3, -140.0), (1.0e4, -152.0),
    (1.0e5, -157.0), (1.0e6, -160.0), (1.0e7, -162.0),
]

# ASSUMPTION: illustrative profile for budgeting — replace with M3-CLK-1 bench data
# Venue PTP GM -> 2500/3 fractional-N (f_pfd = 48 kHz, N = 833.33) WITHOUT cleaner.
# Low PFD + large N raise the in-band plateau (~ -100 dBc/Hz illustrative for a
# mediocre FOM part); the bump at 16 kHz emulates the mod-3 fractional-spur cluster
# at f_pfd/3 (a real spur is a discrete tone: phi_spur^2 = 2*10^(spur_dBc/10);
# bench must supply a spur table). Broadband floor deliberately elevated.
OPTION_B_RAW_FRACN = [
    (10.0, -70.0), (100.0, -85.0), (1.0e3, -95.0), (1.0e4, -100.0),
    (1.6e4, -92.0), (2.4e4, -100.0), (1.0e5, -100.0), (5.0e5, -102.0),
    (1.0e6, -110.0), (1.0e7, -118.0),
]

# ASSUMPTION: illustrative profile for budgeting — replace with M3-CLK-1 bench data
# Option B WITH mandatory jitter cleaner: ~30 Hz loop VCXO. Below the loop BW the
# output follows PTP/frac-N wander; above ~100 Hz the clean VCXO floor takes over
# (taken equal to the Option A XO floor >= 1 kHz: both are premium 40 MHz parts).
OPTION_B_CLEANED = [
    (10.0, -70.0), (30.0, -80.0), (100.0, -118.0), (1.0e3, -140.0),
    (1.0e4, -152.0), (1.0e5, -157.0), (1.0e6, -160.0), (1.0e7, -162.0),
]

PROFILES = {
    "option_a_clean_xo": OPTION_A_CLEAN_XO,
    "option_b_raw_fracn": OPTION_B_RAW_FRACN,
    "option_b_cleaned": OPTION_B_CLEANED,
}
PROFILE_ALIASES = {
    "option_a": "option_a_clean_xo",
    "option_b_raw": "option_b_raw_fracn",
    "option_b_cleaned": "option_b_cleaned",
}

# ASSUMPTION: illustrative non-PN EVM contributors (variance-additive), CLI-overridable.
# PA w/ DPD backed off ~ -38.5 dB (1.19%), calibrated I/Q residue ~ -41 dB (0.89%),
# ADC/DAC quantization + PAPR backoff ~ -42.5 dB (0.75%). Replace with bench values.
DEFAULT_PA_EVM_DB = -38.5
DEFAULT_IQ_EVM_DB = -41.0
DEFAULT_QUANT_EVM_DB = -42.5

# Task-stated repo values. Used ONLY as fallbacks when params/*.yaml cannot be
# read; the YAML files always win. Provenance is recorded per parameter.
FALLBACKS = {
    "clock_ref_hz": 40_000_000.0,        # params/phy_numerology.yaml (audio_fs_hz * pll_ratio)
    "audio_fs_hz": 48_000.0,
    "pll_ratio": 2500.0 / 3.0,
    "f_s_hz": 9_600_000.0,
    "scs_hz": 37_500.0,
    "fft_n": 256.0,
    "dl_evm_floor_db": -34.0,            # params/link_budget.yaml
    "dl_snr_nominal_db": 42.4,
    "dl_est_nmse_200ns_k0_db": -51.5,
    "dl_sinr_dft_ceiling_db": 33.3,      # LINK-12
    "dl_nmse_gate_db": -33.0,
    "dl_sinr_sr1_gate_db": 30.2,         # LINK-05
    "cfo_steady_state_ppm": 0.01,        # params/reconciliation.yaml CLK items
    "cfo_dcxo_bound_df": 0.25,
    "cfo_acq_bound_df": 0.50,
    "uhf_low_mhz": 614.0,
    "uhf_high_mhz": 698.0,
}
ALIASES = {
    "clock_ref_hz": ["clock_ref_hz", "clk_ref_hz", "ref_clk_hz", "clkin_hz"],
    "f_s_hz": ["f_s", "f_s_hz", "fs_hz", "sample_rate_hz", "phy_sample_rate_hz"],
    "scs_hz": ["scs", "scs_hz", "subcarrier_spacing_hz", "df_hz", "delta_f_hz"],
    "fft_n": ["fft_n", "n_fft", "fft_size"],
}
FILE_PRIORITY = {
    "phy": ["phy_numerology.yaml", "latency_budget.yaml", "link_budget.yaml",
            "system_requirements.yaml", "reconciliation.yaml"],
    "link": ["link_budget.yaml", "system_requirements.yaml", "phy_numerology.yaml",
             "latency_budget.yaml", "reconciliation.yaml"],
    "clk": ["phy_numerology.yaml", "reconciliation.yaml", "latency_budget.yaml",
            "link_budget.yaml", "system_requirements.yaml"],
}
PARAM_GROUP = {
    "clock_ref_hz": "phy", "audio_fs_hz": "phy", "pll_ratio": "phy",
    "f_s_hz": "phy", "scs_hz": "phy", "fft_n": "phy",
    "cfo_steady_state_ppm": "clk", "cfo_dcxo_bound_df": "clk", "cfo_acq_bound_df": "clk",
}

# --------------------------------------------------------------------------
# Minimal YAML-subset reader (stdlib only): nested maps, lists (incl. list of
# maps), flow sequences/mappings of scalars, comments, quoted strings, ints with
# underscores, floats/sci-notation, a/b fractions, block scalars. Not a general
# YAML parser: anchors/aliases/tags/multi-doc are not supported (params files
# are simple key/value trees).
# --------------------------------------------------------------------------

def _strip_comment(line: str) -> str:
    out, quote = [], None
    for i, ch in enumerate(line):
        if quote:
            out.append(ch)
            if ch == quote:
                quote = None
        elif ch in ("'", '"'):
            quote = ch
            out.append(ch)
        elif ch == "#" and (i == 0 or line[i - 1] in " \t"):
            break
        else:
            out.append(ch)
    return "".join(out).rstrip()


def _parse_scalar(s: str):
    s = s.strip()
    if s in ("", "~", "null", "Null", "NULL"):
        return None
    if len(s) >= 2 and s[0] in "'\"" and s[-1] == s[0]:
        return s[1:-1]
    if s.startswith("[") and s.endswith("]"):
        inner = s[1:-1].strip()
        return [_parse_scalar(x) for x in inner.split(",")] if inner else []
    if s.startswith("{") and s.endswith("}"):
        inner = s[1:-1].strip()
        d = {}
        if inner:
            for part in inner.split(","):
                k, _, v = part.partition(":")
                d[k.strip().strip("'\"")] = _parse_scalar(v)
        return d
    low = s.lower()
    if low in ("true", "yes", "on"):
        return True
    if low in ("false", "no", "off"):
        return False
    t = s.replace("_", "")
    m = re.fullmatch(r"([+-]?\d+(?:\.\d+)?)\s*/\s*(\d+(?:\.\d+)?)", t)
    if m:
        return float(m.group(1)) / float(m.group(2))
    try:
        return int(t)
    except ValueError:
        pass
    try:
        return float(t)
    except ValueError:
        return s


def parse_simple_yaml(text: str) -> dict:
    lines = []
    for raw in text.splitlines():
        if "\t" in raw[: len(raw) - len(raw.lstrip())]:
            raw = raw.expandtabs(2)
        line = _strip_comment(raw)
        if not line.strip() or line.strip() in ("---", "..."):
            continue
        indent = len(line) - len(line.lstrip(" "))
        lines.append([indent, line.strip()])

    def parse_block(i: int, indent: int):
        if i < len(lines) and lines[i][1].startswith("- "):
            node = []
            while i < len(lines) and lines[i][0] == indent and lines[i][1].startswith("- "):
                rest = lines[i][1][2:].strip()
                if re.match(r"^[^'\"\[{]+:(\s|$)", rest):
                    lines[i] = [indent + 2, rest]      # "- key: val" -> map item
                    child, i = parse_block(i, indent + 2)
                    node.append(child)
                else:
                    node.append(_parse_scalar(rest))
                    i += 1
            return node, i
        node = {}
        while i < len(lines) and lines[i][0] == indent and not lines[i][1].startswith("- "):
            key, _, rest = lines[i][1].partition(":")
            key = key.strip().strip("'\"")
            rest = rest.strip()
            if rest in ("|", ">", "|-", ">-", "|+", ">+"):
                i += 1
                buf = []
                while i < len(lines) and lines[i][0] > indent:
                    buf.append(lines[i][1])
                    i += 1
                node[key] = "\n".join(buf)
            elif rest:
                node[key] = _parse_scalar(rest)
                i += 1
            elif i + 1 < len(lines) and lines[i + 1][0] > indent:
                child, i = parse_block(i + 1, lines[i + 1][0])
                node[key] = child
            else:
                node[key] = None
                i += 1
        return node, i

    if not lines:
        return {}
    node, _ = parse_block(0, lines[0][0])
    return node if isinstance(node, dict) else {"_root": node}


def _find_key(node, key):
    if isinstance(node, dict):
        if key in node and node[key] is not None:
            return node[key]
        for v in node.values():
            r = _find_key(v, key)
            if r is not None:
                return r
    elif isinstance(node, list):
        for v in node:
            r = _find_key(v, key)
            if r is not None:
                return r
    return None


def _as_number(v):
    if isinstance(v, dict) and "value" in v:
        v = v["value"]
    if isinstance(v, bool):
        return None
    if isinstance(v, (int, float)):
        return float(v)
    if isinstance(v, str):
        s = v.strip().replace("_", "")
        m = re.fullmatch(r"([+-]?\d+(?:\.\d+)?)\s*/\s*(\d+(?:\.\d+)?)", s)
        if m:
            return float(m.group(1)) / float(m.group(2))
        try:
            return float(s)
        except ValueError:
            m = re.match(r"[-+]?\d*\.?\d+(?:[eE][-+]?\d+)?", s)
            return float(m.group(0)) if m else None
    return None


def load_params(params_dir: Path, warnings: list) -> dict:
    """Resolve WMAS parameters from params/*.yaml; task-stated fallbacks last."""
    trees, texts = {}, {}
    for fname in ("phy_numerology.yaml", "latency_budget.yaml", "link_budget.yaml",
                  "system_requirements.yaml", "reconciliation.yaml"):
        p = params_dir / fname
        if p.is_file():
            try:
                txt = p.read_text(encoding="utf-8")
                trees[fname] = parse_simple_yaml(txt)
                texts[fname] = txt
            except Exception as exc:                     # never crash on YAML
                warnings.append(f"could not parse {p}: {exc}; using fallbacks")
        else:
            warnings.append(f"{p} not found; task-stated fallback values used")

    out = {}
    for key, fb in FALLBACKS.items():
        val, src = None, None
        for fname in FILE_PRIORITY[PARAM_GROUP.get(key, "link")]:
            for alias in ALIASES.get(key, [key]):
                if fname in trees:
                    v = _as_number(_find_key(trees[fname], alias))
                    if v is not None:
                        val, src = v, f"params/{fname}:{alias}"
                        break
                    m = re.search(rf"{re.escape(alias)}\s*[:=]\s*"
                                  r"([-+]?\d[\d_]*(?:\.\d+)?(?:[eE][-+]?\d+)?(?:\s*/\s*\d+)?)",
                                  texts[fname])
                    if m:
                        v = _as_number(m.group(1))
                        if v is not None:
                            val, src = v, f"params/{fname}:{alias} (text scan)"
                            break
            if val is not None:
                break
        if val is None:
            val, src = float(fb), "fallback (task-stated repo value; key not found)"
        out[key] = {"value": val, "source": src}

    # Derived cross-checks (repo consistency, not magic numbers).
    fs, n, scs = (out[k]["value"] for k in ("f_s_hz", "fft_n", "scs_hz"))
    if abs(scs - fs / n) > 1.0:
        warnings.append(f"scs={scs} Hz inconsistent with f_s/fft_n={fs/n} Hz")
    ref, afs, ratio = (out[k]["value"] for k in ("clock_ref_hz", "audio_fs_hz", "pll_ratio"))
    if abs(ref - afs * ratio) > 1.0:
        warnings.append(f"clock_ref_hz={ref} inconsistent with audio_fs_hz*pll_ratio={afs*ratio}")
    return out

# --------------------------------------------------------------------------
# Phase-noise integration (analytic, exact for log-linear segments)
# --------------------------------------------------------------------------

def validate_knots(knots) -> list:
    pts = [(float(f), float(l)) for f, l in knots]
    if len(pts) < 2:
        raise ValueError("profile needs >= 2 (offset_hz, dBc/Hz) knots")
    for i, (f, l) in enumerate(pts):
        if not (math.isfinite(f) and math.isfinite(l)) or f <= 0.0:
            raise ValueError(f"knot {i}: offsets must be finite and > 0 Hz")
        if i and f <= pts[i - 1][0]:
            raise ValueError("offsets must be strictly increasing")
    return pts


def _interp_db(f: float, f1: float, l1: float, f2: float, l2: float) -> float:
    return l1 + (l2 - l1) * math.log(f / f1) / math.log(f2 / f1)


def integrate_profile(knots, f_low: float, f_high: float, method: str = "analytic"):
    """DSB phase variance [rad^2] over [f_low, f_high].

    Analytic: on a segment L(f) = L1 + (L2-L1)*log(f/f1)/log(f2/f1), the linear
    density is p(f) = p1*(f/f1)^k with k = (L2-L1)/(10*log10(f2/f1)), hence
        integral p df = p1*f1*expm1((k+1)*ln(b/a))/(k+1)   (k != -1)
                      = p1*f1*ln(b/a)                     (k == -1)
    and variance = 2 * integral (SSB -> DSB).
    Returns (variance_rad2, eff_low_hz, eff_high_hz, clipped_bool).
    """
    pts = validate_knots(knots)
    if f_high <= f_low or f_low <= 0:
        raise ValueError("require 0 < f_low < f_high")
    lo, hi = max(f_low, pts[0][0]), min(f_high, pts[-1][0])
    clipped = (lo > f_low) or (hi < f_high)
    if hi <= lo:
        raise ValueError("integration band does not overlap profile offsets")
    if method == "numeric":
        f = np.geomspace(lo, hi, 20001)
        l = np.interp(np.log10(f), np.log10([p[0] for p in pts]), [p[1] for p in pts])
        p = np.power(10.0, l / 10.0)
        var = 2.0 * float(np.sum(0.5 * (p[1:] + p[:-1]) * np.diff(f)))
        return var, lo, hi, clipped
    var = 0.0
    for (f1, l1), (f2, l2) in zip(pts, pts[1:]):
        a, b = max(lo, f1), min(hi, f2)
        if b <= a:
            continue
        la = _interp_db(a, f1, l1, f2, l2)
        pa = 10.0 ** (la / 10.0)
        k = (l2 - l1) / (10.0 * math.log10(f2 / f1))
        if abs(k + 1.0) < 1e-12:
            seg = pa * a * math.log(b / a)
        else:
            seg = pa * a * math.expm1((k + 1.0) * math.log(b / a)) / (k + 1.0)
        var += 2.0 * seg
    return var, lo, hi, clipped


def scale_knots_db(knots, delta_db: float) -> list:
    return [(f, l + delta_db) for f, l in knots]


def _db(var: float) -> float:
    return 10.0 * math.log10(max(var, 1e-30))


def band_metrics(knots_ref, f_ref, f_car, lo, hi, method="analytic"):
    """Metrics for one band; profile given at f_ref, ideal multiplication to f_car."""
    n = f_car / f_ref
    var_ref, elo, ehi, clipped = integrate_profile(knots_ref, lo, hi, method)
    phi_ref = math.sqrt(var_ref)
    phi_car = phi_ref * n
    t_fs = phi_ref / (2.0 * math.pi * f_ref) * 1e15      # invariant under ideal mult.
    return {
        "band_effective_hz": [elo, ehi],
        "band_clipped": clipped,
        "phi_var_rad2_ref": var_ref,
        "phi_rms_rad_ref": phi_ref,
        "phi_rms_deg_ref": math.degrees(phi_ref),
        "phi_rms_rad_carrier": phi_car,
        "phi_rms_deg_carrier": math.degrees(phi_car),
        "t_jitter_fs_ref": t_fs,
        "t_jitter_fs_carrier": phi_car / (2.0 * math.pi * f_car) * 1e15,
        "evm_pn_db": 20.0 * math.log10(max(phi_car, 1e-15)),
        "evm_pn_exact_db": _db(2.0 * (1.0 - math.exp(-0.5 * phi_car * phi_car))),
    }

# --------------------------------------------------------------------------
# Budget math
# --------------------------------------------------------------------------

def evm_combine_db(evm_db_list) -> float:
    return _db(sum(10.0 ** (e / 10.0) for e in evm_db_list))


def sinr_eff_db(snr_thermal_db: float, evm_total_db: float, nmse_est_db: float) -> float:
    """Exact LINK-05 / LINK-12 formula."""
    return -10.0 * math.log10(10.0 ** (-snr_thermal_db / 10.0)
                              + 10.0 ** (evm_total_db / 10.0)
                              + 10.0 ** (nmse_est_db / 10.0))


def pn_budget_max(evm_floor_db: float, share: float, f_ref: float, f_car: float) -> dict:
    if not (0.0 < share <= 1.0):
        raise ValueError("--evm-share must be in (0, 1]")
    var_pn = share * 10.0 ** (evm_floor_db / 10.0)
    phi_car = math.sqrt(var_pn)
    phi_ref = phi_car * f_ref / f_car
    return {
        "evm_floor_db": evm_floor_db,
        "share": share,
        "evm_pn_max_db": _db(var_pn),
        "phi_max_rad_carrier": phi_car,
        "phi_max_deg_carrier": math.degrees(phi_car),
        "phi_max_rad_ref": phi_ref,
        "phi_max_deg_ref": math.degrees(phi_ref),
        "t_jitter_max_fs": phi_car / (2.0 * math.pi * f_car) * 1e15,
    }


def cfo_report(f_car_hz, scs_hz, ppm, dcxo_df, acq_df) -> dict:
    df_ss = f_car_hz * ppm * 1e-6
    return {
        "steady_state": {"ppm": ppm, "offset_hz": df_ss, "frac_scs": df_ss / scs_hz},
        "dcxo_bound": {"bound_df": dcxo_df, "offset_hz": dcxo_df * scs_hz,
                       "frac_scs": dcxo_df,
                       "ppm_equiv_at_carrier": dcxo_df * scs_hz / f_car_hz * 1e6},
        "acq_bound": {"bound_df": acq_df, "offset_hz": acq_df * scs_hz,
                      "frac_scs": acq_df,
                      "ppm_equiv_at_carrier": acq_df * scs_hz / f_car_hz * 1e6},
    }

# --------------------------------------------------------------------------
# JSON profile I/O
# --------------------------------------------------------------------------

def load_profile_json(path) -> list:
    data = json.loads(Path(path).read_text(encoding="utf-8"))
    if not isinstance(data, list):
        raise ValueError("profile JSON must be [[offset_hz, dbc_hz], ...]")
    for i, item in enumerate(data):
        if not isinstance(item, (list, tuple)) or len(item) != 2:
            raise ValueError(f"knot {i}: expected [offset_hz, dbc_hz]")
    return validate_knots(data)


def dump_profile_json(knots, path) -> None:
    Path(path).write_text(json.dumps([[float(f), float(l)] for f, l in knots], indent=2),
                          encoding="utf-8")


def _jsonable(obj):
    if isinstance(obj, dict):
        return {k: _jsonable(v) for k, v in obj.items()}
    if isinstance(obj, (list, tuple)):
        return [_jsonable(v) for v in obj]
    if isinstance(obj, (np.floating, np.integer)):
        obj = obj.item()
    if isinstance(obj, float) and not math.isfinite(obj):
        return None
    return obj

# --------------------------------------------------------------------------
# Report
# --------------------------------------------------------------------------

def build_report(args) -> dict:
    warnings: list = []
    params_dir = (Path(args.params_dir) if args.params_dir
                  else Path(__file__).resolve().parents[1] / "params")
    par = load_params(params_dir, warnings)
    pv = {k: v["value"] for k, v in par.items()}

    f_ref = pv["clock_ref_hz"]
    f_car = args.carrier_mhz * 1e6
    if not (pv["uhf_low_mhz"] <= args.carrier_mhz <= pv["uhf_high_mhz"]):
        warnings.append(f"carrier {args.carrier_mhz} MHz outside UHF band "
                        f"{pv['uhf_low_mhz']:.0f}-{pv['uhf_high_mhz']:.0f} MHz (CLI override)")
    scs, fs = pv["scs_hz"], pv["f_s_hz"]
    bands = {
        "wideband": (args.f_low_hz, args.f_high_hz),
        "ofdm": (scs / 100.0, fs / 2.0),
        "cpe": (scs / 100.0, scs),
        "ici": (scs, fs / 2.0),
    }

    if args.profile_json:
        knots = load_profile_json(args.profile_json)
        if args.json_domain == "carrier":   # bench LO-referred: undo multiplication
            knots = scale_knots_db(knots, -20.0 * math.log10(f_car / f_ref))
        sel = {f"user_json:{Path(args.profile_json).name}": knots}
    else:
        names = list(PROFILES) if args.profile == "all" else [PROFILE_ALIASES[args.profile]]
        sel = {n: PROFILES[n] for n in names}

    other = {"pa": args.pa_evm_db, "iq": args.iq_evm_db, "quant": args.quant_evm_db}
    other_db = evm_combine_db(list(other.values()))
    budget = pn_budget_max(pv["dl_evm_floor_db"], args.evm_share, f_ref, f_car)
    var_budget = 10.0 ** (pv["dl_evm_floor_db"] / 10.0)
    snr, nmse_dft, nmse_gate = (pv["dl_snr_nominal_db"], pv["dl_est_nmse_200ns_k0_db"],
                                pv["dl_nmse_gate_db"])
    refs = {
        "snr_thermal_db": snr, "nmse_dft_db": nmse_dft, "nmse_gate_db": nmse_gate,
        "link12_ceiling_db_recomputed": sinr_eff_db(snr, pv["dl_evm_floor_db"], nmse_dft),
        "link12_ceiling_db_repo": pv["dl_sinr_dft_ceiling_db"],
        "link05_gate_db_recomputed": sinr_eff_db(snr, pv["dl_evm_floor_db"], nmse_gate),
        "link05_gate_db_repo": pv["dl_sinr_sr1_gate_db"],
    }

    prof_out = {}
    for name, knots in sel.items():
        knots = validate_knots(knots)
        bm = {b: band_metrics(knots, f_ref, f_car, lo, hi) for b, (lo, hi) in bands.items()}
        for b, m in bm.items():
            if m["band_clipped"]:
                warnings.append(f"{name}: {b} band clipped to profile offsets "
                                f"{m['band_effective_hz']} Hz")
        pn_used = bm["ici" if args.cpe_tracking else "ofdm"]["evm_pn_db"]
        evm_tot = evm_combine_db([other["pa"], other["iq"], other["quant"], pn_used])
        sinr = sinr_eff_db(snr, evm_tot, nmse_dft)
        sinr_gate_nmse = sinr_eff_db(snr, evm_tot, nmse_gate)
        share_actual = 10.0 ** (pn_used / 10.0) / var_budget
        prof_out[name] = {
            "knots_dbc_hz_at_ref": knots,
            "bands": bm,
            "evm_pn_used_db": pn_used,
            "evm_total_db": evm_tot,
            "sinr_eff_db": sinr,
            "sinr_eff_with_gate_nmse_db": sinr_gate_nmse,
            "margin_vs_link12_ceiling_db": sinr - refs["link12_ceiling_db_recomputed"],
            "margin_vs_link05_gate_db": sinr - refs["link05_gate_db_recomputed"],
            "pn_share_of_evm_budget": share_actual,
            "pass_evm_share": share_actual <= args.evm_share + 1e-12,
            "pass_evm_floor": evm_tot <= pv["dl_evm_floor_db"] + 1e-9,
        }

    return {
        "tool": "budget_pll_evm", "task": "M3-CLK-1",
        "params": par,
        "carrier_mhz": args.carrier_mhz, "f_ref_hz": f_ref, "f_carrier_hz": f_car,
        "multiplication_db": 20.0 * math.log10(f_car / f_ref),
        "bands_hz": {b: list(v) for b, v in bands.items()},
        "cpe_tracking": args.cpe_tracking,
        "other_evm_db": dict(other, combined_db=other_db),
        "budget": budget,
        "references": refs,
        "profiles": prof_out,
        "cfo": cfo_report(f_car, scs, pv["cfo_steady_state_ppm"],
                          pv["cfo_dcxo_bound_df"], pv["cfo_acq_bound_df"]),
        "warnings": warnings,
    }


def print_report(rep: dict) -> None:
    p = {k: v["value"] for k, v in rep["params"].items()}
    print("M3-CLK-1 PLL phase-noise -> EVM / SINR budget  (Area 1 / RK-8)")
    print(f"  f_ref={rep['f_ref_hz']/1e6:.3f} MHz  f_c={rep['carrier_mhz']:.3f} MHz  "
          f"ideal multiplication +{rep['multiplication_db']:.3f} dB "
          f"(N={rep['f_carrier_hz']/rep['f_ref_hz']:.4f})")
    print(f"  f_s={p['f_s_hz']/1e6:.3f} MHz  scs={p['scs_hz']/1e3:.3f} kHz  fft_n={p['fft_n']:.0f}")
    for b, (lo, hi) in rep["bands_hz"].items():
        print(f"  band {b:8s}: [{lo:g}, {hi:g}] Hz")
    bu = rep["budget"]
    print(f"  EVM floor {bu['evm_floor_db']:.1f} dB; PN share {bu['share']*100:.0f}% -> "
          f"EVM_pn <= {bu['evm_pn_max_db']:.2f} dB -> phi <= {bu['phi_max_deg_carrier']:.4f} deg "
          f"(carrier) / {bu['phi_max_deg_ref']:.5f} deg (ref) -> "
          f"t_jitter <= {bu['t_jitter_max_fs']:.1f} fs")
    oe = rep["other_evm_db"]
    print(f"  other EVM (illustrative): PA {oe['pa']:.1f}, I/Q {oe['iq']:.1f}, "
          f"quant {oe['quant']:.1f} dB -> combined {oe['combined_db']:.2f} dB; "
          f"CPE tracking {'ON' if rep['cpe_tracking'] else 'OFF'}")
    r = rep["references"]
    print(f"  refs: LINK-12 ceiling {r['link12_ceiling_db_recomputed']:.2f} dB "
          f"(repo {r['link12_ceiling_db_repo']:.1f}), LINK-05 gate "
          f"{r['link05_gate_db_recomputed']:.2f} dB (repo {r['link05_gate_db_repo']:.1f})")
    print(f"  {'profile':24s} {'t_j wide[fs]':>12s} {'t_j OFDM[fs]':>12s} "
          f"{'EVMpn OFDM':>10s} {'EVM ICI':>8s} {'EVM tot':>8s} {'SINR':>7s} "
          f"{'mrg ceil':>8s} {'mrg gate':>8s} {'PN share':>9s} {'verdict':>8s}")
    for name, pr in rep["profiles"].items():
        wb, of, ic = pr["bands"]["wideband"], pr["bands"]["ofdm"], pr["bands"]["ici"]
        ok = pr["pass_evm_share"] and pr["pass_evm_floor"]
        print(f"  {name:24s} {wb['t_jitter_fs_ref']:12.1f} {of['t_jitter_fs_ref']:12.1f} "
              f"{of['evm_pn_db']:10.2f} {ic['evm_pn_db']:8.2f} {pr['evm_total_db']:8.2f} "
              f"{pr['sinr_eff_db']:7.2f} {pr['margin_vs_link12_ceiling_db']:8.2f} "
              f"{pr['margin_vs_link05_gate_db']:8.2f} {pr['pn_share_of_evm_budget']*100:8.3f}% "
              f"{'PASS' if ok else 'FAIL':>8s}")
    c = rep["cfo"]
    print(f"  CFO @ {rep['carrier_mhz']:.1f} MHz: steady {c['steady_state']['offset_hz']:.2f} Hz "
          f"({c['steady_state']['frac_scs']:.6f} of scs); "
          f"DCXO bound {c['dcxo_bound']['offset_hz']:.0f} Hz "
          f"({c['dcxo_bound']['ppm_equiv_at_carrier']:.3f} ppm); "
          f"acq bound {c['acq_bound']['offset_hz']:.0f} Hz "
          f"({c['acq_bound']['ppm_equiv_at_carrier']:.3f} ppm)")
    for w in rep["warnings"]:
        print(f"  WARNING: {w}", file=sys.stderr)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(
        description="M3-CLK-1 phase-noise -> EVM/SINR budget (stdlib+numpy)")
    ap.add_argument("--carrier-mhz", type=float, default=650.0,
                    help="UHF carrier in MHz (default 650, per dl_fspl_50m_db note)")
    ap.add_argument("--profile", choices=["option_a", "option_b_raw", "option_b_cleaned", "all"],
                    default="all")
    ap.add_argument("--profile-json", type=str, default=None,
                    help="bench measurement JSON [[offset_hz, dbc_hz], ...] (overrides --profile)")
    ap.add_argument("--json-domain", choices=["ref", "carrier"], default="ref",
                    help="domain of --profile-json: 40 MHz CLKIN (ref, scaled by model) "
                         "or already LO-referred (carrier, no scaling)")
    ap.add_argument("--evm-share", type=float, default=0.25,
                    help="max fraction of EVM-floor variance allowed for phase noise")
    ap.add_argument("--out-json", type=str, default=None)
    ap.add_argument("--params-dir", type=str, default=None)
    ap.add_argument("--f-low-hz", type=float, default=10.0)
    ap.add_argument("--f-high-hz", type=float, default=10.0e6)
    ap.add_argument("--pa-evm-db", type=float, default=DEFAULT_PA_EVM_DB)
    ap.add_argument("--iq-evm-db", type=float, default=DEFAULT_IQ_EVM_DB)
    ap.add_argument("--quant-evm-db", type=float, default=DEFAULT_QUANT_EVM_DB)
    ap.add_argument("--no-cpe-tracking", dest="cpe_tracking", action="store_false",
                    help="disable pilot CPE removal (PN EVM = full OFDM band)")
    ap.add_argument("--fail-on-violation", action="store_true",
                    help="exit 2 if any evaluated profile violates share or EVM floor")
    args = ap.parse_args(argv)
    if not (0.0 < args.evm_share <= 1.0):
        ap.error("--evm-share must be in (0, 1]")
    rep = build_report(args)
    print_report(rep)
    if args.out_json:
        Path(args.out_json).write_text(json.dumps(_jsonable(rep), indent=2) + "\n",
                                       encoding="utf-8")
        print(f"  wrote {args.out_json}")
    if args.fail_on_violation and any(
            not (pr["pass_evm_share"] and pr["pass_evm_floor"])
            for pr in rep["profiles"].values()):
        return 2
    return 0


if __name__ == "__main__":
    sys.exit(main())
