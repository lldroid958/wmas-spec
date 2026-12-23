#!/usr/bin/env python3
"""Unit tests for tools/budget_pll_evm.py (M3-CLK-1, Area 1 / RK-8).

Run from repo root:  python -m unittest discover -s reference/tests -p "test_budget_pll_evm.py" -v
All tests are self-contained (no repo params dependency) and finish in < 3 s.
"""
import json
import math
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tools"))
import budget_pll_evm as bpe  # noqa: E402

F_REF = 40.0e6
F_CAR = 650.0e6
SCS = 37.5e3
FS = 9.6e6


class TestIntegration(unittest.TestCase):
    def test_flat_white_analytic_exact(self):
        # Flat -100 dBc/Hz over exactly 10 kHz: phi = sqrt(2 * 1e-10 * 1e4).
        knots = [(10.0, -100.0), (10010.0, -100.0)]
        expected = math.sqrt(2.0 * 10.0 ** (-100.0 / 10.0) * 1.0e4)
        var, lo, hi, clipped = bpe.integrate_profile(knots, 10.0, 10010.0)
        self.assertFalse(clipped)
        self.assertAlmostEqual(math.sqrt(var), expected, delta=1e-4)   # spec tolerance
        self.assertAlmostEqual(math.sqrt(var), expected, delta=1e-12)  # analytic is exact
        var_n, *_ = bpe.integrate_profile(knots, 10.0, 10010.0, method="numeric")
        self.assertAlmostEqual(math.sqrt(var_n), expected, delta=1e-4)

    def test_sloped_segments_analytic_vs_numeric(self):
        for knots in ([(1e3, -80.0), (1e6, -140.0)],          # k = -2
                      [(100.0, -100.0), (1000.0, -110.0)],   # k = -1 special case
                      [(1e4, -100.0), (1e5, -90.0)]):        # k = +1 (rising)
            va, *_ = bpe.integrate_profile(knots, knots[0][0], knots[-1][0])
            vn, *_ = bpe.integrate_profile(knots, knots[0][0], knots[-1][0], method="numeric")
            self.assertLess(abs(va - vn) / va, 2e-3, msg=f"knots={knots}")
        # k = -1 closed form: var = 2 * p1 * f1 * ln(f2/f1)
        va, *_ = bpe.integrate_profile([(100.0, -100.0), (1000.0, -110.0)], 100.0, 1000.0)
        self.assertAlmostEqual(va, 2.0 * 1e-10 * 100.0 * math.log(10.0), delta=1e-18)

    def test_partial_band_and_clipping(self):
        knots = [(100.0, -100.0), (10000.0, -100.0)]
        var, lo, hi, clipped = bpe.integrate_profile(knots, 10.0, 1e6)
        self.assertTrue(clipped)
        self.assertEqual((lo, hi), (100.0, 10000.0))
        self.assertAlmostEqual(var, 2e-10 * (10000.0 - 100.0), delta=1e-18)


class TestCarrierScaling(unittest.TestCase):
    def test_multiplication_20log10_and_jitter_invariance(self):
        delta = 20.0 * math.log10(F_CAR / F_REF)          # +24.217 dB for 650/40
        scaled = bpe.scale_knots_db(bpe.OPTION_A_CLEAN_XO, delta)
        for (f0, l0), (f1, l1) in zip(bpe.OPTION_A_CLEAN_XO, scaled):
            self.assertEqual(f0, f1)
            self.assertAlmostEqual(l1 - l0, delta, delta=1e-12)
        m = bpe.band_metrics(bpe.OPTION_A_CLEAN_XO, F_REF, F_CAR, 10.0, 10e6)
        self.assertAlmostEqual(m["phi_rms_rad_carrier"] / m["phi_rms_rad_ref"],
                               F_CAR / F_REF, delta=1e-9)
        self.assertAlmostEqual(m["evm_pn_db"] - 20 * math.log10(m["phi_rms_rad_ref"]),
                               delta, delta=1e-9)
        # Absolute time jitter is invariant under ideal multiplication.
        self.assertAlmostEqual(m["t_jitter_fs_ref"], m["t_jitter_fs_carrier"], delta=1e-6)


class TestSinrLinks(unittest.TestCase):
    def test_link05_sr1_gate(self):
        # SNR 42.4 dB, EVM floor -34.0 dB, gate NMSE -33.0 dB -> 30.2 dB (repo).
        self.assertAlmostEqual(bpe.sinr_eff_db(42.4, -34.0, -33.0), 30.2, delta=0.1)

    def test_link12_dft_ceiling(self):
        # SNR 42.4 dB, EVM floor -34.0 dB, DFT NMSE -51.5 dB -> 33.3 dB (repo).
        self.assertAlmostEqual(bpe.sinr_eff_db(42.4, -34.0, -51.5), 33.3, delta=0.1)

    def test_evm_variance_addition(self):
        self.assertAlmostEqual(bpe.evm_combine_db([-34.0, -34.0]), -34.0 + 10 * math.log10(2.0),
                               delta=1e-12)


class TestBudget(unittest.TestCase):
    def test_cleaned_beats_raw(self):
        raw = bpe.band_metrics(bpe.OPTION_B_RAW_FRACN, F_REF, F_CAR, 10.0, 10e6)
        cln = bpe.band_metrics(bpe.OPTION_B_CLEANED, F_REF, F_CAR, 10.0, 10e6)
        self.assertLess(cln["t_jitter_fs_ref"], raw["t_jitter_fs_ref"])
        raw_ici = bpe.band_metrics(bpe.OPTION_B_RAW_FRACN, F_REF, F_CAR, SCS, FS / 2)
        cln_ici = bpe.band_metrics(bpe.OPTION_B_CLEANED, F_REF, F_CAR, SCS, FS / 2)
        self.assertLess(cln_ici["evm_pn_db"], raw_ici["evm_pn_db"])
        self.assertGreater(raw_ici["evm_pn_db"] - cln_ici["evm_pn_db"], 20.0)  # >20 dB gap
        # 25%-share gate: raw fails, cleaned passes.
        lim = bpe.pn_budget_max(-34.0, 0.25, F_REF, F_CAR)["evm_pn_max_db"]
        self.assertGreater(raw_ici["evm_pn_db"], lim)
        self.assertLess(cln_ici["evm_pn_db"], lim)

    def test_budget_maxima_consistency(self):
        for share in (0.25, 0.5):
            b = bpe.pn_budget_max(-34.0, share, F_REF, F_CAR)
            self.assertAlmostEqual(b["evm_pn_max_db"], -34.0 + 10 * math.log10(share), delta=1e-12)
            self.assertAlmostEqual(b["phi_max_rad_carrier"],
                                   math.sqrt(share * 10 ** (-3.4)), delta=1e-15)
            self.assertAlmostEqual(b["phi_max_deg_carrier"],
                                   math.degrees(b["phi_max_rad_carrier"]), delta=1e-12)
            t_ref = b["phi_max_rad_ref"] / (2 * math.pi * F_REF) * 1e15
            self.assertAlmostEqual(b["t_jitter_max_fs"], t_ref, delta=1e-6)


class TestCfo(unittest.TestCase):
    def test_cfo_numbers(self):
        c = bpe.cfo_report(F_CAR, SCS, 0.01, 0.25, 0.50)
        self.assertAlmostEqual(c["steady_state"]["offset_hz"], 6.5, delta=1e-9)
        self.assertAlmostEqual(c["steady_state"]["frac_scs"], 6.5 / 37500.0, delta=1e-12)
        self.assertAlmostEqual(c["dcxo_bound"]["offset_hz"], 9375.0, delta=1e-9)
        self.assertAlmostEqual(c["acq_bound"]["offset_hz"], 18750.0, delta=1e-9)
        self.assertAlmostEqual(c["dcxo_bound"]["ppm_equiv_at_carrier"], 9375.0 / 650.0, delta=1e-9)


class TestJsonAndParams(unittest.TestCase):
    def test_json_roundtrip(self):
        with tempfile.TemporaryDirectory() as td:
            p = Path(td) / "prof.json"
            bpe.dump_profile_json(bpe.OPTION_B_CLEANED, p)
            back = bpe.load_profile_json(p)
            self.assertEqual(back, [(float(f), float(l)) for f, l in bpe.OPTION_B_CLEANED])
            m0 = bpe.band_metrics(bpe.OPTION_B_CLEANED, F_REF, F_CAR, SCS, FS / 2)
            m1 = bpe.band_metrics(back, F_REF, F_CAR, SCS, FS / 2)
            self.assertEqual(m0, m1)

    def test_json_validation(self):
        with tempfile.TemporaryDirectory() as td:
            p = Path(td) / "bad.json"
            for bad in ([[100.0, -100.0]],                       # < 2 knots
                        [[100.0, -100.0], [100.0, -110.0]],      # non-increasing
                        [[0.0, -100.0], [100.0, -110.0]],        # non-positive offset
                        [[100.0, -100.0, 5.0], [1000.0, -110.0]]):  # not a pair
                p.write_text(json.dumps(bad))
                with self.assertRaises(ValueError):
                    bpe.load_profile_json(p)

    def test_yaml_subset_and_param_resolution(self):
        yml = (
            "meta:\n"
            "  audio_fs_hz: 48_000\n"
            "  pll_ratio: 2500/3\n"
            "clock:\n"
            "  clock_ref_hz: 40_000_000  # audio_fs * pll_ratio\n"
            "phy: {f_s: 9_600_000, scs: 37_500, fft_n: 256}\n"
            "checks:\n"
            "  - id: CLK-03\n"
            "    cfo_steady_state_ppm: 0.01\n"
            "  - id: CLK-04\n"
            "    cfo_dcxo_bound_df: 0.25\n"
            "    cfo_acq_bound_df: 0.50\n"
        )
        tree = bpe.parse_simple_yaml(yml)
        self.assertEqual(tree["clock"]["clock_ref_hz"], 40000000)
        self.assertAlmostEqual(tree["meta"]["pll_ratio"], 2500 / 3, delta=1e-9)
        self.assertEqual(tree["phy"]["fft_n"], 256)
        self.assertEqual(tree["checks"][0]["id"], "CLK-03")
        with tempfile.TemporaryDirectory() as td:
            (Path(td) / "phy_numerology.yaml").write_text(yml)
            (Path(td) / "reconciliation.yaml").write_text(yml)
            w = []
            par = bpe.load_params(Path(td), w)
            self.assertEqual(par["clock_ref_hz"]["value"], 40e6)
            self.assertIn("phy_numerology.yaml", par["clock_ref_hz"]["source"])
            self.assertEqual(par["cfo_steady_state_ppm"]["value"], 0.01)
            self.assertIn("phy_numerology.yaml", par["cfo_steady_state_ppm"]["source"])
            # Missing files -> task-stated fallbacks, with provenance + warning.
            w2 = []
            par2 = bpe.load_params(Path(td) / "nonexistent", w2)
            self.assertEqual(par2["dl_evm_floor_db"]["value"], -34.0)
            self.assertIn("fallback", par2["dl_evm_floor_db"]["source"])
            self.assertTrue(w2)


if __name__ == "__main__":
    unittest.main()
