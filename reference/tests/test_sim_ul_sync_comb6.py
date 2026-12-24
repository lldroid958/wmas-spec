"""Unit tests for tools/sim_ul_sync_comb6.py (stdlib unittest + numpy).

Covers: comb-6 map parity vs rtl/ul_sync_est.sv tone_bin and zc90(7) pilots,
zero YAML fallbacks, the UL-SYNC-COMB6 / M2-PHY-1 NMSE + 0-sample integer timing
gate for all 6 mics under two-ray multipath at nominal ul_snr_db and DCXO
pre-lock, the 0..ta_max_samples timing sweep, fractional-timing tracking,
exponential-PDP NMSE, excess-CFO / low-SNR stress FAIL, the pre-lock-edge raw-vs-
corrected ICI finding, determinism, and a CLI JSON/Markdown smoke test.
"""
import json
import os
import subprocess
import sys
import tempfile
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
for p in (ROOT, os.path.join(ROOT, "reference")):
    if p not in sys.path:
        sys.path.insert(0, p)

import numpy as np  # noqa: E402
from wmas_ref import zc_sync as zs  # noqa: E402
import tools.sim_ul_sync_comb6 as sim  # noqa: E402


def _mk(seed=42, trials=40):
    p = sim.ParamStore(ROOT)
    p.require(sim.REQUIRED_PARAMS)
    cfg = sim.build_config(p, seed, trials)
    est = sim.Comb6Estimator(cfg)
    return p, cfg, est


def _scen(cfg, name):
    for sc in sim.scenario_list(cfg):
        if sc.name == name:
            return sc
    raise KeyError(name)


def _run(cfg, est, name, trials, idx=0):
    return sim.run_scenario(_scen(cfg, name), cfg, est, scen_idx=idx, trials=trials)


class ParamTests(unittest.TestCase):
    def test_zero_fallback_count(self):
        p, cfg, _ = _mk()
        self.assertEqual(p.fallback_count, 0)
        self.assertEqual(cfg.fallback_count, 0)

    def test_missing_param_raises(self):
        p = sim.ParamStore(ROOT)
        with self.assertRaises(KeyError):
            p.get("definitely_not_a_real_param_xyz")
        with self.assertRaises(KeyError):
            p.require(("definitely_not_a_real_param_xyz",))

    def test_required_params_present(self):
        p = sim.ParamStore(ROOT)
        p.require(sim.REQUIRED_PARAMS)
        self.assertEqual(p.fallback_count, 0)

    def test_gates_loaded_from_params_not_brief(self):
        p, cfg, _ = _mk()
        self.assertEqual(cfg.nmse_gate_db, float(p.get("ul_sync_nmse_gate_db")))
        self.assertEqual(cfg.ta_max, int(p.get("ta_max_samples")))
        self.assertEqual(cfg.ta_track, int(p.get("ta_tracking_error_samples")))
        self.assertEqual(cfg.ul_snr_db, float(p.get("ul_snr_db")))
        self.assertEqual(cfg.cfo_dcxo_bound_df, float(p.get("cfo_dcxo_bound_df")))
        self.assertEqual(cfg.n_fft, int(p.get("fft_n")))
        self.assertEqual(cfg.f_s, float(p.get("f_s")))
        self.assertEqual(cfg.n_mics, int(p.get("n_mics")))


class CombMapTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.p, cls.cfg, cls.est = _mk()

    def test_comb_map_matches_rtl_tone_bin(self):
        self.assertEqual(sim.comb_map_parity(self.cfg), 0.0)

    def test_union_is_ul_active_bins_and_dc_nulled(self):
        union = set(int(b) for m in range(self.cfg.n_mics) for b in self.est.bins[m])
        self.assertEqual(len(union), self.cfg.ul_active_bins)
        self.assertEqual(len(union), int(self.p.get("ul_active_bins")))
        self.assertNotIn(0, union)
        self.assertEqual(min(union), -90)
        self.assertEqual(max(union), 90)

    def test_thirty_tones_per_mic_spacing_six(self):
        for m in range(self.cfg.n_mics):
            b = self.est.bins[m]
            self.assertEqual(len(b), self.cfg.tones_per_mic)
            self.assertEqual(len(b), int(self.p.get("ul_sync_tones_per_mic")))
            d = np.diff(np.sort(b))
            if m == 0:
                # m=0 skips DC: one 2*comb gap (-6 -> +6), all others comb.
                self.assertEqual(int(np.sum(d == 2 * self.cfg.comb)), 1)
                self.assertTrue(np.all((d == self.cfg.comb) | (d == 2 * self.cfg.comb)))
            else:
                self.assertTrue(np.all(d == self.cfg.comb))
        self.assertEqual(self.cfg.comb_spacing_khz,
                         self.cfg.comb * self.cfg.scs / 1000.0)

    def test_m0_skips_dc_and_pilots_match_zc90(self):
        self.assertNotIn(0, list(self.est.bins[0]))
        ref = np.asarray(zs.zc90_sequence(7)[:self.cfg.tones_per_mic])
        self.assertLess(float(np.max(np.abs(self.est.pilots - ref))), 1e-12)


class NominalGateTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.p, cls.cfg, cls.est = _mk(trials=40)
        cls.row = _run(cls.cfg, cls.est, "nominal_tworay_indep_tau", 40, idx=0)

    def test_all_six_mics_nmse_below_gate(self):
        self.assertEqual(len(self.row["nmse_per_mic_db"]), self.cfg.n_mics)
        for x in self.row["nmse_per_mic_db"]:
            self.assertLess(x, self.cfg.nmse_gate_db)
        self.assertTrue(self.row["nmse_pass"])
        self.assertTrue(self.row["gate_pass"])

    def test_zero_sample_integer_timing_and_tracking(self):
        self.assertEqual(self.row["max_integer_timing_err_samples"], 0)
        self.assertLessEqual(self.row["max_timing_tracking_err_samples"], self.cfg.ta_track)
        self.assertTrue(self.row["timing_pass"])
        self.assertTrue(self.row["int0_pass"])

    def test_cfo_and_snr_estimates_accurate(self):
        self.assertLessEqual(self.row["cfo_rmse_df"], sim.CFO_TOL_DF)
        self.assertLessEqual(self.row["cfo_max_abs_err_df"], 0.05)
        self.assertLessEqual(abs(self.row["snr_mean_err_db"]), sim.SNR_TOL_DB)

    def test_prelock_edge_corrected_passes_raw_fails(self):
        row = _run(self.cfg, self.est, "prelock_edge_pos0.25df", 40, idx=1)
        self.assertLess(row["nmse_worst_mic_db"], self.cfg.nmse_gate_db)
        self.assertTrue(row["gate_pass"])
        # Raw single-pass ICI at the pre-lock edge must FAIL the gate on its own.
        self.assertGreater(row["nmse_raw_worst_mic_db"], self.cfg.nmse_gate_db)
        self.assertEqual(row["max_integer_timing_err_samples"], 0)


class TimingSweepTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.p, cls.cfg, cls.est = _mk(trials=24)

    def test_sweep_zero_to_ta_max_tracks_and_zero_integer_error(self):
        for t in range(self.cfg.ta_max + 1):
            row = _run(self.cfg, self.est, f"timing_sweep_tau{t}", 24, idx=3 + t)
            self.assertLessEqual(row["max_timing_tracking_err_samples"], self.cfg.ta_track,
                                 f"tau={t} tracking")
            self.assertEqual(row["max_integer_timing_err_samples"], 0, f"tau={t} integer")
            self.assertLess(row["nmse_worst_mic_db"], self.cfg.nmse_gate_db, f"tau={t} NMSE")
            self.assertTrue(row["gate_pass"], f"tau={t} gate")


class FractionalAndPdpTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.p, cls.cfg, cls.est = _mk(trials=40)

    def test_fractional_timing_tracks_within_bound(self):
        row = _run(self.cfg, self.est, "fractional_timing", 40, idx=20)
        self.assertLessEqual(row["max_timing_tracking_err_samples"], self.cfg.ta_track)
        self.assertLess(row["nmse_worst_mic_db"], self.cfg.nmse_gate_db)
        self.assertTrue(row["gate_pass"])

    def test_exp_pdp_nmse_below_gate(self):
        row = _run(self.cfg, self.est, "exp_pdp_100ns", 40, idx=21)
        self.assertLess(row["nmse_worst_mic_db"], self.cfg.nmse_gate_db)
        self.assertTrue(row["nmse_pass"])


class StressTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.p, cls.cfg, cls.est = _mk(trials=40)
        cls.nominal = _run(cls.cfg, cls.est, "nominal_tworay_indep_tau", 40, idx=0)

    def test_excess_cfo_degrades_and_fails_gate(self):
        row = _run(self.cfg, self.est, "stress_cfo_0.6df", 40, idx=22)
        self.assertFalse(row["gate_pass"])
        self.assertFalse(row["nmse_pass"])
        self.assertGreater(row["nmse_worst_mic_db"], self.cfg.nmse_gate_db)
        self.assertGreater(row["nmse_raw_worst_mic_db"],
                           self.nominal["nmse_raw_worst_mic_db"] + 10.0)
        self.assertEqual(row["verdict"], "PASS")  # failed the gate exactly as expected

    def test_low_snr_stress_fails_gate(self):
        row = _run(self.cfg, self.est, "stress_snr_15db", 40, idx=23)
        self.assertFalse(row["gate_pass"])
        self.assertGreater(row["nmse_worst_mic_db"], self.cfg.nmse_gate_db)

    def test_beyond_prelock_raw_degrades(self):
        row = _run(self.cfg, self.est, "beyond_prelock_0.45df", 40, idx=24)
        self.assertGreater(row["nmse_raw_worst_mic_db"],
                           self.nominal["nmse_raw_worst_mic_db"] + 10.0)


class DeterminismTests(unittest.TestCase):
    def test_same_seed_identical_rows(self):
        _, cfg, est = _mk(seed=42, trials=12)
        r1 = _run(cfg, est, "nominal_tworay_indep_tau", 12, idx=5)
        r2 = _run(cfg, est, "nominal_tworay_indep_tau", 12, idx=5)
        self.assertEqual(r1, r2)

    def test_different_seed_differs(self):
        _, ca, ea = _mk(seed=42, trials=12)
        _, cb, eb = _mk(seed=43, trials=12)
        ra = _run(ca, ea, "nominal_tworay_indep_tau", 12, idx=5)
        rb = _run(cb, eb, "nominal_tworay_indep_tau", 12, idx=5)
        self.assertNotEqual(ra["nmse_worst_mic_db"], rb["nmse_worst_mic_db"])


class CliSmokeTests(unittest.TestCase):
    def test_cli_writes_json_and_md(self):
        p = sim.ParamStore(ROOT)
        gate = float(p.get("ul_sync_nmse_gate_db"))
        with tempfile.TemporaryDirectory() as td:
            jp = os.path.join(td, "report.json")
            mp = os.path.join(td, "report.md")
            r = subprocess.run(
                [sys.executable, "tools/sim_ul_sync_comb6.py",
                 "--trials", "8", "--seed", "7", "--out-json", jp, "--out-md", mp],
                cwd=ROOT, capture_output=True, text=True)
            self.assertEqual(r.returncode, 0, r.stderr)
            self.assertTrue(os.path.exists(jp))
            self.assertTrue(os.path.exists(mp))
            with open(jp, encoding="utf-8") as f:
                payload = json.load(f)
            for key in ("tool", "gate_ids", "fallback_count", "yaml_fallbacks",
                        "gates", "rows", "summary", "param_provenance",
                        "brief_discrepancies", "assumptions", "reuse", "numerology"):
                self.assertIn(key, payload)
            self.assertEqual(payload["fallback_count"], 0)
            self.assertEqual(payload["yaml_fallbacks"], 0)
            self.assertIn("UL-SYNC-COMB6", payload["gate_ids"])
            self.assertIn("M2-PHY-1", payload["gate_ids"])
            self.assertEqual(payload["gates"]["ul_sync_nmse_gate_db"], gate)
            self.assertTrue(payload["summary"]["overall_pass"])
            self.assertTrue(payload["summary"]["in_gate_pass"])
            self.assertTrue(payload["summary"]["stress_fail_as_expected"])
            self.assertGreater(len(payload["rows"]), 0)
            stress = [x for x in payload["rows"] if x["region"] == "stress"]
            self.assertTrue(stress and all(not x["gate_pass"] for x in stress))
            in_gate = [x for x in payload["rows"] if x["region"] == "in_gate"]
            self.assertTrue(in_gate and all(x["gate_pass"] for x in in_gate))
            with open(mp, encoding="utf-8") as f:
                md = f.read()
            for token in ("UL-SYNC-COMB6", "M2-PHY-1", "fallback_count=0", str(gate), "Assumptions"):
                self.assertIn(token, md)


if __name__ == "__main__":
    unittest.main()
