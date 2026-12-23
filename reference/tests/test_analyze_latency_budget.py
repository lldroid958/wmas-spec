"""Unit tests for tools/analyze_latency_budget.py (Area 5 + GAP-5 / LAT-16).

Run from the repo root:
    python -m unittest reference/tests/test_analyze_latency_budget.py -v

All expected numbers below are derived from params/*.yaml on main
(latency_budget, phy_numerology, codec_cmfb) and eco/BACKLOG.adoc
(GAP-5, Area 4, Area 5); no non-repo estimate is asserted as fact.
"""
import json
import os
import subprocess
import sys
import tempfile
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
REF_DIR = os.path.dirname(HERE)
ROOT = os.path.dirname(REF_DIR)
sys.path.insert(0, REF_DIR)
sys.path.insert(0, ROOT)

from tools import analyze_latency_budget as alb  # noqa: E402

REQUIRED_REPORT_KEYS = (
    "schema", "generated_by", "loader", "fallback_count", "params_files",
    "param_count", "repo_sources", "assumptions", "limit_ms",
    "mic_out_candidates_ms", "radio_airtime", "tdd_alignment",
    "halfband_bridge", "codec_cmfb_crosscheck", "stage_breakdown",
    "gap5_baseline", "gap5_sweep", "sensitivity_bounds", "lat_checks",
)

REQUIRED_SWEEP_KEYS = (
    "stage_out_mic_spec_ms", "total_mic_spec_ms", "free_mic_spec_026_ms",
    "margin_ms", "free_margin_ms", "limit_pass", "free_limit_pass",
    "lat15_expr_value_ms", "lat15_lockstep_expect_ms", "lat15_lockstep_pass",
    "lat15_frozen_expect_ms", "lat15_frozen_pass",
    "lat16_value_ms", "lat16_pass",
    "lat17_expr_value_ms", "lat17_lockstep_expect_ms", "lat17_pass",
)


class LatencyAnalyzerTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.params, cls.meta = alb.load_strict_params(ROOT)
        cls.report = alb.build_report(cls.params, cls.meta,
                                      alb.DEFAULT_MIC_OUT_CANDIDATES_MS)

    # ---- loader contract -------------------------------------------------
    def test_zero_fallback_loader(self):
        self.assertEqual(self.meta["fallback_count"], 0)
        self.assertEqual(self.meta["loader"], "tools.params.load_params")
        for fn in alb.REQUIRED_FILES:
            self.assertIn(fn, self.meta["params_files"])
        self.assertEqual(self.report["fallback_count"], 0)

    def test_strict_missing_param_raises(self):
        with self.assertRaises(alb.MissingParamError):
            alb.pv({}, "limit_ms")

    # ---- DL/UL airtime (B §2/§3, A §4.1) ----------------------------------
    def test_dl_airtime_exact(self):
        dl = self.report["radio_airtime"]["dl"]
        p = self.params
        self.assertAlmostEqual(dl["data_us"], 230.00, delta=1e-9)
        self.assertAlmostEqual(dl["slot_us"], 258.75, delta=1e-9)
        self.assertAlmostEqual(
            dl["data_us"], p["n_sym_dl_data"]["value"] * p["sym_period_us"]["value"],
            delta=1e-9)
        self.assertAlmostEqual(dl["slot_us"], p["dl_slot_us"]["value"], delta=1e-9)
        self.assertAlmostEqual(dl["data_ms"], p["dl_airtime_ms"]["value"], delta=5e-4)

    def test_ul_airtime_exact(self):
        ul = self.report["radio_airtime"]["ul"]
        p = self.params
        self.assertAlmostEqual(ul["data_us"], 143.75, delta=1e-9)
        self.assertAlmostEqual(ul["slot_us"], 172.50, delta=1e-9)
        self.assertAlmostEqual(
            ul["data_us"], p["n_sym_ul_data"]["value"] * p["sym_period_us"]["value"],
            delta=1e-9)
        self.assertAlmostEqual(ul["slot_us"], p["ul_slot_us"]["value"], delta=1e-9)

    def test_tdd_alignment_bounds(self):
        a = self.report["tdd_alignment"]
        self.assertEqual(a["phase_locked_wait_ms"], 0.0)
        self.assertEqual(a["free_running_wait_min_ms"], 0.0)
        self.assertAlmostEqual(a["free_running_wait_max_ms"],
                               self.params["superframe_us"]["value"] / 1000.0,
                               delta=1e-9)
        self.assertAlmostEqual(a["free_running_wait_max_ms"], 0.500, delta=1e-9)
        self.assertAlmostEqual(a["asrc_penalty_ms"],
                               self.params["asrc_penalty"]["value"], delta=1e-9)
        # ASSUMPTION (mirrors analyzer): uniform phase offset -> mean 0.250 ms.
        self.assertAlmostEqual(a["free_running_wait_mean_ms"], 0.250, delta=1e-9)

    # ---- Area-4 96 kHz half-band bridge -----------------------------------
    def test_bridge_group_delay_exact(self):
        b = self.report["halfband_bridge"]
        self.assertEqual(b["taps"], 47)
        self.assertEqual(b["fs_hz"], 96000.0)
        self.assertAlmostEqual(b["group_delay_samples_one_way"], 23.0, delta=1e-9)
        self.assertAlmostEqual(b["one_way_ms"], 23.0 / 96000.0 * 1000.0, delta=1e-9)
        self.assertAlmostEqual(b["round_trip_ms"], 46.0 / 96000.0 * 1000.0, delta=1e-9)

    def test_fast_iem_plus_bridge_under_limit(self):
        b = self.report["halfband_bridge"]
        limit = self.params["limit_ms"]["value"]
        self.assertEqual(limit, 3.00)
        scen = {s["name"]: s for s in b["scenarios"]}
        one = scen["fast IEM + one-way bridge"]
        rnd = scen["fast IEM + round-trip bridge"]
        self.assertAlmostEqual(one["total_ms"],
                               2.16 + 23.0 / 96000.0 * 1000.0, delta=1e-9)
        self.assertAlmostEqual(rnd["total_ms"],
                               2.16 + 46.0 / 96000.0 * 1000.0, delta=1e-9)
        self.assertLess(one["total_ms"], limit)
        self.assertLess(rnd["total_ms"], limit)
        self.assertTrue(one["pass"])
        self.assertTrue(rnd["pass"])
        # Informational: the spec-allowance IEM path + round-trip bridge does NOT fit.
        spec_rnd = scen["spec IEM + round-trip bridge"]
        self.assertGreater(spec_rnd["total_ms"], limit)
        self.assertFalse(spec_rnd["pass"])

    def test_option_c_spec_paths_exceed_limit(self):
        a = self.report["tdd_alignment"]
        limit = self.params["limit_ms"]["value"]
        self.assertAlmostEqual(a["published_free_totals_ms"]["free_iem_spec_026"],
                               3.32, delta=1e-9)
        self.assertAlmostEqual(a["published_free_totals_ms"]["free_mic_spec_026"],
                               3.17, delta=1e-9)
        self.assertGreater(a["published_free_totals_ms"]["free_iem_spec_026"], limit)
        self.assertGreater(a["published_free_totals_ms"]["free_mic_spec_026"], limit)
        self.assertTrue(a["option_c_spec_paths_exceed_limit"]["free_iem_spec_026"])
        self.assertTrue(a["option_c_spec_paths_exceed_limit"]["free_mic_spec_026"])
        row = next(r for r in self.report["gap5_sweep"]
                   if abs(r["stage_out_mic_spec_ms"] - 0.120) < 1e-12)
        self.assertGreater(row["free_mic_spec_026_ms"], limit)
        self.assertFalse(row["free_limit_pass"])

    # ---- GAP-5 baseline (LAT-16 known issue) -------------------------------
    def test_gap5_baseline_implied_negative(self):
        base = self.report["gap5_baseline"]
        self.assertAlmostEqual(base["shared_stages_spec_ms"], 2.698, delta=1e-9)
        self.assertAlmostEqual(base["implied_stage_out_mic_spec_ms"], -0.028, delta=1e-4)
        self.assertLess(base["implied_stage_out_mic_spec_ms"], 0.0)
        self.assertFalse(base["lat16_pass"])
        self.assertTrue(base["lat16_known_issue"])
        self.assertTrue(base["lat15_baseline"]["pass"])  # frozen 2.67 + 0.50 == 3.17

    def test_gap5_root_cause_identity(self):
        rc = self.report["gap5_baseline"]["root_cause"]
        self.assertAlmostEqual(rc["cross_column_identity_ms"], 2.670, delta=1e-9)
        self.assertAlmostEqual(rc["fast_out_delta_ms"], -0.150, delta=1e-9)
        self.assertTrue(rc["matches_published_total_mic_spec"])
        lat13 = next(c for c in self.report["stage_breakdown"]["checks"]
                     if c["id"] == "LAT-13")
        self.assertTrue(lat13["pass"])
        self.assertAlmostEqual(lat13["value"], 2.010, delta=1e-9)

    # ---- GAP-5 ECO candidate sweep -----------------------------------------
    def test_gap5_candidate_0120(self):
        row = next(r for r in self.report["gap5_sweep"]
                   if abs(r["stage_out_mic_spec_ms"] - 0.120) < 1e-12)
        for key in REQUIRED_SWEEP_KEYS:
            self.assertIn(key, row)
        self.assertAlmostEqual(row["total_mic_spec_ms"], 2.818, delta=1e-9)
        self.assertAlmostEqual(row["free_mic_spec_026_ms"], 3.318, delta=1e-9)
        self.assertAlmostEqual(row["margin_ms"], 0.182, delta=1e-9)
        self.assertAlmostEqual(row["lat16_value_ms"], 0.120, delta=1e-9)
        self.assertGreaterEqual(row["lat16_value_ms"], 0.0)
        self.assertTrue(row["lat16_pass"])
        self.assertTrue(row["lat17_pass"])
        self.assertTrue(row["lat15_lockstep_pass"])
        self.assertFalse(row["lat15_frozen_pass"])  # 3.318 != frozen 3.17: update in lockstep
        self.assertTrue(row["limit_pass"])

    def test_gap5_all_default_candidates(self):
        self.assertEqual(list(alb.DEFAULT_MIC_OUT_CANDIDATES_MS), [0.012, 0.060, 0.120])
        self.assertEqual(len(self.report["gap5_sweep"]), 3)
        for c, row in zip(alb.DEFAULT_MIC_OUT_CANDIDATES_MS, self.report["gap5_sweep"]):
            self.assertAlmostEqual(row["total_mic_spec_ms"], 2.698 + c, delta=1e-9)
            self.assertAlmostEqual(row["free_mic_spec_026_ms"],
                                   row["total_mic_spec_ms"] + 0.50, delta=1e-9)
            self.assertTrue(row["lat16_pass"])
            self.assertTrue(row["limit_pass"])
            self.assertFalse(row["free_limit_pass"])
            self.assertFalse(row["lat15_frozen_pass"])

    def test_gap5_negative_candidate_reproduces_baseline(self):
        row = alb.gap5_sweep(self.params, [-0.028])[0]
        self.assertAlmostEqual(row["total_mic_spec_ms"], 2.67, delta=1e-9)
        self.assertFalse(row["lat16_pass"])

    def test_sensitivity_bounds(self):
        b = self.report["sensitivity_bounds"]
        self.assertEqual(b["lat16_min_stage_out_mic_spec_ms"], 0.0)
        self.assertAlmostEqual(b["limit_max_stage_out_mic_spec_ms"], 0.302, delta=1e-9)
        self.assertAlmostEqual(b["option_c_free_total_at_zero_ms"], 3.198, delta=1e-9)
        self.assertTrue(b["option_c_exceeds_limit_for_all_nonneg_ms"])

    # ---- codec CMFB vs bridge (two different '47's) -------------------------
    def test_codec_cmfb_crosscheck(self):
        cc = self.report["codec_cmfb_crosscheck"]
        self.assertAlmostEqual(cc["cmfb_delay_recomputed_ms"],
                               47.0 / 48000.0 * 1000.0, delta=1e-9)
        self.assertTrue(cc["cmfb02_round3_pass"])
        self.assertTrue(cc["lat03"]["pass"])
        self.assertAlmostEqual(cc["cmfb_group_delay_samples"], 47.0, delta=1e-9)
        self.assertNotEqual(cc["cmfb_group_delay_samples"],
                            self.report["halfband_bridge"]["group_delay_samples_one_way"])

    def test_lat_checks_reproduced(self):
        checks = {c["id"]: c for c in self.report["lat_checks"]}
        for cid in ("LAT-01", "LAT-02", "LAT-03", "LAT-04", "LAT-05", "LAT-06",
                    "LAT-13", "LAT-15", "LAT-16"):
            self.assertIn(cid, checks)
        for cid, c in checks.items():
            if cid == "LAT-16":
                self.assertFalse(c["pass"])  # baseline known issue, reported not fixed
            else:
                self.assertTrue(c["pass"], msg=f"{cid}: {c}")


class LatencyArtifactTests(unittest.TestCase):
    def _run_cli(self, out_json, out_md, candidates=None):
        cmd = [sys.executable, os.path.join(ROOT, "tools", "analyze_latency_budget.py"),
               "--out-json", out_json, "--out-md", out_md]
        if candidates is not None:
            cmd += ["--mic-out-candidates", candidates]
        return subprocess.run(cmd, cwd=ROOT, capture_output=True, text=True)

    def test_cli_json_md_schema_and_determinism(self):
        with tempfile.TemporaryDirectory() as td:
            j1 = os.path.join(td, "r1.json")
            m1 = os.path.join(td, "r1.md")
            j2 = os.path.join(td, "r2.json")
            m2 = os.path.join(td, "r2.md")
            r1 = self._run_cli(j1, m1, "0.012,0.060,0.120,0.200")
            self.assertEqual(r1.returncode, 0, msg=r1.stderr)
            with open(j1, encoding="utf-8") as fh:
                doc = json.load(fh)
            for key in REQUIRED_REPORT_KEYS:
                self.assertIn(key, doc)
            self.assertEqual(doc["fallback_count"], 0)
            self.assertEqual(doc["schema"], "wmas.latency_gap5.v1")
            self.assertEqual(len(doc["gap5_sweep"]), 4)
            last = doc["gap5_sweep"][-1]
            self.assertAlmostEqual(last["stage_out_mic_spec_ms"], 0.200, delta=1e-9)
            self.assertAlmostEqual(last["total_mic_spec_ms"], 2.898, delta=1e-9)
            self.assertAlmostEqual(last["margin_ms"], 0.102, delta=1e-9)
            with open(m1, encoding="utf-8") as fh:
                md = fh.read()
            for token in ("GAP-5", "LAT-16", "LAT-17", "2.818", "3.318",
                          "fallback_count = 0", "230.00", "143.75", "powershell"):
                self.assertIn(token, md)
            self.assertIn(chr(96) * 3, md)  # fenced reproduce block
            # Determinism: identical args -> byte-identical artifacts.
            r2 = self._run_cli(j2, m2, "0.012,0.060,0.120,0.200")
            self.assertEqual(r2.returncode, 0, msg=r2.stderr)
            with open(j1, "rb") as f1, open(j2, "rb") as f2:
                self.assertEqual(f1.read(), f2.read())
            with open(m1, "rb") as f1, open(m2, "rb") as f2:
                self.assertEqual(f1.read(), f2.read())

    def test_cli_default_candidates(self):
        with tempfile.TemporaryDirectory() as td:
            j = os.path.join(td, "d.json")
            m = os.path.join(td, "d.md")
            r = self._run_cli(j, m)
            self.assertEqual(r.returncode, 0, msg=r.stderr)
            with open(j, encoding="utf-8") as fh:
                doc = json.load(fh)
            self.assertEqual(doc["mic_out_candidates_ms"], [0.012, 0.060, 0.120])
            self.assertEqual(doc["fallback_count"], 0)
            self.assertEqual(len(doc["gap5_sweep"]), 3)


if __name__ == "__main__":
    unittest.main()
