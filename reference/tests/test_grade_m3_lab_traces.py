"""Unit and integration tests for tools/grade_m3_lab_traces.py (stdlib unittest + numpy).

Covers: strict zero-fallback YAML loading, complete happy-path M3-RF-1 / M3-CLK-1 /
M3-LAT-2 PASS report, INCOMPLETE roll-up when CSV groups are omitted, exact boundary
PASS/FAIL checks across every sub-gate (PER/SR-1/SR-3, D2 venue, D6 PA ACLR, Regime 1
turnaround, strict < 1 dB 2.4 GHz desense, optional C6 outage, Option C clock ban,
elastic buffer excursion, LAT-2 <= 3.00 ms, GAP-5/LAT-16 calculation), malformed CSV
rejection, determinism, and CLI exit codes (0 / 1 / 2).
"""
import csv
import json
import os
import shutil
import subprocess
import sys
import tempfile
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
if ROOT not in sys.path:
    sys.path.insert(0, ROOT)

from tools import grade_m3_lab_traces as gr  # noqa: E402


def _write_csv(path, headers, rows):
    with open(path, "w", encoding="utf-8", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(headers)
        w.writerows(rows)


def _write_passing_suite(td):
    paths = {}
    paths["per_csv"] = os.path.join(td, "per.csv")
    _write_csv(
        paths["per_csv"],
        gr.PER_CSV_COLS,
        [
            ["awgn", "10pair", 16.0, 15.9, "-inf", 1e-3, 1e-2, 10000, 100],
            ["awgn", "10pair", 18.0, 17.9, "-inf", 1e-4, 1e-3, 10000, 10],
            # d_eff = 5.0 -> slope = -0.5 dec/dB: at 23 dB PER=1e-2, at 27 dB PER=1e-4 -> at 33.3 dB ~7e-8 < 1e-7
            ["multipath", "10pair", 23.5, 23.0, -40.0, 1e-3, 1e-2, 10000, 100],
            ["multipath", "10pair", 27.5, 27.0, -42.0, 1e-5, 1e-4, 100000, 10],
            ["multipath_shadow", "10pair", 23.5, 23.0, -36.0, 1e-3, 1e-2, 10000, 100],
            ["multipath_shadow", "10pair", 27.5, 27.0, -38.0, 1e-5, 1e-4, 100000, 10],
        ],
    )
    paths["venue_csv"] = os.path.join(td, "venue.csv")
    _write_csv(
        paths["venue_csv"],
        gr.VENUE_CSV_COLS,
        [
            ["theater_a", "L1", 650.0, 140.0, 1428.5, 0.995],
            ["arena_b", "L2", 618.0, 200.0, 150.0, 0.990],  # exact gate bounds + RK-7 advisory
        ],
    )
    paths["aclr_csv"] = os.path.join(td, "aclr.csv")
    _write_csv(
        paths["aclr_csv"],
        gr.ACLR_CSV_COLS,
        [
            [650.0, 17.0, 19.15, 8.0, 8.0, 48.0, 45.0, "true"],   # exact 3.0 dB margin
            [650.0, 16.5, 18.65, -8.0, 8.0, 49.5, 45.0, "true"],
        ],
    )
    paths["turnaround_csv"] = os.path.join(td, "turnaround.csv")
    _write_csv(
        paths["turnaround_csv"],
        gr.TURNAROUND_CSV_COLS,
        [
            ["T1", 1, 20.0, 25.0, 650.0, "true"],   # exact 25.0 us ceiling
            ["T2", 2, 100.0, 100.0, 666.0, "false"],  # Regime 2 not gated on 25 us
        ],
    )
    paths["coex_csv"] = os.path.join(td, "coex.csv")
    _write_csv(
        paths["coex_csv"],
        gr.COEX_CSV_COLS,
        [
            ["C1", "beltpack", "true", 650.0, "2.4-B/ch5", 18.0, 0.99, -98.6],
            ["C2", "mic", "false", 618.0, "2.4-B/ch6", 20.0, 4.5, -95.0],  # blanking OFF baseline
        ],
    )
    paths["outage_csv"] = os.path.join(td, "outage.csv")
    _write_csv(
        paths["outage_csv"],
        gr.OUTAGE_CSV_COLS,
        [
            ["S1", 50.0, 1.5, 1.0, "shadowing"],
            ["S2", 50.0, 3.0, 1.0, "interference"],  # 1 event > 2 ms in 2 show-hours = 0.5/h <= 1
        ],
    )
    paths["clk_csv"] = os.path.join(td, "clk.csv")
    _write_csv(
        paths["clk_csv"],
        gr.CLK_CSV_COLS,
        [
            [0, 0.0, "B", 40000000.0, 10.0, 0.002, 1.0, 0, 180.0],
            [1, 1800.0, "B", 40000000.1, 15.0, 0.003, 1.4, 0, 210.0],
            [2, 3600.0, "B", 39999999.9, -8.0, -0.002, 1.1, 0, 195.0],
        ],
    )
    paths["lat_csv"] = os.path.join(td, "lat.csv")
    _write_csv(
        paths["lat_csv"],
        gr.LAT_CSV_COLS,
        [
            ["iem", "spec", 0.250, 1.458, 0.230, 0.250, 0.250, 0.000, 0.260, 0.122, 2.820],
            ["mic", "spec", 0.250, 1.458, 0.230, 0.250, 0.250, 0.000, 0.260, 0.120, 2.818],
            ["iem", "fast", 0.200, 1.458, 0.230, 0.020, 0.035, 0.005, 0.050, 0.162, 2.160],
            ["mic", "fast", 0.200, 1.458, 0.230, 0.020, 0.035, 0.005, 0.050, 0.012, 2.010],
        ],
    )
    return paths


class ParamAndHappyPathTests(unittest.TestCase):
    def test_zero_fallback_and_complete_pass(self):
        with tempfile.TemporaryDirectory() as td:
            paths = _write_passing_suite(td)
            rep = gr.grade_all(root=ROOT, **paths)
            self.assertEqual(rep["fallback_count"], 0)
            self.assertEqual(rep["overall_verdict"], "PASS")
            self.assertEqual(rep["gates"]["M3-RF-1"]["verdict"], "PASS")
            self.assertEqual(rep["gates"]["M3-CLK-1"]["verdict"], "PASS")
            self.assertEqual(rep["gates"]["M3-LAT-2"]["verdict"], "PASS")
            self.assertEqual(rep["gates"]["M3-RF-1"]["subgates"]["d2_venue"]["rk7_advisory_count"], 1)
            self.assertEqual(rep["gates"]["M3-CLK-1"]["pll_ratio_exact"], "2500/3")
            g5 = rep["gates"]["M3-LAT-2"]["gap5_mic_spec_allowance"]
            self.assertAlmostEqual(g5["published_implied_stage_out_mic_spec_ms"], -0.028, places=6)
            self.assertFalse(g5["baseline_lat16_pass"])
            self.assertAlmostEqual(g5["recomputed_total_mic_spec_ms"], 2.818, places=6)
            self.assertTrue(g5["recomputed_lat16_pass"])
            self.assertTrue(g5["lat17_pass"])
            # Determinism
            rep2 = gr.grade_all(root=ROOT, **paths)
            self.assertEqual(json.dumps(rep, sort_keys=True), json.dumps(rep2, sort_keys=True))

    def test_missing_inputs_yield_incomplete_not_pass(self):
        rep = gr.grade_all(root=ROOT)
        self.assertEqual(rep["fallback_count"], 0)
        self.assertEqual(rep["overall_verdict"], "INCOMPLETE")
        self.assertEqual(rep["gates"]["M3-RF-1"]["verdict"], "INCOMPLETE")
        self.assertEqual(rep["gates"]["M3-RF-1"]["subgates"]["c6_outage"]["verdict"], "NOT_PROVIDED")
        rep_c6 = gr.grade_all(root=ROOT, require_c6=True)
        self.assertEqual(rep_c6["gates"]["M3-RF-1"]["subgates"]["c6_outage"]["verdict"], "INCOMPLETE")

    def test_missing_param_raises(self):
        p = gr.StrictParamStore(ROOT)
        with self.assertRaises(KeyError):
            p.get("definitely_not_a_real_m3_param")
        self.assertEqual(p.fallback_count, 1)

    def test_missing_yaml_file_raises(self):
        with tempfile.TemporaryDirectory() as td:
            pdir = os.path.join(td, "params")
            os.makedirs(pdir)
            for fn in gr.REQUIRED_FILES:
                if fn == "verif_gates.yaml":
                    continue
                shutil.copy(os.path.join(ROOT, "params", fn), os.path.join(pdir, fn))
            with self.assertRaises(KeyError):
                gr.StrictParamStore(td)


class BoundaryFailureTests(unittest.TestCase):
    def test_per_boundaries(self):
        with tempfile.TemporaryDirectory() as td:
            # Missing regime -> INCOMPLETE
            p_miss = os.path.join(td, "per_miss.csv")
            _write_csv(p_miss, gr.PER_CSV_COLS, [
                ["awgn", "10pair", 18.0, 17.9, "-inf", 1e-4, 1e-3, 10000, 10],
                ["multipath", "10pair", 23.5, 23.0, -40.0, 1e-3, 1e-2, 10000, 100],
                ["multipath", "10pair", 27.5, 27.0, -42.0, 1e-5, 1e-4, 100000, 10],
            ])
            p = gr.StrictParamStore(ROOT)
            self.assertEqual(gr.grade_per_csv(p_miss, p)["verdict"], "INCOMPLETE")

            # SR-1 NMSE violation (-32.9 > -33.0) -> FAIL
            p_nmse = os.path.join(td, "per_nmse.csv")
            _write_csv(p_nmse, gr.PER_CSV_COLS, [
                ["awgn", "10pair", 18.0, 17.9, "-inf", 1e-4, 1e-3, 10000, 10],
                ["multipath", "10pair", 23.5, 23.0, -32.9, 1e-3, 1e-2, 10000, 100],
                ["multipath", "10pair", 27.5, 27.0, -42.0, 1e-5, 1e-4, 100000, 10],
                ["multipath_shadow", "10pair", 23.5, 23.0, -38.0, 1e-3, 1e-2, 10000, 100],
                ["multipath_shadow", "10pair", 27.5, 27.0, -38.0, 1e-5, 1e-4, 100000, 10],
            ])
            self.assertEqual(gr.grade_per_csv(p_nmse, p)["verdict"], "FAIL")

            # Shallow d_eff slope extrapolating > 1e-7 -> FAIL
            p_slope = os.path.join(td, "per_slope.csv")
            _write_csv(p_slope, gr.PER_CSV_COLS, [
                ["awgn", "10pair", 18.0, 17.9, "-inf", 1e-4, 1e-3, 10000, 10],
                ["multipath", "10pair", 20.0, 20.0, -40.0, 1e-3, 1e-2, 10000, 100],
                ["multipath", "10pair", 30.0, 30.0, -40.0, 1e-4, 1e-3, 10000, 10],
                ["multipath_shadow", "10pair", 23.5, 23.0, -38.0, 1e-3, 1e-2, 10000, 100],
                ["multipath_shadow", "10pair", 27.5, 27.0, -38.0, 1e-5, 1e-4, 100000, 10],
            ])
            self.assertEqual(gr.grade_per_csv(p_slope, p)["verdict"], "FAIL")

    def test_venue_aclr_turnaround_coex_outage_boundaries(self):
        p = gr.StrictParamStore(ROOT)
        with tempfile.TemporaryDirectory() as td:
            v = os.path.join(td, "v.csv")
            _write_csv(v, gr.VENUE_CSV_COLS, [["v1", "L1", 650.0, 200.1, 150.0, 0.995]])
            self.assertEqual(gr.grade_venue_csv(v, p)["verdict"], "FAIL")
            _write_csv(v, gr.VENUE_CSV_COLS, [["v1", "L1", 650.0, 150.0, 149.9, 0.995]])
            self.assertEqual(gr.grade_venue_csv(v, p)["verdict"], "FAIL")
            _write_csv(v, gr.VENUE_CSV_COLS, [["v1", "L1", 650.0, 150.0, 500.0, 0.989]])
            self.assertEqual(gr.grade_venue_csv(v, p)["verdict"], "FAIL")

            a = os.path.join(td, "a.csv")
            _write_csv(a, gr.ACLR_CSV_COLS, [[650.0, 17.0, 19.15, 8.0, 8.0, 47.99, 45.0, "true"]])
            self.assertEqual(gr.grade_aclr_csv(a, p)["verdict"], "FAIL")
            _write_csv(a, gr.ACLR_CSV_COLS, [[650.0, 17.1, 19.15, 8.0, 8.0, 50.0, 45.0, "true"]])
            self.assertEqual(gr.grade_aclr_csv(a, p)["verdict"], "FAIL")

            t = os.path.join(td, "t.csv")
            _write_csv(t, gr.TURNAROUND_CSV_COLS, [["T1", 1, 25.1, 18.0, 650.0, "true"]])
            self.assertEqual(gr.grade_turnaround_csv(t, p)["verdict"], "FAIL")
            _write_csv(t, gr.TURNAROUND_CSV_COLS, [["T1", 1, 20.0, 18.0, 650.0, "false"]])
            self.assertEqual(gr.grade_turnaround_csv(t, p)["verdict"], "FAIL")

            # Strict '< 1.0 dB': exact 1.00 dB MUST FAIL
            c = os.path.join(td, "c.csv")
            _write_csv(c, gr.COEX_CSV_COLS, [["C1", "base", "true", 650.0, "2.4-A/ch1", 18.0, 1.0, -99.0]])
            self.assertEqual(gr.grade_coex_csv(c, p)["verdict"], "FAIL")
            _write_csv(c, gr.COEX_CSV_COLS, [["C1", "base", "true", 650.0, "2.4-A/ch1", 20.1, 0.5, -99.0]])
            self.assertEqual(gr.grade_coex_csv(c, p)["verdict"], "FAIL")

            # C6 outage > 1 event/show-hour -> FAIL
            o = os.path.join(td, "o.csv")
            _write_csv(o, gr.OUTAGE_CSV_COLS, [
                ["S1", 50.0, 2.5, 1.0, "shadowing"],
                ["S1", 50.0, 3.0, 1.0, "hop"],
            ])
            self.assertEqual(gr.grade_outage_csv(o, p)["verdict"], "FAIL")

    def test_clk_and_lat_boundaries(self):
        p = gr.StrictParamStore(ROOT)
        with tempfile.TemporaryDirectory() as td:
            c = os.path.join(td, "c.csv")
            # Option C prohibited -> FAIL
            _write_csv(c, gr.CLK_CSV_COLS, [[0, 0.0, "C", 40000000.0, 0.0, 0.0, 1.0, 0, 100.0]])
            self.assertEqual(gr.grade_clk_csv(c, p)["verdict"], "FAIL")
            # Slip event -> FAIL
            _write_csv(c, gr.CLK_CSV_COLS, [[0, 0.0, "A", 40000000.0, 0.0, 0.0, 1.0, 1, 100.0]])
            self.assertEqual(gr.grade_clk_csv(c, p)["verdict"], "FAIL")
            # Elastic excursion > 2.4 samples -> FAIL
            _write_csv(c, gr.CLK_CSV_COLS, [
                [0, 0.0, "B", 40000000.0, 0.0, 0.0, 0.1, 0, 100.0],
                [1, 1.0, "B", 40000000.0, 0.0, 0.0, 2.6, 0, 100.0],
            ])
            self.assertEqual(gr.grade_clk_csv(c, p)["verdict"], "FAIL")

            l = os.path.join(td, "l.csv")
            # Exact 3.00 ms -> PASS
            _write_csv(l, gr.LAT_CSV_COLS, [
                ["iem", "spec", 0.250, 1.458, 0.230, 0.250, 0.250, 0.000, 0.260, 0.302, 3.000],
                ["mic", "spec", 0.250, 1.458, 0.230, 0.250, 0.250, 0.000, 0.260, 0.120, 2.818],
            ])
            self.assertEqual(gr.grade_lat_csv(l, p)["verdict"], "PASS")
            # 3.01 ms -> FAIL
            _write_csv(l, gr.LAT_CSV_COLS, [
                ["iem", "spec", 0.250, 1.458, 0.230, 0.250, 0.250, 0.000, 0.260, 0.312, 3.010],
                ["mic", "spec", 0.250, 1.458, 0.230, 0.250, 0.250, 0.000, 0.260, 0.120, 2.818],
            ])
            self.assertEqual(gr.grade_lat_csv(l, p)["verdict"], "FAIL")
            # GAP-5 mic spec out stage pushing total_mic_spec > 3.00 -> FAIL
            _write_csv(l, gr.LAT_CSV_COLS, [
                ["iem", "spec", 0.250, 1.458, 0.230, 0.250, 0.250, 0.000, 0.260, 0.122, 2.820],
                ["mic", "fast", 0.200, 1.458, 0.230, 0.020, 0.035, 0.005, 0.050, 0.350, 2.348],
            ])
            res = gr.grade_lat_csv(l, p)
            self.assertAlmostEqual(res["gap5_mic_spec_allowance"]["recomputed_total_mic_spec_ms"], 3.048, places=6)
            self.assertFalse(res["gap5_mic_spec_allowance"]["recomputed_limit_pass"])


class MalformedCsvAndCliTests(unittest.TestCase):
    def test_malformed_csv_rejections(self):
        p = gr.StrictParamStore(ROOT)
        with tempfile.TemporaryDirectory() as td:
            # Empty file
            empty = os.path.join(td, "empty.csv")
            with open(empty, "w", encoding="utf-8"):
                pass
            with self.assertRaises(gr.TraceFormatError):
                gr.grade_venue_csv(empty, p)

            # Header only
            hdr_only = os.path.join(td, "hdr.csv")
            _write_csv(hdr_only, gr.VENUE_CSV_COLS, [])
            with self.assertRaises(gr.TraceFormatError):
                gr.grade_venue_csv(hdr_only, p)

            # Wrong header
            bad_hdr = os.path.join(td, "bad_hdr.csv")
            _write_csv(bad_hdr, ["a", "b"], [[1, 2]])
            with self.assertRaises(gr.TraceFormatError):
                gr.grade_aclr_csv(bad_hdr, p)

            # frame_errors > frames_run
            bad_per = os.path.join(td, "bad_per.csv")
            _write_csv(bad_per, gr.PER_CSV_COLS, [
                ["awgn", "10pair", 18.0, 18.0, "-inf", 0.1, 1.0, 10, 11],
            ])
            with self.assertRaises(gr.TraceFormatError):
                gr.grade_per_csv(bad_per, p)

            # Inconsistent PER vs frame_errors/frames_run
            bad_per2 = os.path.join(td, "bad_per2.csv")
            _write_csv(bad_per2, gr.PER_CSV_COLS, [
                ["awgn", "10pair", 18.0, 18.0, "-inf", 0.1, 0.5, 100, 10],
            ])
            with self.assertRaises(gr.TraceFormatError):
                gr.grade_per_csv(bad_per2, p)

            # NaN float
            bad_nan = os.path.join(td, "bad_nan.csv")
            _write_csv(bad_nan, gr.COEX_CSV_COLS, [
                ["C1", "base", "true", 650.0, "2.4-A/ch1", 18.0, "nan", -99.0],
            ])
            with self.assertRaises(gr.TraceFormatError):
                gr.grade_coex_csv(bad_nan, p)

            # Non-monotonic elapsed_s
            bad_clk = os.path.join(td, "bad_clk.csv")
            _write_csv(bad_clk, gr.CLK_CSV_COLS, [
                [0, 10.0, "B", 40000000.0, 0.0, 0.0, 1.0, 0, 100.0],
                [1, 9.0, "B", 40000000.0, 0.0, 0.0, 1.0, 0, 100.0],
            ])
            with self.assertRaises(gr.TraceFormatError):
                gr.grade_clk_csv(bad_clk, p)

    def test_cli_exit_codes_0_1_2(self):
        with tempfile.TemporaryDirectory() as td:
            paths = _write_passing_suite(td)
            jp = os.path.join(td, "report.json")
            mp = os.path.join(td, "report.md")
            r0 = subprocess.run(
                [
                    sys.executable, "tools/grade_m3_lab_traces.py",
                    "--per-csv", paths["per_csv"],
                    "--venue-csv", paths["venue_csv"],
                    "--aclr-csv", paths["aclr_csv"],
                    "--turnaround-csv", paths["turnaround_csv"],
                    "--coex-csv", paths["coex_csv"],
                    "--outage-csv", paths["outage_csv"],
                    "--clk-csv", paths["clk_csv"],
                    "--lat-csv", paths["lat_csv"],
                    "--out-json", jp, "--out-md", mp,
                ],
                cwd=ROOT, capture_output=True, text=True,
            )
            self.assertEqual(r0.returncode, 0, r0.stderr)
            with open(jp, encoding="utf-8") as fh:
                doc = json.load(fh)
            self.assertEqual(doc["overall_verdict"], "PASS")
            self.assertEqual(doc["fallback_count"], 0)
            with open(mp, encoding="utf-8") as fh:
                md = fh.read()
            self.assertIn("fallback_count: 0", md)
            self.assertIn("GAP-5", md)

            # Incomplete -> exit 1
            r1 = subprocess.run(
                [sys.executable, "tools/grade_m3_lab_traces.py", "--venue-csv", paths["venue_csv"]],
                cwd=ROOT, capture_output=True, text=True,
            )
            self.assertEqual(r1.returncode, 1)

            # Malformed -> exit 2
            bad = os.path.join(td, "bad.csv")
            _write_csv(bad, ["bad"], [[1]])
            r2 = subprocess.run(
                [sys.executable, "tools/grade_m3_lab_traces.py", "--clk-csv", bad],
                cwd=ROOT, capture_output=True, text=True,
            )
            self.assertEqual(r2.returncode, 2)


if __name__ == "__main__":
    unittest.main()
