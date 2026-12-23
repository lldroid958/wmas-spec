#!/usr/bin/env python3
"""Unit tests for tools/gen_spec_lock.py (Area 5 spec.lock / LAT-16-GAP-5 / RK-7).

Run:
    python -m unittest reference/tests/test_gen_spec_lock.py -v

No test hard-codes a repo checksum: params_sha256 is always recomputed.  Tests that need the
repo authority (tools/params.py, which imports PyYAML) are skipped when PyYAML is absent, so the
suite passes in a stdlib-only environment as well.
"""
from __future__ import annotations

import glob
import hashlib
import importlib.util
import json
import os
import subprocess
import sys
import tempfile
import unittest

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
TOOL_PATH = os.path.join(ROOT, "tools", "gen_spec_lock.py")

_spec = importlib.util.spec_from_file_location("gen_spec_lock", TOOL_PATH)
G = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(G)

HAS_YAML = importlib.util.find_spec("yaml") is not None


def _sha_file(path):
    with open(path, "rb") as fh:
        return hashlib.sha256(fh.read()).hexdigest()


def _protected_snapshot():
    paths = sorted(glob.glob(os.path.join(ROOT, "params", "*.yaml"))
                   + glob.glob(os.path.join(ROOT, "params", "*.csv"))
                   + glob.glob(os.path.join(ROOT, "spec", "**", "*.adoc"), recursive=True))
    return {p: _sha_file(p) for p in paths}


class GenSpecLockTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.params, cls.info = G.load_params(ROOT)
        cls.checks = G.load_reconciliation(ROOT)
        cls.cfg = G.default_cfg(cls.params)
        cls.lat = G.build_latency(cls.params, cls.checks)
        cls.rk7 = G.build_rk7(cls.params, cls.cfg)
        cls.lock = G.build_lock(cls.params, cls.lat, cls.rk7, cls.cfg, cls.checks)
        cls.plans = G.build_plans(cls.cfg)

    # ---- loader / hash -------------------------------------------------------------
    def test_zero_fallback_count(self):
        self.assertEqual(self.info["fallback_count"], 0)
        self.assertEqual(self.info["unparsed_files"], 0)
        self.assertGreater(self.info["params_loaded"], 100)
        self.assertIn("phy_numerology.yaml", self.info["files"])
        self.assertNotIn("reconciliation.yaml", self.info["files"])

    def test_params_sha256_matches_export_json_recipe(self):
        # Independent re-implementation of tools/export_json.py:main()'s hashing recipe.
        from fractions import Fraction

        def plain(v):
            if isinstance(v, Fraction):
                return {"num": v.numerator, "den": v.denominator}
            return v

        doc = {k: {**{a: plain(b) for a, b in p.items() if a != "file"}, "file": p["file"]}
               for k, p in self.params.items()}
        expect = hashlib.sha256(json.dumps(doc, sort_keys=True).encode()).hexdigest()
        self.assertEqual(G.params_sha256(self.params), expect)
        self.assertEqual(self.lock["params_sha256"], expect)
        self.assertEqual(len(expect), 64)

    @unittest.skipUnless(HAS_YAML, "PyYAML not installed")
    def test_params_sha256_matches_tools_params_authority(self):
        path = os.path.join(ROOT, "tools", "params.py")
        sp = importlib.util.spec_from_file_location("_repo_params", path)
        mod = importlib.util.module_from_spec(sp)
        sp.loader.exec_module(mod)
        ref = mod.load_params(ROOT)
        self.assertEqual(G.params_sha256(ref), G.params_sha256(self.params))
        self.assertEqual(set(ref), set(self.params))
        for k in ref:
            self.assertEqual(ref[k], self.params[k], "param %s differs from tools/params.py" % k)

    @unittest.skipUnless(HAS_YAML, "PyYAML not installed")
    def test_stdlib_parser_matches_pyyaml_on_param_files(self):
        import yaml
        for path in sorted(glob.glob(os.path.join(ROOT, "params", "*.yaml"))):
            with open(path, encoding="utf-8") as fh:
                text = fh.read()
            mine, ref = G.parse_yaml(text), yaml.safe_load(text)
            if os.path.basename(path) == "reconciliation.yaml":
                # folded block scalars: compare whitespace-normalised (the tool normalises too)
                for a, b in zip(mine["checks"], ref["checks"]):
                    for key in set(a) | set(b):
                        va, vb = a.get(key), b.get(key)
                        if isinstance(va, str) and isinstance(vb, str):
                            va, vb = " ".join(va.split()), " ".join(vb.split())
                        self.assertEqual(va, vb, "%s %s.%s" % (path, a.get("id"), key))
                self.assertEqual(len(mine["checks"]), len(ref["checks"]))
            else:
                self.assertEqual(mine, ref, "parser mismatch on %s" % path)

    def test_ratio_params_are_fractions(self):
        from fractions import Fraction
        self.assertEqual(self.params["pll_ratio"]["value"], Fraction(2500, 3))
        self.assertEqual(self.params["rate_r34"]["value"], Fraction(3, 4))
        self.assertEqual(G.plain(Fraction(2500, 3)), {"num": 2500, "den": 3})

    # ---- lock round-trip / verification --------------------------------------------
    def test_lock_pins_all_four_projects(self):
        self.assertEqual(set(self.lock["projects"]),
                         {"wmas-spec", "Quad-Link", "mixer-control", "diy-aes67-mixer"})
        c = self.lock["contract"]
        for key in ("rf_spectrum_and_power", "tdd_numerology", "coex_windows_and_d7",
                    "tdd_phase_and_ul_ctrl", "latency_budget", "control_plane", "derived"):
            self.assertIn(key, c)
        self.assertEqual(c["rf_spectrum_and_power"]["params"]["uhf_low_mhz"], 614.0)
        self.assertEqual(c["tdd_numerology"]["params"]["coex_setup_samples"], 2)
        self.assertEqual(c["derived"]["coex_setup"]["coex_setup_samples"], 2)
        self.assertEqual(c["derived"]["clock_master"]["pll_ratio"], {"num": 2500, "den": 3})
        self.assertTrue(c["derived"]["clock_master"]["pll_contract_ok"])
        self.assertAlmostEqual(c["derived"]["coex_setup"]["coex_setup_ns_exact"], 208.333333333, 6)

    def test_lock_roundtrip_verify_pass(self):
        with tempfile.TemporaryDirectory() as td:
            path = os.path.join(td, "spec.lock.json")
            G.write_json(path, self.lock)
            with open(path, encoding="utf-8") as fh:
                stored = json.load(fh)
            ok, msgs = G.verify_lock_file(path, self.lock)
            self.assertTrue(ok, "\n".join(msgs))
            self.assertEqual(stored["params_sha256"], self.lock["params_sha256"])

    def test_verify_detects_mutated_pinned_value(self):
        doc = json.loads(json.dumps(self.lock))
        doc["contract"]["latency_budget"]["params"]["total_iem_spec"] = 9.99
        with tempfile.TemporaryDirectory() as td:
            path = os.path.join(td, "spec.lock.json")
            G.write_json(path, doc)
            ok, msgs = G.verify_lock_file(path, self.lock)
        self.assertFalse(ok)
        self.assertTrue(any("total_iem_spec" in m for m in msgs), msgs)

    def test_verify_detects_mutated_hash(self):
        doc = json.loads(json.dumps(self.lock))
        doc["params_sha256"] = "0" * 64
        with tempfile.TemporaryDirectory() as td:
            path = os.path.join(td, "spec.lock.json")
            G.write_json(path, doc)
            ok, msgs = G.verify_lock_file(path, self.lock)
        self.assertFalse(ok)
        self.assertTrue(any(m.startswith("HASH") for m in msgs), msgs)

    def test_verify_detects_removed_key_and_tamper(self):
        doc = json.loads(json.dumps(self.lock))
        del doc["contract"]["derived"]["tdd_phase_map"]
        with tempfile.TemporaryDirectory() as td:
            path = os.path.join(td, "spec.lock.json")
            G.write_json(path, doc)
            ok, msgs = G.verify_lock_file(path, self.lock)
        self.assertFalse(ok)
        self.assertTrue(any("tdd_phase_map" in m for m in msgs))
        self.assertTrue(any(m.startswith("TAMPER") for m in msgs))

    def test_lock_is_deterministic(self):
        p2, _ = G.load_params(ROOT)
        lat2 = G.build_latency(p2, self.checks)
        rk72 = G.build_rk7(p2, G.default_cfg(p2))
        lock2 = G.build_lock(p2, lat2, rk72, G.default_cfg(p2), self.checks)
        self.assertEqual(json.dumps(self.lock, sort_keys=True), json.dumps(lock2, sort_keys=True))

    def test_tdd_phase_map_tiles_superframe(self):
        rows = self.lock["contract"]["derived"]["tdd_phase_map"]
        audit = self.lock["contract"]["derived"]["tdd_phase_audit"]
        self.assertEqual(len(rows), int(self.params["tdd_phase_states"]["value"]))
        self.assertTrue(audit["covers_superframe_exactly"])
        self.assertEqual(audit["samples_covered"], int(self.params["superframe_samples"]["value"]))

    # ---- latency reconciliation ------------------------------------------------------
    def test_latency_totals_parity(self):
        t = self.lat["totals"]
        self.assertAlmostEqual(t["total_iem_spec"], 2.82, places=6)
        self.assertAlmostEqual(t["total_iem_fast"], 2.16, places=6)
        self.assertAlmostEqual(t["iem_spec_stage_sum"], 2.82, places=6)
        self.assertAlmostEqual(t["iem_fast_stage_sum"], 2.16, places=6)
        self.assertAlmostEqual(t["total_mic_spec"], 2.67, places=6)
        self.assertAlmostEqual(t["total_mic_fast"], 2.01, places=6)
        self.assertAlmostEqual(t["mic_fast_stage_sum"], 2.01, places=6)

    def test_dl_and_ul_airtime(self):
        a = self.lat["airtime"]
        self.assertAlmostEqual(a["dl_data_airtime_us"], 230.0, places=6)
        self.assertAlmostEqual(a["dl_total_airtime_us"], 258.75, places=6)
        self.assertAlmostEqual(a["ul_data_airtime_us"], 143.75, places=6)
        self.assertAlmostEqual(a["ul_total_airtime_us"], 172.50, places=6)
        self.assertAlmostEqual(a["ul_data_airtime_ms"], 0.14375, places=9)
        self.assertAlmostEqual(a["ul_total_airtime_ms"], 0.17250, places=9)
        self.assertTrue(a["dl_slot_matches_param"])
        self.assertTrue(a["ul_slot_matches_param"])
        self.assertTrue(a["dl_airtime_matches_param"])
        self.assertTrue(a["frame_sum_matches_superframe"])
        self.assertEqual(a["ul_data_samples"], 5 * int(self.params["sym_samples"]["value"]))

    def test_lat01_to_lat15_all_ok(self):
        rows = {r["id"]: r for r in self.lat["checks"]}
        for i in range(1, 16):
            cid = "LAT-%02d" % i
            self.assertIn(cid, rows)
            self.assertEqual(rows[cid]["status"], "ok", rows[cid])

    def test_lat16_anomaly_is_surfaced_not_fixed(self):
        g = self.lat["gap5"]
        self.assertAlmostEqual(g["lat16_implied_stage_out_mic_spec_ms"], -0.028, places=6)
        self.assertAlmostEqual(g["lat16_cross_check_ms"], -0.028, places=6)
        self.assertEqual(g["lat16_status"], "WARN")
        rows = {r["id"]: r for r in self.lat["checks"]}
        self.assertEqual(rows["LAT-16"]["status"], "WARN")
        self.assertTrue(rows["LAT-16"]["known_issue"])
        # params/ must still carry the frozen baseline, not the projection
        self.assertAlmostEqual(float(self.params["total_mic_spec"]["value"]), 2.67, places=6)
        self.assertAlmostEqual(float(self.params["free_mic_spec_026"]["value"]), 3.17, places=6)

    def test_gap5_projection(self):
        g = self.lat["gap5"]
        self.assertAlmostEqual(g["assumed_stage_out_mic_spec_ms"], 0.120, places=9)
        self.assertAlmostEqual(g["total_mic_spec_projection_ms"], 2.818, places=6)
        self.assertAlmostEqual(g["free_mic_spec_026_projection_ms"], 3.318, places=6)
        self.assertAlmostEqual(g["delta_vs_baseline_ms"], 0.148, places=6)
        self.assertAlmostEqual(g["margin_vs_limit_ms"], 0.182, places=6)
        self.assertAlmostEqual(g["free_running_margin_ms"], -0.318, places=6)
        self.assertFalse(g["free_running_pass"])
        self.assertEqual(len(g["sweep"]), 12)
        self.assertAlmostEqual(g["sweep"][0]["total_mic_spec_ms"], 2.708, places=6)

    def test_tdd_alignment_wait(self):
        al = self.lat["alignment"]
        self.assertEqual(al["phase_locked_wait_ms"], 0.0)
        self.assertEqual(al["free_running_wait_min_ms"], 0.0)
        self.assertAlmostEqual(al["free_running_wait_max_ms"], 0.5, places=9)
        self.assertIn("OPEN", al["boundary_status"])
        self.assertAlmostEqual(al["asrc_penalty_ms"], 0.5, places=9)

    # ---- RK-7 ------------------------------------------------------------------------
    def test_rk7_edge_flagged(self):
        e = self.rk7["rk7_edge"]
        self.assertAlmostEqual(e["uhf_lo_mhz"], 614.0, places=6)
        self.assertAlmostEqual(e["uhf_hi_mhz"], 620.875, places=6)
        self.assertAlmostEqual(e["harmonic_lo_mhz"], 2456.0, places=6)
        self.assertAlmostEqual(e["harmonic_hi_mhz"], 2483.5, places=6)
        self.assertTrue(e["rk7_flag"])
        self.assertAlmostEqual(e["ism_overlap_mhz"], 27.5, places=6)
        quad = {c["ch_id"]: c for c in e["quad_channels_hit"]}
        self.assertIn("2.4-B/ch8", quad)
        self.assertAlmostEqual(quad["2.4-B/ch4"]["overlap_mhz"], 4.95, places=6)
        self.assertTrue(quad["2.4-B/ch8"]["fully_covered"])
        self.assertNotIn("2.4-A/ch1", quad)
        self.assertTrue(any(c["center_mhz"] == 2480.0 for c in e["mesh_channels_hit"]))
        self.assertTrue(e["exclude_channels"])

    def test_rk7_clean_channel_650_658(self):
        r = G.harmonic_report(650.0, 658.0, self.plans, 4,
                              (self.cfg["ism_lo_mhz"], self.cfg["ism_hi_mhz"]))
        self.assertAlmostEqual(r["harmonic_lo_mhz"], 2600.0, places=6)
        self.assertAlmostEqual(r["harmonic_hi_mhz"], 2632.0, places=6)
        self.assertFalse(r["rk7_flag"])
        self.assertEqual(r["ism_overlap_mhz"], 0.0)
        self.assertEqual(r["quad_channels_hit"], [])
        self.assertEqual(r["mesh_channels_hit"], [])
        self.assertEqual(r["exclude_channels"], [])

    def test_rk7_sweep_and_keepout(self):
        s, k = self.rk7["summary"], self.rk7["keepout"]
        self.assertAlmostEqual(k["keepout_uhf_lo_mhz"], 600.0, places=6)
        self.assertAlmostEqual(k["keepout_uhf_hi_mhz"], 620.875, places=6)
        self.assertEqual(sorted(s["flagged_sweep_starts_mhz"]), [598.0, 606.0, 614.0])
        self.assertAlmostEqual(s["first_clean_sweep_start_mhz"], 622.0, places=6)
        self.assertEqual(s["params_uhf_band_mhz"], [614.0, 698.0])
        sweep = [c for c in self.rk7["channels"] if c["kind"] == "sweep"]
        self.assertEqual(len(sweep), 28)          # 470..694 MHz in 8 MHz channels
        self.assertAlmostEqual(sweep[0]["uhf_lo_mhz"], 470.0, places=6)
        self.assertAlmostEqual(sweep[-1]["uhf_hi_mhz"], 694.0, places=6)

    def test_rk7_probe_channel_via_cfg(self):
        cfg = G.default_cfg(self.params, uhf_ch_start_mhz=650.0)
        rk7 = G.build_rk7(self.params, cfg)
        probe = [c for c in rk7["channels"] if c["kind"] == "probe"]
        self.assertEqual(len(probe), 1)
        self.assertFalse(probe[0]["rk7_flag"])

    def test_quad_plan_matches_area5_counts(self):
        quad = self.plans["quad"]
        self.assertEqual(sum(1 for c in quad if c["link"] == "2.4-A"), 7)
        self.assertEqual(sum(1 for c in quad if c["link"] == "2.4-B"), 8)
        for c in quad:
            self.assertAlmostEqual(c["obw_mhz"], 5.40, places=6)
            self.assertTrue(c["in_ism"], c)

    # ---- CLI end-to-end ---------------------------------------------------------------
    def test_cli_all_verify_and_tamper(self):
        before = _protected_snapshot()
        with tempfile.TemporaryDirectory() as td:
            lock = os.path.join(td, "spec.lock.json")
            csvp = os.path.join(td, "latency_rk7.csv")
            jsonp = os.path.join(td, "cross_project_report.json")
            run = subprocess.run(
                [sys.executable, TOOL_PATH, "--mode", "all", "--out-lock", lock,
                 "--out-csv", csvp, "--out-json", jsonp],
                cwd=ROOT, capture_output=True, text=True)
            self.assertEqual(run.returncode, 0, run.stdout + run.stderr)
            for p in (lock, csvp, jsonp):
                self.assertTrue(os.path.isfile(p), p)
            with open(jsonp, encoding="utf-8") as fh:
                report = json.load(fh)
            self.assertEqual(report["loader"]["fallback_count"], 0)
            self.assertAlmostEqual(report["latency"]["airtime"]["ul_data_airtime_us"], 143.75, 6)
            self.assertTrue(report["rk7"]["rk7_edge"]["rk7_flag"])

            ok = subprocess.run([sys.executable, TOOL_PATH, "--verify-lock", lock],
                                cwd=ROOT, capture_output=True, text=True)
            self.assertEqual(ok.returncode, 0, ok.stdout + ok.stderr)

            with open(lock, encoding="utf-8") as fh:
                doc = json.load(fh)
            doc["contract"]["latency_budget"]["params"]["total_iem_fast"] = 1.0
            with open(lock, "w", encoding="utf-8") as fh:
                json.dump(doc, fh)
            bad = subprocess.run([sys.executable, TOOL_PATH, "--verify-lock", lock],
                                 cwd=ROOT, capture_output=True, text=True)
            self.assertNotEqual(bad.returncode, 0)
            self.assertIn("total_iem_fast", bad.stdout)
        self.assertEqual(_protected_snapshot(), before, "tool modified protected repo files")

    def test_cli_determinism(self):
        with tempfile.TemporaryDirectory() as td:
            a, b = os.path.join(td, "a.json"), os.path.join(td, "b.json")
            for out in (a, b):
                r = subprocess.run([sys.executable, TOOL_PATH, "--mode", "lock",
                                    "--out-lock", out, "--quiet"],
                                   cwd=ROOT, capture_output=True, text=True)
                self.assertEqual(r.returncode, 0, r.stdout + r.stderr)
            self.assertEqual(_sha_file(a), _sha_file(b))


if __name__ == "__main__":
    unittest.main(verbosity=2)
