"""Unit tests for tools/validate_m3_m5_coex_clk.py (Qwen Task 18, Area 5).

stdlib unittest + numpy only.  No PyYAML, no scipy, no sibling-task imports.
Run:  python -m unittest reference/tests/test_validate_m3_m5_coex_clk.py -v
"""
import json
import os
import shutil
import sys
import tempfile
import unittest

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
if ROOT not in sys.path:
    sys.path.insert(0, ROOT)

from tools import validate_m3_m5_coex_clk as V  # noqa: E402

FAST = ["--mode", "all", "--quick", "--transactions", "3001",
        "--burst-frames", "4000", "--slip-frames", "200", "--quiet"]


class Base(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.root = V.find_repo_root(ROOT)
        cls.p, cls.prov, cls.info = V.load_params_strict(cls.root)
        cls.cfg = V.cfg_from_args(V.parse_args(FAST + ["--repo-root", cls.root]))
        cls.doc = V.build_report(cls.cfg)
        cls.ct = cls.doc["clock_tree"]
        cls.cx = cls.doc["coex_sweep"]

    def cell(self, **kw):
        hits = [c for c in self.cx["cells"]
                if all(c[k] == v for k, v in kw.items())]
        self.assertTrue(hits, "no cell matches %r" % kw)
        return hits[0]


class TestZeroFallback(Base):
    def test_fallback_count_is_zero(self):
        self.assertEqual(self.info["fallback_count"], 0)
        self.assertEqual(self.info["missing_required"], [])
        self.assertEqual(self.info["resolved_required_count"], self.info["required_count"])
        self.assertEqual(self.doc["gates"]["fallback_count"], 0)
        self.assertGreaterEqual(self.info["required_count"], 40)

    def test_missing_required_param_raises_not_defaults(self):
        tmp = tempfile.mkdtemp()
        try:
            shutil.copytree(os.path.join(self.root, "params"), os.path.join(tmp, "params"))
            path = os.path.join(tmp, "params", "latency_budget.yaml")
            with open(path, encoding="utf-8") as fh:
                lines = fh.readlines()
            with open(path, "w", encoding="utf-8") as fh:
                fh.writelines(l for l in lines if not l.startswith("clock_ref_hz:"))
            with self.assertRaises(V.ParamsError):
                V.load_params_strict(tmp)
        finally:
            shutil.rmtree(tmp, ignore_errors=True)

    def test_pll_ratio_parsed_as_exact_fraction(self):
        from fractions import Fraction
        self.assertEqual(self.p["pll_ratio"], Fraction(2500, 3))


class TestClockTree(Base):
    def test_exact_integer_dividers_200_and_100(self):
        r = self.ct["ratios"]
        self.assertEqual(r["audio_48k"]["clocks_per_sample_exact"], "2500/3")
        self.assertEqual(r["bridge_96k"]["clocks_per_sample_exact"], "1250/3")
        self.assertEqual(r["phy_9p6m"]["clocks_per_sample_exact"], "25/6")
        by_id = {c["id"]: c for c in self.ct["checks"]}
        self.assertEqual(by_id["CLK-01"]["actual"], "200")
        self.assertEqual(by_id["CLK-02"]["actual"], "100")
        self.assertTrue(by_id["CLK-01"]["pass"] and by_id["CLK-02"]["pass"])

    def test_pll_2500_over_3_gives_exactly_40_mhz(self):
        i = self.ct["inputs"]
        self.assertEqual(i["pll_ratio"], "2500/3")
        self.assertEqual((i["pll_n"], i["pll_r"]), (2500, 3))
        self.assertEqual(i["pfd_hz"], 16000)
        self.assertEqual(i["pfd_hz"] * i["pll_n"], i["clock_ref_hz"])
        self.assertEqual(i["clock_ref_hz"], 40000000)

    def test_superframe_sample_counts_and_alignment(self):
        s = self.ct["slip"]["samples_per_superframe"]
        self.assertEqual(s["audio_48k"], 24)
        self.assertEqual(s["bridge_96k"], 48)
        self.assertEqual(s["phy_9p6m"], 4800)
        self.assertEqual(s["clk_40m"], 20000)
        al = self.ct["alignment"]
        self.assertEqual(al["alignment_clocks"], 2500)
        self.assertEqual(al["alignment_us"], 62.5)
        self.assertEqual(al["alignment_periods_per_superframe"], 8)
        self.assertEqual(al["tdd_phase_code_samples"], 300)

    def test_option_a_and_b_zero_slip_and_latency_pass(self):
        for o in ("A", "B", "D"):
            v = self.ct["options"][o]
            self.assertTrue(v["zero_slip"], o)
            self.assertEqual(v["relative_ppm"], 0.0)
            self.assertEqual(v["added_latency_ms"], 0.0)
            self.assertEqual(v["clock_slip_samples_per_superframe_at_48k"], 0.0)
            self.assertEqual(v["drift_samples_per_hour"]["audio_48k"], 0.0)
            self.assertTrue(v["latency_gate_pass"], o)
        self.assertTrue(self.ct["slip"]["exact_match"])
        self.assertEqual(self.ct["slip"]["max_residual_samples_option_ab"]["audio_48k"], 0)

    def test_option_c_prohibited_and_reconciles_params(self):
        c = self.ct["options"]["C"]
        self.assertEqual(c["status"], "PROHIBITED")
        self.assertTrue(c["prohibited"])
        self.assertIn("C", self.ct["prohibited_options"])
        self.assertFalse(c["latency_gate_pass"])
        self.assertEqual(c["added_latency_ms"], 0.50)
        self.assertEqual(c["latency_ms"]["iem_spec"], 3.32)
        self.assertEqual(c["latency_ms"]["mic_spec"], 3.17)
        self.assertEqual(c["drift_samples_per_hour"]["audio_48k"], 3456.0)
        self.assertEqual(self.ct["elastic_buffers"]["fast"]["slip_interval_s_at_clock_ppm"], 2.5)
        self.assertEqual(self.ct["elastic_buffers"]["spec"]["slip_interval_s_at_clock_ppm"], 13.0)
        for k in ("reconciles_free_iem_spec_026", "reconciles_free_mic_spec_026",
                  "reconciles_free_iem_fast_005", "reconciles_free_mic_fast_005"):
            self.assertTrue(c[k], k)

    def test_bridge_group_delay_and_no_asrc(self):
        b = self.ct["bridge"]
        self.assertEqual(b["bridge_fs_hz"], 96000)
        self.assertEqual(b["halfband_taps"], 47)
        self.assertEqual(b["phy_clocks_per_bridge_sample"], 100)
        self.assertEqual(b["group_delay_samples_at_bridge_rate"], 23.0)
        self.assertAlmostEqual(b["one_way_group_delay_us"], 239.5833333, places=6)
        self.assertAlmostEqual(b["round_trip_group_delay_ms"], 0.4791666667, places=9)
        self.assertFalse(b["asrc_required"])
        self.assertFalse(b["area4_prose_reconciled"])

    def test_all_clock_checks_pass(self):
        self.assertEqual(self.ct["checks_failed"], [])
        self.assertTrue(self.ct["gate_pass"])
        self.assertTrue(self.doc["gates"]["m3_clk_1_pass"])


class TestCoexSweep(Base):
    def test_blanking_setup_margin_audit(self):
        for a in self.cx["gating_audit"]:
            self.assertTrue(a["params_vs_reference_agree"])
            self.assertTrue(a["allowed_matches_formula"])
            self.assertTrue(a["rx_samples_match_params"])
            self.assertEqual(a["setup_margin_samples"], 2)
            self.assertAlmostEqual(a["setup_margin_ns"], 208.3, places=6)
            self.assertEqual(a["mesh_tx_allowed_samples"],
                             4800 - a["uhf_rx_samples"] - 2)

    def test_blanked_cells_have_zero_own_mesh_rx_overlap(self):
        on = [c for c in self.cx["cells"] if c["blanking"] == "ON"]
        self.assertTrue(on)
        for c in on:
            self.assertEqual(c["own_mesh_rx_overlap_samples"], 0, c["case_id"])
            self.assertEqual(c["own_mesh_exposure_frac"], 0.0)
        self.assertEqual(self.cx["summary"]["blanked_own_mesh_rx_overlap_samples_total"], 0)
        off = [c for c in self.cx["cells"] if c["blanking"] == "OFF"]
        self.assertTrue(all(c["own_mesh_rx_overlap_samples"] > 0 for c in off))

    def test_nominal_blanked_passes_desense_gate(self):
        nom = [c for c in self.cx["cells"] if c["role"] == "nominal"]
        self.assertTrue(nom)
        for c in nom:
            self.assertLess(c["desense_db"], 1.0, c["case_id"])
            self.assertEqual(c["verdict"], "PASS")
            self.assertTrue(c["desense_gate_pass"])
        self.assertTrue(self.cx["summary"]["nominal_all_pass"])
        self.assertTrue(self.doc["gates"]["m3_rf_1_nominal_blanked_pass"])

    def test_unblanked_and_stress_cases_fail(self):
        neg = [c for c in self.cx["cells"] if c["role"] == "negative_control"]
        self.assertTrue(neg)
        for c in neg:
            self.assertGreater(c["desense_db"], 1.0, c["case_id"])
            self.assertEqual(c["verdict"], "FAIL")
        self.assertTrue(self.cx["summary"]["negative_controls_all_fail"])
        stress = [c for c in self.cx["cells"] if "STRESS" in c["case_id"]]
        self.assertTrue(stress)
        self.assertTrue(all(c["verdict"] == "FAIL" for c in stress))
        self.assertEqual(self.cx["summary"]["expectation_mismatches"], [])

    def test_surrogate_is_never_an_acceptance(self):
        self.assertEqual(self.cx["gates"]["desense_model"], "surrogate")
        self.assertFalse(self.cx["gates"]["acceptance_valid"])
        self.assertEqual(self.cx["gates"]["m3_rf1_measurement_status"],
                         "NOT_MEASURED_SURROGATE_ONLY")
        for c in self.cx["cells"]:
            self.assertEqual(c["desense_source"], "ASSUMPTION_SURROGATE")
        self.assertEqual(self.cx["gates"]["c6_status"], "NOT_EVALUATED")

    def test_m5_delivery_and_packet_loss_gates(self):
        gate = self.p["m5_hop_delivery_pct"]
        for c in self.cx["cells"]:
            self.assertAlmostEqual(c["pkt_loss_ceiling_pct"], 100.0 - gate, places=9)
            self.assertAlmostEqual(c["pkt_loss_pct"], 100.0 - c["configured_delivery_pct"],
                                   places=9)
            self.assertEqual(c["d7_deadline_miss_transactions"], 0)
            vals = [c["delivery_by_retries"][str(r)]["delivery_pct"]
                    for r in range(c["attempts"])]
            self.assertTrue(all(vals[i] <= vals[i + 1] + 1e-12
                                for i in range(len(vals) - 1)))
        self.assertTrue(self.cx["summary"]["m5_nominal_all_pass"])
        self.assertTrue(all(c["gate_resolvable_at_95pct"] for c in self.cx["cells"]))

    def test_short_dwell_decorrelates_copies_so_arq_is_load_bearing(self):
        c = self.cell(device="beltpack", blanking="ON", dwell_us=500.0,
                      burst_duty=1.0, power_offset_db=0.0)
        self.assertLess(c["no_arq_delivery_pct"], c["m5_gate_pct"])
        self.assertGreaterEqual(c["configured_delivery_pct"], c["m5_gate_pct"])
        self.assertLess(c["no_arq_delivery_pct"], c["configured_delivery_pct"])

    def test_freq_plan_counts_and_ism_containment(self):
        fp = self.cx["frequency_plan"]
        self.assertEqual(fp["quad_channel_counts"], {"2.4-A": 7, "2.4-B": 8})
        self.assertEqual(len(fp["quadlink_channels"]), 15)
        for q in fp["quadlink_channels"]:
            self.assertEqual(q["obw_mhz"], 5.40)
            self.assertTrue(q["in_ism"], q["ch_id"])
        for r in fp["mesh_vs_quad_overlap"]:
            self.assertEqual(len(r["quad_channels_overlapping"]), 1)

    def test_duty_monotone_exposure(self):
        self.assertTrue(self.cx["summary"]["duty_monotone_exposure"])

    def test_collision_engine_matches_brute_force(self):
        tr = V.FhssTraffic(4800, 0.5, 200000, 7)
        masks = {l: np.array([i == 0 for i in range(7 if l == "2.4-A" else 8)])
                 for l in ("2.4-A", "2.4-B")}
        rng = np.random.default_rng(1)
        s = rng.integers(0, 150000, size=400)
        e = s + 1920
        fast = tr.collided(s, e, masks)
        slow = []
        for a, b in zip(s, e):
            hit = False
            for d in range(a // tr.D, (b - 1) // tr.D + 1):
                for l in ("2.4-A", "2.4-B"):
                    bs = d * tr.D + int(tr.off[l][d])
                    if bs < b and bs + tr.L > a and masks[l][tr.ch[l][d]]:
                        hit = True
            slow.append(hit)
        self.assertTrue(np.array_equal(fast, np.array(slow)))

    def test_determinism_same_seed(self):
        again = V.build_report(self.cfg)
        a = [c["case_id"] for c in self.cx["cells"]]
        b = [c["case_id"] for c in again["coex_sweep"]["cells"]]
        self.assertEqual(a, b)
        for x, y in zip(self.cx["cells"], again["coex_sweep"]["cells"]):
            self.assertEqual(x["configured_delivery_pct"], y["configured_delivery_pct"])
            self.assertEqual(x["desense_db"], y["desense_db"])


class TestArtifactsAndCli(Base):
    def test_json_and_markdown_schema(self):
        tmp = tempfile.mkdtemp()
        try:
            jp = os.path.join(tmp, "sub", "r.json")
            mp = os.path.join(tmp, "sub", "r.md")
            V.write_json(jp, self.doc)
            V.write_markdown(mp, self.doc)
            with open(jp, encoding="utf-8") as fh:
                d = json.load(fh)
            for k in ("tool", "tool_version", "schema", "generated_utc", "config",
                      "provenance", "clock_tree", "coex_sweep", "test_plan", "gates"):
                self.assertIn(k, d)
            for k in ("params", "params_loader", "assumptions", "non_param_constants",
                      "cross_checks", "gating_model"):
                self.assertIn(k, d["provenance"])
            for k in ("inputs", "ratios", "alignment", "options", "bridge", "slip",
                      "checks", "gate_pass", "prohibited_options"):
                self.assertIn(k, d["clock_tree"])
            for k in ("frequency_plan", "gating_audit", "sweep_axes", "mesh_schedule",
                      "cells", "summary", "gates"):
                self.assertIn(k, d["coex_sweep"])
            for k in ("m3_clk_1_steps", "m3_rf_1_steps", "m5_steps"):
                self.assertIn(k, d["test_plan"])
            self.assertEqual(d["provenance"]["params_loader"]["fallback_count"], 0)
            with open(mp, encoding="utf-8") as fh:
                md = fh.read()
            for token in ("MASTER CLOCK TREE", "```mermaid", "M3-CLK-1", "M3-RF-1",
                          "M5", "PROHIBITED", "fallback_count = 0", "ASSUMPTION",
                          "2.4-A/ch1", "62.5"):
                self.assertIn(token, md)
        finally:
            shutil.rmtree(tmp, ignore_errors=True)

    def test_cli_all_modes(self):
        tmp = tempfile.mkdtemp()
        try:
            for mode in ("clock_tree", "coex_sweep", "all"):
                jp = os.path.join(tmp, "%s.json" % mode)
                mp = os.path.join(tmp, "%s.md" % mode)
                argv = FAST + ["--repo-root", self.root, "--mode", mode,
                               "--out-json", jp, "--out-md", mp]
                doc = V.main(argv)
                self.assertTrue(os.path.isfile(jp) and os.path.isfile(mp))
                self.assertEqual(doc["gates"]["fallback_count"], 0)
                if mode == "clock_tree":
                    self.assertIsNone(doc["coex_sweep"])
                    self.assertIsNotNone(doc["clock_tree"])
                if mode == "coex_sweep":
                    self.assertIsNone(doc["clock_tree"])
                    self.assertIsNotNone(doc["coex_sweep"])
        finally:
            shutil.rmtree(tmp, ignore_errors=True)

    def test_measured_mode_sets_acceptance_valid(self):
        tmp = tempfile.mkdtemp()
        try:
            ids = {c["case_id"]: {"desense_db": 0.25} for c in self.cx["cells"]}
            jp = os.path.join(tmp, "meas.json")
            with open(jp, "w", encoding="utf-8") as fh:
                json.dump({"cases": ids}, fh)
            argv = FAST + ["--repo-root", self.root, "--desense-model", "measured",
                           "--measured-desense-json", jp]
            doc = V.build_report(V.cfg_from_args(V.parse_args(argv)))
            self.assertTrue(doc["coex_sweep"]["gates"]["acceptance_valid"])
            for c in doc["coex_sweep"]["cells"]:
                self.assertEqual(c["desense_source"], "MEASURED")
                self.assertEqual(c["desense_db"], 0.25)
        finally:
            shutil.rmtree(tmp, ignore_errors=True)

    def test_cross_checks_report_no_defects(self):
        self.assertEqual(self.doc["provenance"]["cross_checks"]["defects"], [])
        self.assertEqual(self.doc["gates"]["cross_check_defects"], 0)

    def test_overall_pass(self):
        self.assertTrue(self.doc["gates"]["overall_pass"])


if __name__ == "__main__":
    unittest.main()
