"""Unit tests for tools/eval_m4_m6_compliance.py (stdlib unittest + numpy).

Covers: strict zero-fallback YAML loading, the nominal M4/M6 show passing every
D2/D4/TA/turnaround/EIRP/NMSE gate, injected violation scenarios each triggering
an explicit FAIL, the RK-7 4th-harmonic 2.4 GHz overlap advisory (614-620.875 MHz
vs 650 MHz), the A §7 three-regime TDD sweep, and JSON/Markdown artifact generation.
"""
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

import tools.eval_m4_m6_compliance as ev  # noqa: E402


def _cfg():
    p = ev.ParamStore(ROOT)
    p.require(ev.REQUIRED_PARAMS)
    return p, ev.build_config(p)


def _report_with(mutate, links=16, seed=42):
    p, cfg = _cfg()
    show = ev.generate_show(links, seed, cfg)
    mutate(show)
    return ev.build_report(p, cfg, show, links, seed)


class ParamLoadingTests(unittest.TestCase):
    def test_zero_fallback_count(self):
        pay = ev.run_all(links=16, seed=42)
        self.assertEqual(pay["fallback_count"], 0)
        p, cfg = _cfg()
        self.assertEqual(p.fallback_count, 0)
        self.assertEqual(cfg.fallback_count, 0)

    def test_repo_anchor_values(self):
        pay = ev.run_all(links=16, seed=42)
        g = pay["gates"]
        self.assertEqual(g["dl_est_tau_rms_max_ns"], 200)
        self.assertEqual(g["dl_nmse_gate_db"], -33)
        self.assertEqual(g["ul_pc_slew_db_per_s"], 20.0)
        self.assertEqual(g["ul_pc_deadband_db"], 1.0)
        self.assertEqual(g["ta_tracking_error_samples"], 1)
        self.assertEqual(g["turnaround_relock_us"], 25)
        self.assertEqual(g["guard_us"], 34.375)
        self.assertEqual(g["uhf_eirp_dbm"], 19.15)
        self.assertEqual(g["uhf_erp_dbm"], 17)
        self.assertEqual(g["ctrl_24ghz_eirp_dbm"], 20)
        self.assertEqual(g["uhf_low_mhz"], 614.0)
        self.assertEqual(g["uhf_high_mhz"], 698.0)
        self.assertEqual(g["occupied_bw_mhz"], 6.90)

    def test_missing_param_raises(self):
        p = ev.ParamStore(ROOT)
        with self.assertRaises(KeyError):
            p.get("definitely_not_a_real_param_xyz")
        self.assertGreater(p.fallback_count, 0)

    def test_unparseable_line_raises_not_skipped(self):
        with tempfile.TemporaryDirectory() as td:
            os.makedirs(os.path.join(td, "params"))
            for fn in ev._PARAM_FILES:
                shutil.copy(os.path.join(ROOT, "params", fn),
                            os.path.join(td, "params", fn))
            with open(os.path.join(td, "params", "link_budget.yaml"), "a",
                      encoding="utf-8") as f:
                f.write("this line is not a wmas param entry\n")
            with self.assertRaises(ValueError):
                ev.ParamStore(td)

    def test_missing_required_key_raises(self):
        with tempfile.TemporaryDirectory() as td:
            os.makedirs(os.path.join(td, "params"))
            for fn in ev._PARAM_FILES:
                shutil.copy(os.path.join(ROOT, "params", fn),
                            os.path.join(td, "params", fn))
            path = os.path.join(td, "params", "system_requirements.yaml")
            with open(path, encoding="utf-8") as f:
                lines = [l for l in f if not l.startswith("uhf_eirp_dbm:")]
            with open(path, "w", encoding="utf-8") as f:
                f.writelines(lines)
            p = ev.ParamStore(td)
            with self.assertRaises(KeyError):
                p.require(ev.REQUIRED_PARAMS)


class NominalShowTests(unittest.TestCase):
    def test_nominal_all_gates_pass(self):
        pay = ev.run_all(links=16, seed=42)
        self.assertEqual(pay["overall_verdict"], "PASS")
        self.assertEqual(pay["summary"]["show_verdict"], "PASS")
        self.assertEqual(pay["summary"]["fail_links"], 0)
        self.assertEqual(pay["summary"]["pass_links"], 16)
        for r in pay["link_matrix"]:
            self.assertEqual(r["overall"], "PASS")
            for gate, v in r["gates"].items():
                self.assertIn(v, ("PASS", "N/A"), f"link {r['link_id']} gate {gate}={v}")
        self.assertTrue(all(c == 0 for c in pay["summary"]["gate_fail_counts"].values()))

    def test_default_fleet_composition(self):
        pay = ev.run_all(links=16, seed=42)
        # default 16 = n_pairs_nominal (10) beltpack links + n_mics (6) mic links
        self.assertEqual(pay["fleet"]["beltpack_links"], 10)
        self.assertEqual(pay["fleet"]["mic_links"], 6)
        self.assertEqual(pay["fleet"]["n_pairs_nominal"], 10)
        self.assertEqual(pay["fleet"]["n_mics"], 6)

    def test_d2_coherence_bandwidth_formula(self):
        _, cfg = _cfg()
        for tau in (50.0, 100.0, 200.0):
            self.assertAlmostEqual(ev.coherence_bandwidth_khz(tau), 2.0e5 / tau, places=6)
        # B_c at the 200 ns gate boundary = 1 MHz, well above the 150 kHz cluster BW
        self.assertAlmostEqual(ev.coherence_bandwidth_khz(200.0), 1000.0, places=6)
        self.assertEqual(cfg.cluster_bw_khz, 150.0)

    def test_regime_sweep_pass(self):
        pay = ev.run_all(links=16, seed=42)
        self.assertEqual(pay["regime_sweep"]["verdict"], "PASS")
        rows = {r["regime"]: r for r in pay["regime_sweep"]["rows"]}
        self.assertEqual(rows[1]["gate"], "TDD_RELOCK")
        self.assertLessEqual(rows[1]["event_us"], 25)
        self.assertGreaterEqual(rows[1]["margin_us"], 0.0)
        self.assertEqual(rows[2]["gate"], "MICROFADE_BOUNDS")
        self.assertTrue(1.0 <= rows[2]["concealment_ms"] <= 1.5)
        self.assertEqual(rows[3]["gate"], "EMERGENCY_MUTE_BOUNDS")
        self.assertTrue(2.0 <= rows[3]["concealment_ms"] <= 5.0)

    def test_working_set_carriers_and_band_edges(self):
        _, cfg = _cfg()
        carriers = ev.working_set_carriers(cfg)
        self.assertEqual(carriers, [618.0, 626.0, 634.0, 642.0, 650.0,
                                    658.0, 666.0, 674.0, 682.0, 690.0])
        reg = ev.regulatory_section(cfg)
        self.assertTrue(reg["working_set_band_ok"])
        self.assertIn(650.0, carriers)


class ViolationTests(unittest.TestCase):
    def _assert_single_gate_fail(self, pay, link_id, gate):
        row = pay["link_matrix"][link_id]
        self.assertEqual(row["gates"][gate], "FAIL")
        self.assertEqual(row["overall"], "FAIL")
        self.assertEqual(pay["summary"]["show_verdict"], "FAIL")
        self.assertEqual(pay["overall_verdict"], "FAIL")
        self.assertGreaterEqual(pay["summary"]["gate_fail_counts"][gate], 1)
        # all other gates on the injected link remain PASS/N/A (isolation)
        for g, v in row["gates"].items():
            if g != gate:
                self.assertIn(v, ("PASS", "N/A"), f"unexpected {g}={v}")

    def test_tau_rms_violation(self):
        def mut(show):
            show[3]["tau_rms_ns"] = 250.0  # > dl_est_tau_rms_max_ns (200)
        pay = _report_with(mut)
        self._assert_single_gate_fail(pay, 3, "D2_TAU_RMS")

    def test_slow_pc_slew_violation(self):
        def mut(show):
            show[5]["pc_slew_db_per_s"] = 10.0  # < ul_pc_slew_db_per_s (20)
        pay = _report_with(mut)
        self._assert_single_gate_fail(pay, 5, "D4_PC_SLEW")

    def test_pc_static_error_violation(self):
        def mut(show):
            show[2]["pc_static_err_db"] = 1.5  # >= ul_pc_deadband_db (1.0)
        pay = _report_with(mut)
        self._assert_single_gate_fail(pay, 2, "D4_PC_STATIC_ERR")

    def test_ta_error_violation(self):
        def mut(show):
            show[7]["ta_error_samples"] = 2.5  # > ta_tracking_error_samples (1)
        pay = _report_with(mut)
        self._assert_single_gate_fail(pay, 7, "TA_TRACK")

    def test_turnaround_violation(self):
        def mut(show):
            show[0]["regime"] = 1
            show[0]["turnaround_us"] = 40.0  # > turnaround_relock_us (25)
        pay = _report_with(mut)
        self._assert_single_gate_fail(pay, 0, "TDD_RELOCK")

    def test_turnaround_not_gated_in_regime2(self):
        def mut(show):
            show[0]["regime"] = 2
            show[0]["turnaround_us"] = 100.0  # frame-level hop, not Regime-1 gated
        pay = _report_with(mut)
        row = pay["link_matrix"][0]
        self.assertEqual(row["gates"]["TDD_RELOCK"], "N/A")
        self.assertEqual(row["overall"], "PASS")

    def test_uhf_eirp_violation(self):
        def mut(show):
            show[4]["uhf_eirp_dbm"] = 25.0  # > uhf_eirp_dbm (19.15)
        pay = _report_with(mut)
        self._assert_single_gate_fail(pay, 4, "UHF_EIRP")

    def test_mesh_eirp_violation(self):
        def mut(show):
            show[6]["mesh_eirp_dbm"] = 23.0  # > ctrl_24ghz_eirp_dbm (20)
        pay = _report_with(mut)
        self._assert_single_gate_fail(pay, 6, "MESH_EIRP")

    def test_dl_nmse_violation(self):
        def mut(show):
            show[8]["dl_nmse_db"] = -20.0  # > dl_nmse_gate_db (-33)
        pay = _report_with(mut)
        self._assert_single_gate_fail(pay, 8, "DL_NMSE")

    def test_band_edge_violation(self):
        def mut(show):
            show[1]["uhf_channel_mhz"] = 600.0  # below uhf_low_mhz (614)
        pay = _report_with(mut)
        self._assert_single_gate_fail(pay, 1, "UHF_BAND")


class Rk7Tests(unittest.TestCase):
    def test_rk7_overlap_range_edges(self):
        for f in (614.0, 616.0, 617.5, 620.0, 620.875):
            self.assertTrue(ev.rk7_fourth_harmonic_overlap(f), f"{f} should trigger RK-7")
        for f in (620.9, 621.0, 650.0, 698.0):
            self.assertFalse(ev.rk7_fourth_harmonic_overlap(f), f"{f} should not trigger RK-7")

    def test_regulatory_affected_range(self):
        _, cfg = _cfg()
        lo, hi = ev.rk7_affected_range(cfg)
        self.assertEqual((lo, hi), (614.0, 620.875))
        reg = ev.regulatory_section(cfg)
        self.assertEqual(reg["rk7"]["affected_channel_range_mhz"], [614.0, 620.875])
        self.assertEqual(reg["rk7"]["harmonic_span_mhz"], [2456.0, 2483.5])
        self.assertEqual(reg["rk7"]["harmonic_order"], 4)

    def test_link_channel_rk7_advisory(self):
        def mut617(show):
            show[0]["uhf_channel_mhz"] = 617.5
        pay = _report_with(mut617)
        self.assertTrue(pay["link_matrix"][0]["rk7_advisory"])
        self.assertEqual(pay["link_matrix"][0]["harmonic_mhz"], 2470.0)
        self.assertEqual(pay["link_matrix"][0]["overall"], "PASS")  # advisory != FAIL

        def mut650(show):
            show[0]["uhf_channel_mhz"] = 650.0
        pay = _report_with(mut650)
        self.assertFalse(pay["link_matrix"][0]["rk7_advisory"])

    def test_working_set_scan_rk7(self):
        _, cfg = _cfg()
        reg = ev.regulatory_section(cfg)
        scan = {x["carrier_mhz"]: x for x in reg["working_set_scan"]}
        self.assertTrue(scan[618.0]["rk7_advisory"])   # 4*618 = 2472 in ISM
        self.assertFalse(scan[650.0]["rk7_advisory"])  # 4*650 = 2600 > 2483.5
        self.assertEqual(reg["rk7"]["advisory_carriers_mhz"], [618.0])

    def test_nominal_show_has_advisory_but_passes(self):
        pay = ev.run_all(links=16, seed=42)
        self.assertGreater(pay["summary"]["rk7_advisory_links"], 0)
        self.assertEqual(pay["summary"]["show_verdict"], "PASS")
        self.assertEqual(pay["overall_verdict"], "PASS")


class ReportTests(unittest.TestCase):
    def test_payload_schema_and_zero_fallbacks(self):
        pay = ev.run_all(links=16, seed=7)
        for k in ("tool", "seed", "links", "fallback_count", "yaml_files", "gates",
                  "fleet", "d2_venue", "link_matrix", "summary", "regime_sweep",
                  "regulatory", "verdicts", "overall_verdict", "assumptions",
                  "param_provenance"):
            self.assertIn(k, pay)
        self.assertEqual(pay["fallback_count"], 0)
        self.assertEqual(pay["overall_verdict"], "PASS")
        self.assertEqual(pay["tool"], "eval_m4_m6_compliance")
        self.assertEqual(len(pay["link_matrix"]), 16)
        json.dumps(pay)  # must be serialisable

    def test_determinism_same_seed(self):
        a = ev.run_all(links=16, seed=11)
        b = ev.run_all(links=16, seed=11)
        self.assertEqual(json.dumps(a, sort_keys=True), json.dumps(b, sort_keys=True))

    def test_different_seed_changes_telemetry(self):
        a = ev.run_all(links=16, seed=11)
        b = ev.run_all(links=16, seed=12)
        self.assertNotEqual(json.dumps(a["link_matrix"], sort_keys=True),
                            json.dumps(b["link_matrix"], sort_keys=True))

    def test_cli_writes_json_and_md(self):
        with tempfile.TemporaryDirectory() as td:
            jp = os.path.join(td, "m4m6.json")
            mp = os.path.join(td, "m4m6.md")
            r = subprocess.run(
                [sys.executable, "tools/eval_m4_m6_compliance.py", "--links", "16",
                 "--seed", "42", "--out-json", jp, "--out-md", mp],
                cwd=ROOT, capture_output=True, text=True)
            self.assertEqual(r.returncode, 0, r.stderr)
            self.assertTrue(os.path.exists(jp))
            self.assertTrue(os.path.exists(mp))
            with open(jp, encoding="utf-8") as f:
                pay = json.load(f)
            self.assertEqual(pay["fallback_count"], 0)
            self.assertEqual(pay["seed"], 42)
            self.assertEqual(pay["links"], 16)
            self.assertEqual(pay["overall_verdict"], "PASS")
            self.assertIn("regulatory", pay)
            with open(mp, encoding="utf-8") as f:
                md = f.read()
            self.assertIn("fallback_count: 0", md)
            self.assertIn("RK-7", md)
            self.assertIn("live link matrix", md)
            self.assertIn("620.875", md)
            self.assertIn("650.0", md)


if __name__ == "__main__":
    unittest.main()
