"""Unit and integration tests for tools/wmas_workbench.py (stdlib unittest + numpy).

Covers: strict zero-fallback YAML loading, 16.0 MHz standby separation anchor
(CTRL-12), spectrum scan CSV ingestion & RK-7 / Quad-Link FHSS flagging,
working-set + standby deployment & Map 0 fallback, D7 100-frame (50 ms) preload
scheduling boundaries, autonomous RK-2 remap verification, live link matrix
state tracking, IMDA regulatory audit SHA-256 export, malformed CSV rejection,
and CLI subprocess behavior.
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

from tools import wmas_workbench as wb  # noqa: E402


def _write_csv(path, headers, rows):
    with open(path, "w", encoding="utf-8", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(headers)
        w.writerows(rows)


class ParamContractTests(unittest.TestCase):
    def test_zero_fallback_and_locked_anchors(self):
        pay = wb.run_workflow("show", root=ROOT, seed=42)
        self.assertEqual(pay["fallback_count"], 0)
        anc = pay["param_anchors"]
        # Params win: CTRL-12 / ctrl_plane.yaml fixes 16.0 MHz (NOT 12 MHz).
        self.assertEqual(anc["remap_standby_min_sep_mhz"], 16.0)
        self.assertEqual(anc["ctrl_default_map_id"], 0)
        self.assertEqual(anc["d7_mesh_preload_lead_frames"], 100)
        self.assertEqual(anc["d7_mesh_preload_lead_ms"], 50.0)
        self.assertEqual(anc["frames_per_s"], 2000)

    def test_missing_param_raises_nonzero_fallback(self):
        p = wb.StrictParamStore(ROOT)
        with self.assertRaises(KeyError):
            p.get("nonexistent_workbench_param_xyz")
        self.assertEqual(p.fallback_count, 1)

    def test_missing_yaml_file_raises(self):
        with tempfile.TemporaryDirectory() as td:
            pdir = os.path.join(td, "params")
            os.makedirs(pdir)
            for fn in wb.REQUIRED_FILES:
                if fn == "ctrl_plane.yaml":
                    continue
                shutil.copy(os.path.join(ROOT, "params", fn), os.path.join(pdir, fn))
            with self.assertRaises(KeyError):
                wb.StrictParamStore(td)

    def test_layer_drift_detected_if_standby_sep_altered(self):
        with tempfile.TemporaryDirectory() as td:
            pdir = os.path.join(td, "params")
            os.makedirs(pdir)
            for fn in os.listdir(os.path.join(ROOT, "params")):
                if fn.endswith(".yaml") or fn.endswith(".csv"):
                    shutil.copy(os.path.join(ROOT, "params", fn), os.path.join(pdir, fn))
            cp_path = os.path.join(pdir, "ctrl_plane.yaml")
            with open(cp_path, encoding="utf-8") as fh:
                txt = fh.read().replace(
                    "remap_standby_min_sep_mhz: {value: 16.0,",
                    "remap_standby_min_sep_mhz: {value: 12.0,",
                )
            with open(cp_path, "w", encoding="utf-8") as fh:
                fh.write(txt)
            with self.assertRaises(ValueError):
                wb.load_context(td)


class SpectrumScanTests(unittest.TestCase):
    def test_rk7_flags_center_and_edge_overlap_and_quadlink(self):
        r618 = wb.rk7_harmonic_assessment(618.0, 6.90)
        self.assertTrue(r618["rk7_center_overlap"])
        self.assertTrue(r618["rk7_band_overlap"])
        self.assertTrue(r618["rk7_any_overlap"])
        self.assertTrue(len(r618["rk7_quadlink_channels"]) > 0)

        # 623.0 MHz: center 4*623 = 2492 (outside ISM), lower edge 4*(623-3.45)=2478.2 (inside ISM!)
        r623 = wb.rk7_harmonic_assessment(623.0, 6.90)
        self.assertFalse(r623["rk7_center_overlap"])
        self.assertTrue(r623["rk7_band_overlap"])
        self.assertTrue(r623["rk7_any_overlap"])

        # 600.0 MHz (out of UHF band): 4*600 = 2400.0 hits the exact ISM lower boundary
        r600 = wb.rk7_harmonic_assessment(600.0, 6.90)
        self.assertTrue(r600["rk7_center_overlap"])
        self.assertEqual(r600["center_harmonic_mhz"], 2400.0)

        r650 = wb.rk7_harmonic_assessment(650.0, 6.90)
        self.assertFalse(r650["rk7_any_overlap"])
        self.assertEqual(r650["rk7_quadlink_channels"], [])

    def test_scan_csv_scoring_and_rk7_deprioritization(self):
        with tempfile.TemporaryDirectory() as td:
            path = os.path.join(td, "scan.csv")
            _write_csv(
                path,
                wb.SCAN_CSV_COLUMNS,
                [
                    [618.0, -99.5, -94.0, 2.0, "false"],  # same RF, RK-7 center hit
                    [650.0, -99.5, -94.0, 2.0, "false"],  # clean
                    [666.0, -99.5, -92.0, 5.0, "false"],  # clean, slightly worse
                    [674.0, -99.5, -95.0, 1.0, "true"],   # in use -> ineligible
                    [590.0, -99.5, -95.0, 1.0, "false"],  # out of band, 4th harm 2360 MHz (non-RK-7)
                ],
            )
            p, cfg = wb.load_context(ROOT)
            scan = wb.run_scan(p, cfg, scan_csv=path)
            self.assertEqual(scan["verdict"], "PASS")
            self.assertEqual(scan["scan_source"], "csv")
            self.assertIsNotNone(scan["scan_sha256"])
            self.assertEqual(scan["eligible_count"], 3)
            self.assertEqual(scan["ranked_eligible_mhz"][0], 650.0)
            self.assertEqual(scan["rk7_flagged_carriers_mhz"], [618.0])
            by_c = {r["carrier_mhz"]: r for r in scan["candidates"]}
            self.assertIn("RK7_4TH_HARMONIC_OVERLAP", by_c[618.0]["flags"])
            self.assertIn("CHANNEL_IN_USE", by_c[674.0]["flags"])
            self.assertIn("OUT_OF_BAND_RQ14", by_c[590.0]["flags"])

    def test_malformed_scan_csv_rejected(self):
        with tempfile.TemporaryDirectory() as td:
            bad_hdr = os.path.join(td, "bad_hdr.csv")
            _write_csv(bad_hdr, ["carrier_mhz", "noise"], [[650.0, -99.0]])
            with self.assertRaises(wb.WorkbenchInputError):
                wb.load_scan_csv(bad_hdr)

            bad_nan = os.path.join(td, "bad_nan.csv")
            _write_csv(bad_nan, wb.SCAN_CSV_COLUMNS, [[650.0, "nan", -94.0, 2.0, "false"]])
            with self.assertRaises(wb.WorkbenchInputError):
                wb.load_scan_csv(bad_nan)

            bad_occ = os.path.join(td, "bad_occ.csv")
            _write_csv(bad_occ, wb.SCAN_CSV_COLUMNS, [[650.0, -99.0, -94.0, 120.0, "false"]])
            with self.assertRaises(wb.WorkbenchInputError):
                wb.load_scan_csv(bad_occ)


class DeployAndHopTests(unittest.TestCase):
    def test_deploy_enforces_16mhz_standby_sep_boundary(self):
        p, cfg = wb.load_context(ROOT)
        scan = wb.run_scan(p, cfg, seed=42)
        # 15.9 MHz separation MUST FAIL (params remap_standby_min_sep_mhz == 16.0)
        d_fail = wb.run_deploy(p, cfg, scan, primary_mhz=650.0, standby_mhz=665.9)
        self.assertEqual(d_fail["verdict"], "FAIL")
        self.assertFalse(d_fail["standby_separation_ok"])
        # Exact 16.0 MHz separation MUST PASS
        d_pass = wb.run_deploy(p, cfg, scan, primary_mhz=650.0, standby_mhz=666.0)
        self.assertEqual(d_pass["verdict"], "PASS")
        self.assertTrue(d_pass["standby_separation_ok"])
        self.assertEqual(d_pass["default_map_id"], 0)
        self.assertEqual(d_pass["dl_ctrl_sc"]["payload_bits"], 80)
        self.assertTrue(d_pass["dl_ctrl_sc"]["crc_ok"])

    def test_deploy_8pair_mode_rq18_density(self):
        p, cfg = wb.load_context(ROOT)
        scan = wb.run_scan(p, cfg, seed=42)
        dep = wb.run_deploy(p, cfg, scan, mode="8pair")
        self.assertEqual(dep["verdict"], "PASS")
        self.assertEqual(dep["total_tdd_channels"], 22)
        self.assertTrue(dep["tdd_density_ok"])

    def test_deploy_rejects_reserved_map0_for_working_map(self):
        p, cfg = wb.load_context(ROOT)
        scan = wb.run_scan(p, cfg, seed=42)
        with self.assertRaises(wb.WorkbenchInputError):
            wb.run_deploy(p, cfg, scan, working_map_id=0)

    def test_hop_d7_preload_lead_boundary_and_split_brain_fallback(self):
        p, cfg = wb.load_context(ROOT)
        scan = wb.run_scan(p, cfg, seed=42)
        dep = wb.run_deploy(p, cfg, scan)

        # Exactly 100 frames (50.0 ms) lead -> PASS
        h_ok = wb.run_hop(p, cfg, dep, current_frame=1000, target_frame=1200, ack_frame=1100)
        self.assertEqual(h_ok["verdict"], "PASS")
        self.assertTrue(h_ok["d7_lead_ok"])
        self.assertEqual(h_ok["actual_lead_frames"], 100)
        self.assertEqual(h_ok["actual_lead_ms"], 50.0)
        self.assertFalse(h_ok["split_brain_fallback_active"])
        self.assertEqual(h_ok["coex_gating"]["mic_rx_duty_pct"], 5.75)
        self.assertTrue(h_ok["autonomous_remap"]["ok"])
        self.assertTrue(h_ok["autonomous_remap"]["float_vs_fixed_exact_match"])

        # 99 frames (49.5 ms) lead -> FAIL and deterministic Map 0 fallback
        h_late = wb.run_hop(p, cfg, dep, current_frame=1000, target_frame=1200, ack_frame=1101)
        self.assertEqual(h_late["verdict"], "FAIL")
        self.assertFalse(h_late["d7_lead_ok"])
        self.assertTrue(h_late["split_brain_fallback_active"])
        self.assertEqual(h_late["effective_map_id"], 0)
        self.assertEqual(h_late["fallback_reason"], "D7_PRELOAD_LEAD_VIOLATION")

        # Simulated total mesh loss -> FAIL and Map 0 fallback
        h_loss = wb.run_hop(p, cfg, dep, current_frame=1000, target_frame=1200, simulated_loss=True)
        self.assertEqual(h_loss["verdict"], "FAIL")
        self.assertTrue(h_loss["split_brain_fallback_active"])
        self.assertEqual(h_loss["effective_map_id"], 0)
        self.assertEqual(h_loss["fallback_reason"], "MESH_LOSS_SPLIT_BRAIN")

        # Extended RX D7 alt reports 51.75% duty
        h_ext = wb.run_hop(p, cfg, dep, device_mode="extended_rx")
        self.assertEqual(h_ext["coex_gating"]["mic_rx_duty_pct"], 51.75)


class ShowAuditAndCliTests(unittest.TestCase):
    def test_full_show_happy_path_deterministic(self):
        a = wb.run_workflow("show", root=ROOT, seed=42)
        b = wb.run_workflow("show", root=ROOT, seed=42)
        self.assertEqual(a["overall_verdict"], "PASS")
        self.assertEqual(a["fallback_count"], 0)
        self.assertEqual(json.dumps(a, sort_keys=True), json.dumps(b, sort_keys=True))
        self.assertEqual(len(a["audit"]["audit_log_sha256"]), 64)
        self.assertEqual(a["audit"]["operational_state_counts"]["DEGRADED_FAIL"], 0)
        self.assertEqual(a["audit"]["operational_state_counts"]["ACTIVE_PRIMARY"], 16)
        # Deployed primary & standby should avoid RK-7 channel 618 MHz automatically.
        self.assertFalse(a["deploy"]["primary_rk7"]["rk7_any_overlap"])
        self.assertFalse(a["deploy"]["standby_rk7"]["rk7_any_overlap"])

    def test_telemetry_csv_failure_flags_degraded_link_and_imda(self):
        with tempfile.TemporaryDirectory() as td:
            telem = os.path.join(td, "telem.csv")
            _write_csv(
                telem,
                wb.TELEMETRY_CSV_COLUMNS,
                [
                    [0, "beltpack", 1, 618.0, 120.0, 25.0, 0.2, 0.3, 18.0, 17.5, 18.0, -40.0],
                    [1, "mic", 1, 650.0, 120.0, 25.0, 0.2, 0.3, 18.0, 22.0, 18.0, -40.0],  # > 19.15 EIRP
                ],
            )
            pay = wb.run_workflow("show", root=ROOT, telemetry_csv=telem, primary_mhz=618.0, standby_mhz=650.0)
            self.assertEqual(pay["overall_verdict"], "FAIL")
            self.assertEqual(pay["audit"]["operational_state_counts"]["DEGRADED_FAIL"], 1)
            imda = {e["id"]: e for e in pay["audit"]["imda_audit_log"]}
            self.assertEqual(imda["IMDA-ITEM-1"]["verdict"], "FAIL")
            self.assertEqual(imda["RK-7-HARMONIC-GUARD"]["regulatory_status"], "ADVISORY_FLAGGED")

    def test_cli_outputs_and_exit_codes(self):
        with tempfile.TemporaryDirectory() as td:
            jp = os.path.join(td, "wb.json")
            mp = os.path.join(td, "wb.md")
            r = subprocess.run(
                [sys.executable, "tools/wmas_workbench.py", "show", "--out-json", jp, "--out-md", mp],
                cwd=ROOT, capture_output=True, text=True,
            )
            self.assertEqual(r.returncode, 0, r.stderr)
            with open(jp, encoding="utf-8") as fh:
                doc = json.load(fh)
            self.assertEqual(doc["overall_verdict"], "PASS")
            self.assertEqual(doc["fallback_count"], 0)
            with open(mp, encoding="utf-8") as fh:
                md = fh.read()
            self.assertIn("fallback_count: 0", md)
            self.assertIn("IMDA-ITEM-1", md)

            # Separation failure -> exit code 1
            r_fail = subprocess.run(
                [sys.executable, "tools/wmas_workbench.py", "deploy",
                 "--primary-mhz", "650.0", "--standby-mhz", "662.0"],
                cwd=ROOT, capture_output=True, text=True,
            )
            self.assertEqual(r_fail.returncode, 1)

            # Malformed CSV -> exit code 2
            bad = os.path.join(td, "bad.csv")
            _write_csv(bad, ["wrong"], [[1]])
            r_err = subprocess.run(
                [sys.executable, "tools/wmas_workbench.py", "scan", "--scan-csv", bad],
                cwd=ROOT, capture_output=True, text=True,
            )
            self.assertEqual(r_err.returncode, 2)


if __name__ == "__main__":
    unittest.main()
