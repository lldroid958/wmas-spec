#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Unit tests for tools/budget_rf_linearity.py (Task 12, Area 1 / M3-RF-1 / D6).

Run:
    python -m unittest reference/tests/test_budget_rf_linearity.py -v

Hand-calculated Friis / IIP3 examples are computed independently in the test
(no reuse of the tool's own cascade code). LINK-05 / LINK-12 parity is checked
against BOTH the live params and the documented constants 30.2 / 33.3 dB.
All placeholder RF values used here are test fixtures, not datasheet claims.
"""
import json
import math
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

from tools import budget_rf_linearity as brl  # noqa: E402

TOOL = os.path.join(ROOT, "tools", "budget_rf_linearity.py")


def mk_profile(stages, name="test_chain"):
    return brl.normalize_profile({"name": name, "stages": stages})


def st(name, gain, nf, iip3=None, p1db=None, kind=None, rej=None):
    d = {"name": name, "gain_db": gain, "nf_db": nf}
    if iip3 is not None:
        d["iip3_dbm"] = iip3
    if p1db is not None:
        d["p1db_dbm"] = p1db
    if kind is not None:
        d["kind"] = kind
    if rej is not None:
        d["rejection_db"] = rej
    return d


class FriisTests(unittest.TestCase):
    def test_two_stage_hand_calculated(self):
        # LNA: G=20 dB, NF=2 dB -> RX: G=10 dB, NF=6 dB.
        # F = 10^0.2 + (10^0.6 - 1)/10^2 ; NF = 10*log10(F)
        stages = mk_profile([st("lna", 20.0, 2.0, 10.0, kind="active"),
                             st("rx", 10.0, 6.0, 0.0, kind="active")])["stages"]
        f_hand = 10 ** 0.2 + (10 ** 0.6 - 1.0) / 100.0
        nf_hand = 10.0 * math.log10(f_hand)
        self.assertAlmostEqual(brl.friis_nf_db(stages), nf_hand, places=9)
        self.assertAlmostEqual(nf_hand, 2.0809, places=3)

    def test_three_stage_hand_calculated_with_front_loss(self):
        # Loss 2 dB (F=10^0.2, g=10^-0.2) -> LNA G15 NF1.5 -> RX G20 NF7.
        stages = mk_profile([st("saw", -2.0, 2.0, kind="passive"),
                             st("lna", 15.0, 1.5, 10.0, kind="active"),
                             st("rx", 20.0, 7.0, 0.0, kind="active")])["stages"]
        g1 = 10 ** (-0.2)
        f_hand = 10 ** 0.2 + (10 ** 0.15 - 1.0) / g1 \
            + (10 ** 0.7 - 1.0) / (g1 * 10 ** 1.5)
        nf_hand = 10.0 * math.log10(f_hand)
        self.assertAlmostEqual(brl.friis_nf_db(stages), nf_hand, places=9)
        self.assertAlmostEqual(nf_hand, 3.8737, places=3)

    def test_passive_nf_mismatch_is_loud(self):
        with self.assertRaises(brl.ParamError):
            mk_profile([st("bad_passive", -2.0, 0.5, kind="passive")])
        with self.assertRaises(brl.ParamError):
            mk_profile([st("active_no_iip3", 20.0, 2.0, kind="active")])


class IIP3Tests(unittest.TestCase):
    def test_two_stage_hand_calculated(self):
        # G1=10 dB, IIP3_1=+10 dBm ; G2=20 dB, IIP3_2=+20 dBm.
        # 1/iip3 = 1/10 + 10/100 = 0.2 mW^-1 -> IIP3 = 10log10(5) = 6.9897 dBm
        stages = mk_profile([st("s1", 10.0, 3.0, 10.0, kind="active"),
                             st("s2", 20.0, 5.0, 20.0, kind="active")])["stages"]
        inv_hand = 1.0 / 10.0 + 10.0 / 100.0
        iip3_hand = -10.0 * math.log10(inv_hand)
        self.assertAlmostEqual(brl.cascade_iip3_dbm(stages), iip3_hand, places=9)
        self.assertAlmostEqual(iip3_hand, 6.9897, places=3)

    def test_three_stage_hand_calculated(self):
        # G = [10,15,20] dB, IIP3 = [+10,+15,+25] dBm.
        # 1/iip3 = 1/10 + 10/10^1.5 + (10*10^1.5)/10^2.5
        stages = mk_profile([st("s1", 10.0, 3.0, 10.0, kind="active"),
                             st("s2", 15.0, 4.0, 15.0, kind="active"),
                             st("s3", 20.0, 6.0, 25.0, kind="active")])["stages"]
        inv_hand = 0.1 + 10.0 / 10 ** 1.5 + (10.0 * 10 ** 1.5) / 10 ** 2.5
        iip3_hand = -10.0 * math.log10(inv_hand)
        self.assertAlmostEqual(brl.cascade_iip3_dbm(stages), iip3_hand, places=9)
        self.assertAlmostEqual(iip3_hand, -1.5115, places=3)
        # Coherent worst case can only be worse (lower IIP3) than power sum.
        self.assertLessEqual(brl.cascade_iip3_dbm(stages, coherent=True),
                             brl.cascade_iip3_dbm(stages) + 1e-9)

    def test_p1db_default_and_min_rule(self):
        # Default p1db = iip3 - 9.6. Stage2: IIP3 +20 -> P1dB +10.4 at its
        # input; referred through G1=10 dB -> +0.4 dBm at chain input.
        # Stage1: P1dB = 10 - 9.6 = +0.4 dBm. Cascade = min(0.4, 0.4) = 0.4.
        stages = mk_profile([st("s1", 10.0, 3.0, 10.0, kind="active"),
                             st("s2", 20.0, 5.0, 20.0, kind="active")])["stages"]
        self.assertAlmostEqual(stages[0]["p1db_dbm"], 0.4, places=9)
        p1db, limiter = brl.cascade_p1db_dbm(stages)
        self.assertAlmostEqual(p1db, 0.4, places=9)
        self.assertIn(limiter, ("s1", "s2"))
        # Explicit per-stage override respected.
        stages2 = mk_profile([st("s1", 10.0, 3.0, 10.0, p1db=-5.0, kind="active"),
                              st("s2", 20.0, 5.0, 20.0, kind="active")])["stages"]
        p1db2, lim2 = brl.cascade_p1db_dbm(stages2)
        self.assertAlmostEqual(p1db2, -5.0, places=9)
        self.assertEqual(lim2, "s1")


class IMD3DesenseTests(unittest.TestCase):
    def test_three_to_one_slope(self):
        iip3, a = -12.0, 7.0
        p0 = -35.0
        d = brl.imd3_dbm(p0 + 1.0, iip3, a) - brl.imd3_dbm(p0, iip3, a)
        self.assertAlmostEqual(d, 3.0, places=9)
        # Filter attenuation enters with slope 3 in blocker domain.
        self.assertAlmostEqual(brl.imd3_dbm(p0, iip3, a),
                               3.0 * p0 - 2.0 * iip3 - 3.0 * a, places=9)

    def test_cap_formula_one_db(self):
        n = -99.5
        cap = brl.interferer_cap_dbm(n, 1.0)
        self.assertAlmostEqual(cap, n + 10.0 * math.log10(10 ** 0.1 - 1.0),
                               places=9)
        self.assertAlmostEqual(brl.noise_rise_db(n, [cap]), 1.0, places=9)

    def test_max_blocker_solver_matches_forward(self):
        for nf, iip3, a in ((6.1, -9.0, 0.0), (4.14, -25.0, 20.0),
                            (4.55, -10.4, 25.0)):
            n = brl.thermal_floor_dbm(nf, 6.9e6)
            pb = brl.max_blocker_dbm(n, iip3, 1.0, a)
            fwd = brl.noise_rise_db(n, [brl.imd3_dbm(pb, iip3, a)])
            self.assertAlmostEqual(fwd, 1.0, places=9)
            self.assertGreater(brl.noise_rise_db(
                n, [brl.imd3_dbm(pb + 1.0, iip3, a)]), 1.0)


class SINRParityTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.p, cls.prov, cls.fb = brl.load_repo_params(ROOT)

    def test_link05_link12_exact_parity(self):
        parity = brl.sinr_parity(self.p)
        self.assertEqual(parity["LINK-05"]["rounded_db"], 30.2)
        self.assertEqual(parity["LINK-05"]["rounded_db"],
                         self.p["dl_sinr_sr1_gate_db"])
        self.assertEqual(parity["LINK-05"]["result"], "PASS")
        self.assertEqual(parity["LINK-12"]["rounded_db"], 33.3)
        self.assertEqual(parity["LINK-12"]["rounded_db"],
                         self.p["dl_sinr_dft_ceiling_db"])
        self.assertEqual(parity["LINK-12"]["result"], "PASS")
        # Independent recompute of the reconciliation expression.
        raw = -10 * math.log10(10 ** (-self.p["dl_snr_nominal_db"] / 10)
                               + 10 ** (self.p["dl_evm_floor_db"] / 10)
                               + 10 ** (self.p["dl_nmse_gate_db"] / 10))
        self.assertEqual(round(raw, 1), 30.2)

    def test_blocker_terms_only_degrade_sinr(self):
        base = brl.effective_sinr_db(42.4, -34.0, -33.0)
        self.assertLess(brl.effective_sinr_db(42.4, -34.0, -33.0,
                                              sir_imd3_db=30.0), base)
        self.assertLess(brl.effective_sinr_db(42.4, -34.0, -33.0,
                                              sir_acs_db=25.0), base)
        # A -200 dB interference contribution is numerically negligible.
        self.assertAlmostEqual(brl.effective_sinr_db(42.4, -34.0, -33.0,
                                                     sir_imd3_db=200.0),
                               base, places=6)


class IMDATests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.p, _, _ = brl.load_repo_params(ROOT)

    def test_task_required_cases(self):
        self.assertEqual(brl.imda_power_check(self.p, 650.0, erp_dbm=17.0)["result"],
                         "PASS")
        self.assertEqual(brl.imda_power_check(self.p, 580.0, erp_dbm=17.0)["result"],
                         "FAIL")
        self.assertEqual(brl.imda_power_check(self.p, 650.0, erp_dbm=18.0)["result"],
                         "FAIL")

    def test_band_edges_and_eirp_path(self):
        self.assertEqual(brl.imda_power_check(self.p, 500.0, erp_dbm=16.9)["band"],
                         "27a")
        self.assertEqual(brl.imda_power_check(self.p, 534.0, erp_dbm=10.0)["band"],
                         "mid_534_614")
        self.assertEqual(brl.imda_power_check(self.p, 614.0, erp_dbm=17.0)["band"],
                         "27d")
        r = brl.imda_power_check(self.p, 650.0, eirp_dbm=19.15)
        self.assertEqual(r["result"], "PASS")
        self.assertAlmostEqual(r["erp_dbm"], 17.0, places=9)
        self.assertEqual(brl.imda_power_check(self.p, 700.0, erp_dbm=17.0)["result"],
                         "FAIL")
        with self.assertRaises(ValueError):
            brl.imda_power_check(self.p, 650.0)


class ParamsTests(unittest.TestCase):
    def test_zero_fallback_count_and_provenance(self):
        p, prov, fb = brl.load_repo_params(ROOT)
        self.assertEqual(fb, 0)
        n_required = sum(len(v) for v in brl.REQUIRED_KEYS.values())
        self.assertEqual(len(p), n_required)
        for fn, keys in brl.REQUIRED_KEYS.items():
            for k in keys:
                self.assertEqual(prov[k]["file"], fn)
        self.assertEqual(p["m3_desense_max_db"], 1.0)
        self.assertEqual(p["dl_snr_nominal_db"], 42.4)

    def test_missing_key_is_hard_error(self):
        with tempfile.TemporaryDirectory() as td:
            os.makedirs(os.path.join(td, "params"))
            for fn in brl.REQUIRED_KEYS:
                src = os.path.join(ROOT, "params", fn)
                with open(src, encoding="utf-8") as fh:
                    txt = fh.read()
                if fn == "verif_gates.yaml":
                    txt = txt.replace("m3_desense_max_db", "m3_renamed_key")
                with open(os.path.join(td, "params", fn), "w",
                          encoding="utf-8") as fh:
                    fh.write(txt)
            with self.assertRaises(brl.ParamError):
                brl.load_repo_params(td)

    def test_yaml_flow_dict_parsing(self):
        with tempfile.TemporaryDirectory() as td:
            path = os.path.join(td, "t.yaml")
            with open(path, "w", encoding="utf-8") as fh:
                fh.write('# comment line\n'
                         'a: {value: 1.0e-7, unit: prob, spec: "X # Y, Z"}\n'
                         'b: {value: -33, unit: dB}\n'
                         'c: {value: [7, 13], unit: index}\n'
                         'd: {value: "3/4", unit: ratio}\n'
                         'e: {value: 614.00, unit: MHz}  # trailing\n')
            doc = brl.parse_yaml_flat(path)
            self.assertAlmostEqual(doc["a"]["value"], 1.0e-7, places=15)
            self.assertEqual(doc["a"]["spec"], "X # Y, Z")
            self.assertEqual(doc["b"]["value"], -33)
            self.assertEqual(doc["c"]["value"], [7, 13])
            self.assertEqual(doc["d"]["value"], "3/4")
            self.assertAlmostEqual(doc["e"]["value"], 614.0, places=9)

    def test_nf_and_fspl_consistency_with_repo(self):
        p, _, _ = brl.load_repo_params(ROOT)
        bw_dl = p["active_sc_dl"] * p["scs"]
        bw_ul = p["ul_slots_per_mic"] * p["ul_slot_data_sc"] * p["scs"]
        self.assertEqual(bw_ul, 937500.0)
        nf_dl = p["dl_noise_floor_dbm"] - (brl.KT_DBM_HZ + 10 * math.log10(bw_dl))
        nf_ul = p["ul_noise_floor_dbm"] - (brl.KT_DBM_HZ + 10 * math.log10(bw_ul))
        self.assertLessEqual(abs(nf_dl - 6.1), 0.06)
        self.assertLessEqual(abs(nf_ul - 6.1), 0.06)
        self.assertLessEqual(abs(brl.thermal_floor_dbm(6.1, bw_dl)
                                 - p["dl_noise_floor_dbm"]), 0.06)
        self.assertLessEqual(abs(brl.thermal_floor_dbm(6.1, bw_ul)
                                 - p["ul_noise_floor_dbm"]), 0.06)
        self.assertLessEqual(abs(brl.fspl_db(650.0, 50.0)
                                 - p["dl_fspl_50m_db"]), 0.05)


class CLITests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.p, _, _ = brl.load_repo_params(ROOT)
        cls.bw_dl = cls.p["active_sc_dl"] * cls.p["scs"]
        cls.bw_ul = cls.p["ul_slots_per_mic"] * cls.p["ul_slot_data_sc"] * cls.p["scs"]

    def _run(self, args):
        return subprocess.run([sys.executable, TOOL] + args, cwd=ROOT,
                              capture_output=True, text=True)

    def test_profile_json_round_trip(self):
        prof = brl.builtin_profiles()["saw_protected"]
        with tempfile.TemporaryDirectory() as td:
            pj = os.path.join(td, "profile.json")
            oj = os.path.join(td, "out.json")
            with open(pj, "w", encoding="utf-8") as fh:
                json.dump(prof, fh)
            r = self._run(["--profile-json", pj, "--out-json", oj])
            self.assertEqual(r.returncode, 0, r.stderr)
            self.assertIn("fallback_count: 0", r.stdout)
            with open(oj, encoding="utf-8") as fh:
                rep = json.load(fh)
            self.assertEqual(rep["fallback_count"], 0)
            self.assertEqual(len(rep["profiles"]), 1)
            got = rep["profiles"][0]
            self.assertEqual(got["source"], "user_json")
            want = brl.run_profile(
                brl.normalize_profile(prof, source="user_json"),
                self.p, self.p["m3_desense_max_db"], self.bw_dl, self.bw_ul)
            for key in ("gain_db", "nf_db", "iip3_dbm", "p1db_in_dbm",
                        "noise_floor_dl_dbm", "sfdr_dl_db"):
                self.assertAlmostEqual(got["cascade"][key],
                                       want["cascade"][key], places=9)

    def test_fail_on_violation_exit_code(self):
        # baseline_eval NF = 6.5 dB > 6.1 dB budget -> >= 1 violation guaranteed.
        r = self._run(["--profile", "baseline_eval", "--fail-on-violation"])
        self.assertEqual(r.returncode, 1, r.stdout + r.stderr)
        r2 = self._run(["--profile", "baseline_eval"])
        self.assertEqual(r2.returncode, 0, r2.stderr)

    def test_desense_limit_override_and_mesh_sweep(self):
        with tempfile.TemporaryDirectory() as td:
            oj = os.path.join(td, "out.json")
            r = self._run(["--profile", "high_linearity_lna",
                           "--desense-limit-db", "0.5", "--out-json", oj])
            self.assertEqual(r.returncode, 0, r.stderr)
            with open(oj, encoding="utf-8") as fh:
                rep = json.load(fh)
            self.assertEqual(rep["desense_limit_db"], 0.5)
            prof = rep["profiles"][0]
            mesh = [x for x in prof["scenarios"] if x["section"] == "mesh_isolation"]
            self.assertEqual(len(mesh), 9)  # 20..60 dB step 5
            for row in mesh:
                self.assertAlmostEqual(row["p_ant_dbm"],
                                       20.0 - row["isolation_db"], places=9)
            rises = [x["desense_cascade_db"] for x in mesh]
            self.assertTrue(all(a >= b for a, b in zip(rises, rises[1:])))
            # Solved 2-tone max blocker row sits exactly at the override gate.
            tt = [x for x in prof["scenarios"]
                  if x["case"] == "max_blocker_at_gate"][0]
            self.assertAlmostEqual(tt["desense_cascade_db"], 0.5, places=9)


if __name__ == "__main__":
    unittest.main()
