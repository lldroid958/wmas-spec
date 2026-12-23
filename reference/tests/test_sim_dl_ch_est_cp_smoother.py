"""Unit tests for tools/sim_dl_ch_est_cp_smoother.py (stdlib unittest + numpy).

Covers: iterative-port parity vs the frozen wmas_ref.zc_sync.dl_dft_cp_smooth,
converged CP-window fixed point + strict [0..cp-1] time support, Symbol-0 ZC
smoothing gain vs raw LS, the SR-1 gate at the repo delay-spread boundary and
at the brief's 250 ns point (K=0 dB), excess-delay-beyond-CP FAIL, staggered
pilot schedule parity vs params, zero YAML fallbacks, determinism, and a
quick CLI JSON/Markdown smoke test.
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
from wmas_ref import phy_alloc as pa  # noqa: E402
from wmas_ref import zc_sync as zs  # noqa: E402
import tools.sim_dl_ch_est_cp_smoother as sim  # noqa: E402


def _mk_cfg(seed=42, trials=32, quick=False):
    p = sim.ParamStore(ROOT)
    p.require(sim.REQUIRED_PARAMS)
    cfg = sim.build_config(p, seed, trials, quick)
    sm = sim.CpSmoother(cfg.active_bins, cfg.n_fft, cfg.cp_samples)
    return p, cfg, sm


def _scen(tau, snr, k=0.0, region="in_gate", expected=True):
    return sim.Scenario(f"test_tau{tau:g}_snr{snr:g}", tau, snr, k, region, expected)


class SmootherTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.p, cls.cfg, cls.sm = _mk_cfg()
        cls.aidx_nat = np.asarray(cls.cfg.active_bins) % cls.cfg.n_fft

    def test_iterative_port_matches_reference(self):
        rng = np.random.default_rng(123)
        n = len(self.cfg.active_bins)
        obs = rng.normal(size=n) + 1j * rng.normal(size=n)
        ref = zs.dl_dft_cp_smooth(self.cfg.active_bins, list(obs), iters=8)
        mine = sim.dft_cp_smooth_iterative(self.cfg.active_bins, obs,
                                           self.cfg.n_fft, self.cfg.cp_samples, 8)
        self.assertLess(float(np.max(np.abs(np.asarray(ref) - mine))), 1e-9)

    def test_converged_smoother_is_iteration_fixed_point(self):
        rng = np.random.default_rng(7)
        cp, nfft = self.cfg.cp_samples, self.cfg.n_fft
        h = np.zeros(nfft, dtype=complex)
        h[:cp] = (rng.normal(size=cp) + 1j * rng.normal(size=cp)) / np.sqrt(2.0)
        big_h = np.fft.fft(h)
        truth = big_h[self.sm.active_fft]
        est = self.sm.smooth(big_h[self.sm.active_fft])
        # Closed-form converged fit is exact on a noiseless CP-supported channel.
        self.assertLess(sim.nmse_db(est[self.sm.active_fft], truth), -120.0)
        obs_nat = big_h[self.aidx_nat]
        it8 = sim.dft_cp_smooth_iterative(self.cfg.active_bins, obs_nat, nfft, cp, 8)
        it4096 = sim.dft_cp_smooth_iterative(self.cfg.active_bins, obs_nat, nfft, cp, 4096)
        # iters=8 leaves a large extrapolation bias floor; long iteration converges
        # toward the closed-form fixed point.
        self.assertGreater(sim.nmse_db(it8, big_h[self.aidx_nat]), -40.0)
        self.assertLess(sim.nmse_db(it4096, big_h[self.aidx_nat]), -50.0)
        rel = float(np.max(np.abs(it4096 - est[self.aidx_nat])) /
                    np.max(np.abs(big_h[self.aidx_nat])))
        self.assertLess(rel, 2e-2)

    def test_time_support_strictly_within_cp(self):
        rng = np.random.default_rng(5)
        n = len(self.cfg.active_bins)
        obs = rng.normal(size=n) + 1j * rng.normal(size=n)
        est = self.sm.smooth(obs)
        td = np.fft.ifft(est)
        self.assertLess(float(np.max(np.abs(td[self.cfg.cp_samples:]))), 1e-12)


class ChannelTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.p, cls.cfg, cls.sm = _mk_cfg()

    def test_pdp_unit_power_and_realized_spread(self):
        for tau in (100.0, 200.0, 250.0):
            pdp, info = sim.make_pdp(tau, self.cfg.ts_ns, self.cfg.cp_samples)
            self.assertAlmostEqual(float(pdp.sum()), 1.0, places=12)
            self.assertLess(abs(info["tau_rms_ns_realized"] - tau) / tau, 0.10)
            self.assertLessEqual(info["n_taps"], self.cfg.cp_samples)
            self.assertEqual(info["pdp_power_beyond_cp"], 0.0)

    def test_short_tau_discretization_visible(self):
        pdp, info = sim.make_pdp(25.0, self.cfg.ts_ns, self.cfg.cp_samples)
        self.assertGreaterEqual(info["n_taps"], 1)
        self.assertLess(info["tau_rms_ns_realized"], 25.0)

    def test_stress_pdp_exceeds_cp(self):
        pdp, info = sim.make_pdp(self.cfg.stress_tau_ns, self.cfg.ts_ns, self.cfg.cp_samples)
        self.assertGreater(len(pdp), self.cfg.cp_samples)
        self.assertGreater(info["pdp_power_beyond_cp"], 0.05)


class GateTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.p, cls.cfg, cls.sm = _mk_cfg()

    def _run(self, tau, snr, k=0.0, trials=32, region="in_gate", expected=True):
        return sim.run_scenario(_scen(tau, snr, k, region, expected),
                                self.cfg, self.sm, scen_idx=0, trials=trials)

    def test_smoothing_reduces_nmse_sym0(self):
        row = self._run(100.0, self.cfg.snr_low_db, trials=24)
        self.assertLess(row["nmse_sym0_db"], row["nmse_raw_ls_db"])
        # Theoretical CP projection noise gain ~ 10*log10(184/20) = 9.64 dB.
        self.assertGreater(row["smoothing_gain_db"], 6.0)

    def test_tau_250ns_k0_meets_gate(self):
        # Brief's 250 ns point, evaluated against the repo (params) gate.
        for snr in (self.cfg.snr_low_db, self.cfg.snr_nominal_db):
            row = self._run(250.0, snr, trials=32, region="beyond_gate", expected=None)
            self.assertLessEqual(row["nmse_refined_db"], self.cfg.gate_nmse_db)
            self.assertTrue(row["gate_pass"])

    def test_gate_tau_max_k0_meets_gate(self):
        for snr in (self.cfg.snr_low_db, self.cfg.snr_nominal_db):
            row = self._run(self.cfg.gate_tau_max_ns, snr, trials=32)
            self.assertLessEqual(row["nmse_refined_db"], self.cfg.gate_nmse_db)
            self.assertTrue(row["gate_pass"])
        nom = self._run(self.cfg.gate_tau_max_ns, self.cfg.snr_nominal_db, trials=32)
        # Consistency with the repo's claimed dl_est_nmse_200ns_k0_db (allow 2 dB).
        self.assertLessEqual(nom["nmse_refined_db"], self.cfg.nmse_claim_200ns_db + 2.0)

    def test_excess_delay_stress_fails_gate(self):
        row = self._run(self.cfg.stress_tau_ns, self.cfg.snr_nominal_db,
                        trials=16, region="stress", expected=False)
        self.assertGreater(row["nmse_refined_db"], self.cfg.gate_nmse_db)
        self.assertFalse(row["gate_pass"])
        self.assertEqual(row["verdict"], "PASS")  # failed the gate exactly as expected
        in_gate = self._run(self.cfg.gate_tau_max_ns, self.cfg.snr_nominal_db, trials=16)
        self.assertGreater(row["nmse_refined_db"] - in_gate["nmse_refined_db"], 10.0)

    def test_refinement_improves_sym0(self):
        row = self._run(self.cfg.gate_tau_max_ns, self.cfg.snr_nominal_db, trials=32)
        self.assertGreater(row["refinement_gain_db"], 0.0)
        self.assertLessEqual(row["nmse_refined_db"], row["nmse_sym0_db"])


class AllocParityTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.p, cls.cfg, cls.sm = _mk_cfg()

    def test_stagger_step_matches_params(self):
        self.assertEqual(pa.DL_PILOT_STAGGER_STEP, int(self.p.get("dl_pilot_stagger_step")))
        self.assertEqual(self.cfg.stagger_step, int(self.p.get("dl_pilot_stagger_step")))

    def test_unique_pilot_bins_per_frame(self):
        want = int(self.p.get("dl_pilot_unique_per_frame"))
        u07 = set(b for s in range(8) for b in pa.dl_pilots_for_symbol(s))
        u18 = set(b for s in range(1, 9) for b in pa.dl_pilots_for_symbol(s))
        self.assertEqual(len(u07), want)
        self.assertEqual(len(u18), want)

    def test_pilot_count_per_symbol(self):
        for s in range(9):
            self.assertEqual(len(pa.dl_pilots_for_symbol(s)), int(self.p.get("pilots_dl")))


class ParamTests(unittest.TestCase):
    def test_zero_fallback_count(self):
        p, cfg, _ = _mk_cfg()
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
        p.require(sim.REQUIRED_PARAMS)  # must not raise
        self.assertEqual(p.fallback_count, 0)

    def test_gates_loaded_from_params_not_brief(self):
        p, cfg, _ = _mk_cfg()
        self.assertEqual(cfg.gate_nmse_db, float(p.get("dl_nmse_gate_db")))
        self.assertEqual(cfg.gate_tau_max_ns, float(p.get("dl_est_tau_rms_max_ns")))
        self.assertEqual(cfg.stagger_step, int(p.get("dl_pilot_stagger_step")))
        self.assertEqual(cfg.n_fft, int(p.get("fft_n")))
        self.assertEqual(cfg.f_s, float(p.get("f_s")))


class DeterminismTests(unittest.TestCase):
    def test_same_seed_identical_rows(self):
        _, cfg, sm = _mk_cfg(seed=42)
        sc = _scen(cfg.gate_tau_max_ns, cfg.snr_nominal_db)
        r1 = sim.run_scenario(sc, cfg, sm, scen_idx=3, trials=6)
        r2 = sim.run_scenario(sc, cfg, sm, scen_idx=3, trials=6)
        self.assertEqual(r1, r2)

    def test_different_seed_differs(self):
        _, cfg_a, sm = _mk_cfg(seed=42)
        _, cfg_b, _ = _mk_cfg(seed=43)
        sc = _scen(cfg_a.gate_tau_max_ns, cfg_a.snr_nominal_db)
        ra = sim.run_scenario(sc, cfg_a, sm, scen_idx=3, trials=6)
        rb = sim.run_scenario(sc, cfg_b, sm, scen_idx=3, trials=6)
        self.assertNotEqual(ra["nmse_refined_db"], rb["nmse_refined_db"])


class CliSmokeTests(unittest.TestCase):
    def test_cli_writes_json_and_md(self):
        p = sim.ParamStore(ROOT)
        gate = float(p.get("dl_nmse_gate_db"))
        with tempfile.TemporaryDirectory() as td:
            jp = os.path.join(td, "report.json")
            mp = os.path.join(td, "report.md")
            r = subprocess.run(
                [sys.executable, "tools/sim_dl_ch_est_cp_smoother.py",
                 "--trials", "8", "--quick", "--seed", "7",
                 "--out-json", jp, "--out-md", mp],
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
            self.assertIn("M2-PHY-1", payload["gate_ids"])
            self.assertIn("SR-1", payload["gate_ids"])
            self.assertEqual(payload["gates"]["dl_nmse_gate_db"], gate)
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
            for token in ("M2-PHY-1", "SR-1", "fallback_count=0", str(gate), "Assumptions"):
                self.assertIn(token, md)


if __name__ == "__main__":
    unittest.main()
