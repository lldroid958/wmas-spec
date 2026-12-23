"""Unit tests for tools/sim_c6_outage_hopping.py (stdlib unittest + numpy).

Covers: RemapStateMachine integration parity, C6 run-length edge cases,
clean-channel sanity, single-band vs band-wide monotonicity, deterministic
reproducibility, zero YAML fallbacks, and a quick CLI CSV/JSON smoke test.
"""
import csv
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
from wmas_ref import ctrl_plane as cp  # noqa: E402
import tools.sim_c6_outage_hopping as sim  # noqa: E402


def _cfg(quick=True, seed=20261222, hours=1.0):
    p = sim.ParamStore(ROOT)
    p.require(sim.REQUIRED_PARAMS)
    cfg = sim.build_config(p, seed, hours, quick)
    fer = sim.FerModel.from_params(p)
    return p, cfg, fer


def _count_outages(cfg, fer, depth, dur_frames, bandwide, hopping, n=60, scen=7):
    total = 0
    for i in range(n):
        rng = sim._event_rng(cfg, scen, i)
        pt, st, noise, onset = sim._burst_window(cfg, depth, dur_frames, bandwide, rng)
        r = sim.simulate_window(pt, st, noise, onset, cfg, fer, hopping, True,
                                cp.REMAP_EMA_LAMBDA, cp.REMAP_SWAP_OFFSET_DB, rng)
        total += len(r.outage_runs)
    return total


class RemapParityTests(unittest.TestCase):
    def test_simulator_reuses_real_class(self):
        self.assertIs(sim.cp.RemapStateMachine, cp.RemapStateMachine)
        self.assertIs(sim.cp.select_standby_slot, cp.select_standby_slot)

    def test_swap_dwell_cooldown_return_boundaries(self):
        ref = 42.4
        sm = cp.RemapStateMachine(ref)
        self.assertAlmostEqual(sm.t_swap_db, ref - 3.0)
        self.assertAlmostEqual(sm.t_return_db, ref + 1.0)
        # degrade to 0 dB -> EMA crosses T_swap at the 4th update
        states = [sm.update(0.0) for _ in range(4)]
        self.assertEqual(states, ["primary", "primary", "primary", "standby"])
        self.assertEqual(sm.swaps, 1)
        # recover to 60 dB; dwell forces return at exactly 100 standby frames
        for _ in range(99):
            self.assertEqual(sm.update(60.0), "standby")
        self.assertEqual(sm.update(60.0), "primary")
        self.assertEqual(sm.returns, 1)
        self.assertEqual(sm.standby_frames, 100)
        # cooldown inhibits swap for 100 frames even at 0 dB
        for _ in range(100):
            self.assertEqual(sm.update(0.0), "primary")
        self.assertEqual(sm.update(0.0), "standby")
        self.assertEqual(sm.swaps, 2)

    def test_no_return_before_dwell(self):
        sm = cp.RemapStateMachine(42.4)
        for _ in range(4):
            sm.update(0.0)
        for _ in range(50):
            sm.update(60.0)
        self.assertGreaterEqual(sm.snr_ema, sm.t_return_db)
        self.assertEqual(sm.state, "standby")

    def test_standby_slot_separation(self):
        self.assertEqual(cp.select_standby_slot(650.0, [658.0, 666.0]), 666.0)
        with self.assertRaises(ValueError):
            cp.select_standby_slot(650.0, [655.0, 660.0])


class OutageCounterTests(unittest.TestCase):
    def test_four_frames_not_outage(self):
        self.assertEqual(sim.outage_run_lengths([1] * 4, 4), [])

    def test_five_frames_is_one_outage(self):
        self.assertEqual(sim.outage_run_lengths([1] * 5, 4), [5])

    def test_two_separated_bursts_two_events(self):
        self.assertEqual(sim.outage_run_lengths([1] * 5 + [0] * 3 + [1] * 6, 4), [5, 6])

    def test_threshold_is_strict(self):
        # exactly threshold frames (== 2.0 ms) is NOT > 2 ms
        self.assertEqual(sim.outage_run_lengths([1] * 4, 4), [])
        self.assertEqual(sim.outage_run_lengths([1] * 5, 4), [5])

    def test_empty_and_all_zero(self):
        self.assertEqual(sim.outage_run_lengths([], 4), [])
        self.assertEqual(sim.outage_run_lengths([0] * 100, 4), [])


class CleanChannelTests(unittest.TestCase):
    def test_clean_zero_outages_zero_false_swaps(self):
        p, cfg, fer = _cfg()
        res = sim.clean_sanity(cfg, fer, n_frames=20000, seed=1)
        self.assertEqual(res["outage_events"], 0)
        self.assertEqual(res["false_swaps"], 0)
        self.assertLessEqual(res["total_fer"], 1e-5)

    def test_clean_fer_matches_target_order(self):
        p, cfg, fer = _cfg()
        # at nominal DFT-ceiling effective SINR the analytic FER == frame_loss_target
        ceiling = float(sim.effective_sinr_db(cfg.snr_nominal_db, cfg.evm_db, cfg.nmse_db))
        self.assertAlmostEqual(float(fer.prob(ceiling)), cfg.frame_loss_target, places=12)


class MonotonicityTests(unittest.TestCase):
    def test_single_band_hopping_reduces_outage(self):
        p, cfg, fer = _cfg()
        off = _count_outages(cfg, fer, 25.0, 100, False, False)
        on = _count_outages(cfg, fer, 25.0, 100, False, True)
        self.assertGreater(off, 0)
        self.assertLess(on, off)
        self.assertEqual(on, 0)

    def test_bandwide_hopping_cannot_eliminate(self):
        p, cfg, fer = _cfg()
        off = _count_outages(cfg, fer, 25.0, 100, True, False)
        on = _count_outages(cfg, fer, 25.0, 100, True, True)
        self.assertGreater(off, 0)
        self.assertGreater(on, 0)  # simultaneous fade survives hopping
        self.assertGreaterEqual(on, off * 0.8)

    def test_short_burst_below_threshold_no_outage(self):
        p, cfg, fer = _cfg()
        # 2 ms = 4 frames is not > 2 ms; even a deep burst yields no C6 event
        off = _count_outages(cfg, fer, 25.0, 4, False, False)
        self.assertEqual(off, 0)


class DeterminismTests(unittest.TestCase):
    def test_fixed_seed_reproducible(self):
        p1, cfg1, fer1 = _cfg(seed=42)
        p2, cfg2, fer2 = _cfg(seed=42)
        r1 = sim.collect_rows("burst", cfg1, fer1, p1)
        r2 = sim.collect_rows("burst", cfg2, fer2, p2)
        self.assertEqual(r1, r2)

    def test_different_seed_differs(self):
        pa, ca, fa = _cfg(seed=1)
        pb, cb, fb = _cfg(seed=999)
        ra = sim.collect_rows("shadow", ca, fa, pa)
        rb = sim.collect_rows("shadow", cb, fb, pb)
        self.assertNotEqual(ra, rb)


class YamlFallbackTests(unittest.TestCase):
    def test_zero_fallback_count(self):
        p, cfg, fer = _cfg()
        self.assertEqual(p.fallback_count, 0)
        self.assertEqual(cfg.fallback_count, 0)

    def test_missing_param_raises(self):
        p = sim.ParamStore(ROOT)
        with self.assertRaises(KeyError):
            p.get("definitely_not_a_real_param_xyz")

    def test_required_params_present(self):
        p = sim.ParamStore(ROOT)
        p.require(sim.REQUIRED_PARAMS)  # must not raise
        self.assertEqual(p.fallback_count, 0)

    def test_flow_dict_parsing(self):
        p = sim.ParamStore(ROOT)
        self.assertEqual(p.get("remap_ema_lambda"), 0.98)
        self.assertEqual(p.get("remap_swap_offset_db"), -3.0)
        self.assertEqual(p.get("frame_loss_target"), 1.0e-7)
        self.assertEqual(p.get("frames_per_s"), 2000)
        self.assertEqual(p.get("m5_hop_delivery_pct"), 99.9)


class CliSmokeTests(unittest.TestCase):
    def test_quick_cli_writes_csv_json(self):
        with tempfile.TemporaryDirectory() as td:
            csv_path = os.path.join(td, "c6.csv")
            json_path = os.path.join(td, "c6.json")
            r = subprocess.run(
                [sys.executable, "tools/sim_c6_outage_hopping.py", "--mode", "all",
                 "--quick", "--seed", "7", "--out-csv", csv_path, "--out-json", json_path],
                cwd=ROOT, capture_output=True, text=True)
            self.assertEqual(r.returncode, 0, r.stderr)
            self.assertTrue(os.path.exists(csv_path))
            self.assertTrue(os.path.exists(json_path))
            with open(csv_path, encoding="utf-8") as f:
                rows = list(csv.DictReader(f))
            self.assertGreater(len(rows), 0)
            for col in ("regime", "outage_events_per_show_hour", "p99_outage_ms",
                        "max_outage_ms", "mean_swap_latency_ms", "false_swaps_per_hour",
                        "total_fer", "yaml_fallbacks"):
                self.assertIn(col, rows[0])
            self.assertTrue(all(row["yaml_fallbacks"] == "0" for row in rows))
            with open(json_path, encoding="utf-8") as f:
                payload = json.load(f)
            self.assertEqual(payload["yaml_fallbacks"], 0)
            self.assertIn("param_provenance", payload)
            self.assertIn("rows", payload)
            self.assertEqual(payload["reuse"]["RemapStateMachine"],
                             "wmas_ref.ctrl_plane.RemapStateMachine")
            self.assertGreaterEqual(payload["reuse"]["standby_sep_mhz"], 16.0)


if __name__ == "__main__":
    unittest.main()
