"""Unit tests for tools/sim_coex_2p4ghz.py (Area 5 / M3-RF-1 / M5 coexistence simulator).

Run:  python3 -m unittest reference.tests.test_sim_coex_2p4ghz   (or make test)
Budget: < 5 s.  stdlib + numpy only (no scipy, no PyYAML requirement).
"""
import csv
import json
import os
import subprocess
import sys
import tempfile
import time
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, os.path.dirname(HERE))   # reference/  -> wmas_ref
sys.path.insert(0, ROOT)                    # repo root   -> tools

import numpy as np

from tools import sim_coex_2p4ghz as sim

TOOL = os.path.join(ROOT, "tools", "sim_coex_2p4ghz.py")
HAVE_REF = os.path.isfile(os.path.join(ROOT, "reference", "wmas_ref", "coex_gating.py"))


def build(frames=2000, seed=7, duties=(0.5,), **over):
    a = sim.parse_args(["--repo-root", ROOT, "--frames", str(frames), "--seed", str(seed),
                        "--quadlink-duty", ",".join(str(d) for d in duties)])
    cfg = sim.cfg_from_args(a)
    cfg.update(over)
    return sim.Context(cfg)


def doc_of(ctx):
    return sim.build_document(ctx, [sim.run_case(ctx, d) for d in ctx.cfg["duties"]])


class RK7HarmonicTests(unittest.TestCase):
    def setUp(self):
        self.mesh = sim.mesh_plan(list(sim.MESH_ADV_CENTERS_MHZ), sim.MESH_OBW_MHZ)
        self.quad = sim.quadlink_plan()
        self.wifi = sim.wifi_reference_plan()

    def rep(self, start, width):
        return sim.harmonic_report(start, width, self.mesh, self.quad, self.wifi, order=4)

    def test_exact_rk7_span_614_to_620p875(self):
        r = self.rep(614.0, 6.875)
        self.assertEqual(r["harmonic_lo_mhz"], 2456.0)
        self.assertEqual(r["harmonic_hi_mhz"], 2483.5)
        self.assertEqual(r["ism_overlap_mhz"], 27.5)
        self.assertTrue(r["rk7_flag"])
        self.assertEqual(r["rk7_equivalent_uhf_range_mhz"], [614.0, 620.875])
        self.assertEqual(r["in_ism_harmonic_mhz"], [2456.0, 2483.5])

    def test_clean_channel_650_to_658(self):
        r = self.rep(650.0, 8.0)
        self.assertEqual([r["harmonic_lo_mhz"], r["harmonic_hi_mhz"]], [2600.0, 2632.0])
        self.assertEqual(r["ism_overlap_mhz"], 0.0)
        self.assertFalse(r["rk7_flag"])
        self.assertEqual(r["mesh_channels_hit"], [])
        self.assertEqual(r["quad_channels_hit"], [])
        self.assertEqual(r["wifi_channels_hit"], [])

    def test_full_8mhz_channel_clips_at_ism_edge(self):
        r = self.rep(614.0, 8.0)
        self.assertEqual([r["harmonic_lo_mhz"], r["harmonic_hi_mhz"]], [2456.0, 2488.0])
        self.assertEqual(r["ism_overlap_mhz"], 27.5)          # 2456..2483.5 only
        self.assertEqual(r["rk7_equivalent_uhf_range_mhz"], [614.0, 620.875])
        self.assertEqual(sim.rk7_safe_start_mhz(4), 620.875)
        self.assertEqual(self.rep(622.0, 8.0)["ism_overlap_mhz"], 0.0)
        self.assertEqual(self.rep(620.875, 8.0)["ism_overlap_mhz"], 0.0)

    def test_flagged_mesh_and_fhss_channels(self):
        r = self.rep(614.0, 6.875)
        self.assertEqual([c["ch_id"] for c in r["mesh_channels_hit"]], ["mesh2"])
        self.assertAlmostEqual(r["mesh_channels_hit"][0]["overlap_mhz"], 2.0, places=6)
        hits = {c["ch_id"]: c["overlap_mhz"] for c in r["quad_channels_hit"]}
        self.assertEqual(sorted(hits), ["2.4-B/ch4", "2.4-B/ch5", "2.4-B/ch6",
                                        "2.4-B/ch7", "2.4-B/ch8"])
        self.assertAlmostEqual(hits["2.4-B/ch4"], 4.95, places=6)
        self.assertAlmostEqual(hits["2.4-B/ch8"], 5.40, places=6)
        self.assertIn("wifi11", [c["ch_id"] for c in r["wifi_channels_hit"]])

    def test_quadlink_plan_shape_and_ism_containment(self):
        self.assertEqual(len(self.quad), 15)
        self.assertEqual(sum(1 for c in self.quad if c["link"] == "2.4-A"), 7)
        self.assertEqual(sum(1 for c in self.quad if c["link"] == "2.4-B"), 8)
        for c in self.quad:
            self.assertEqual(c["obw_mhz"], 5.40)
            self.assertTrue(c["in_ism"], c)


class GatingTests(unittest.TestCase):
    def test_setup_margin_is_two_samples_for_every_device(self):
        for mode in ("baseline", "extended_rx"):
            # D7 extended RX shrinks the base->mic mesh window to 328 samples (34.2 us),
            # so a shorter PDU is required for that mode (see test_extended_rx_window_budget).
            ctx = build(frames=400, mesh_mode=mode, mesh_pkt_us=30.0)
            for dev, aud in ctx.setup_audit.items():
                self.assertTrue(aud["ok"], (mode, dev, aud))
                self.assertEqual(aud["blanked_samples_before_rx_start"], 2)
            self.assertEqual(ctx.setup, 2)

    def test_reference_model_is_reused(self):
        ctx = build(frames=400)
        if HAVE_REF:
            self.assertEqual(ctx.gating_src, "reference/wmas_ref/coex_gating.py")
        self.assertEqual(ctx.sf, 4800)
        # every sample of every mesh TX window is genuinely enabled by the reference model
        for dev in ("base", "mic", "beltpack"):
            for lo, hi in ctx.device_windows[dev]:
                for s in range(lo, hi):
                    self.assertTrue(ctx.gating.mesh_tx_enable(s, "baseline", dev))

    def test_fallback_gating_matches_reference_bit_exactly(self):
        if not HAVE_REF:
            self.skipTest("reference/wmas_ref/coex_gating.py not present")
        ctx = build(frames=400)
        fb = sim._FallbackGating(ctx.p)
        for dev in ("base", "mic", "beltpack"):
            for mode in ("baseline", "extended_rx"):
                for s in range(ctx.sf):
                    self.assertEqual(fb.mesh_tx_enable(s, mode, dev),
                                     ctx.gating.mesh_tx_enable(s, mode, dev), (dev, mode, s))

    def test_extended_rx_window_budget_rejects_default_pdu(self):
        # D7 extended RX: base->mic mesh TX collapses to 2 x 328 samples = 68.4 us/frame.
        ctx = build(frames=400, mesh_mode="extended_rx", mesh_pkt_us=30.0)
        self.assertEqual(ctx.link_windows, [(2484, 2812), (4470, 4798)])
        self.assertEqual(ctx.link_samples, 656)
        with self.assertRaises(SystemExit):
            build(frames=400, mesh_mode="extended_rx")

    def test_pdu_fits_window_and_link_is_subset_of_tx_windows(self):
        ctx = build(frames=400)
        self.assertEqual(ctx.link_windows, [(276, 2812), (4470, 4798)])
        self.assertEqual(ctx.link_samples, 2864)
        for c in ctx.template:
            self.assertEqual(c["end"] - c["start"], ctx.pkt)
            lo = c["start"] % ctx.sf
            hi = lo + ctx.pkt
            self.assertTrue(any(wlo <= lo and hi <= whi for wlo, whi in ctx.link_windows), c)
        nopeer = build(frames=400, peer_rx_gating=False)
        self.assertEqual(nopeer.link_windows, [(0, 2812), (4470, 4800)])


class TrafficModelTests(unittest.TestCase):
    def test_bursts_are_nested_in_duty(self):
        quad = sim.quadlink_plan()
        prev = None
        for duty in (0.0, 0.1, 0.25, 0.5, 0.75, 1.0):
            t = sim.QuadTraffic(quad, 19200, 4000 * 4800, duty, seed=11)
            if prev is not None:
                for link in t.links:
                    s0, e0, c0, _ = prev.per_link[link]
                    s1, e1, c1, _ = t.per_link[link]
                    self.assertTrue(np.array_equal(c0, c1))       # same hop sequence
                    self.assertTrue(np.all(s1 <= s0))             # nested start
                    self.assertTrue(np.all(e1 >= e0))             # nested end
            prev = t

    def test_measured_duty_matches_nominal(self):
        quad = sim.quadlink_plan()
        for duty in (0.0, 0.1, 0.25, 0.5, 0.75, 1.0):
            t = sim.QuadTraffic(quad, 19200, 4000 * 4800, duty, seed=3)
            for link, meas in t.measured_duty.items():
                self.assertAlmostEqual(meas, duty, places=6, msg=(link, duty))

    def test_coverage_oracle_matches_brute_force(self):
        rng = np.random.default_rng(5)
        s = np.sort(rng.integers(0, 5000, size=60))
        e = s + rng.integers(1, 400, size=60)
        cov = sim.Coverage(s, e)
        qs = rng.integers(0, 5000, size=200)
        qe = qs + rng.integers(1, 500, size=200)
        mask = np.zeros(6000, dtype=bool)          # independent sample-exact union
        for a, b in zip(s, e):
            mask[int(a):int(b)] = True
        pref = np.concatenate(([0], np.cumsum(mask.astype(np.int64))))
        brute = pref[qe] - pref[qs]
        self.assertTrue(np.array_equal(cov.overlap(qs, qe), brute))


class MetricTests(unittest.TestCase):
    def test_zero_duty_zero_collisions_and_full_delivery(self):
        for start in (614.0, 650.0):
            ctx = build(frames=2000, duties=(0.0,), uhf_ch_start_mhz=start)
            case = sim.run_case(ctx, 0.0)
            for m in case["mesh_channel_summary"]:
                self.assertEqual(m["pkt_collided"], 0)
                self.assertEqual(m["pkt_collision_prob"], 0.0)
                self.assertEqual(m["analytic_pkt_collision_prob"], 0.0)
                self.assertEqual(m["tf_collision_prob"], 0.0)
            for r, e in case["d7_preload"]["by_retries"].items():
                self.assertEqual(e["delivery_pct"], 100.0, (start, r))
                self.assertEqual(e["failed"], 0)
            self.assertEqual(case["burst_loss"]["link_all_channels"]["worst_burst_frames"], 0)
            for b in case["burst_loss"]["per_channel"].values():
                self.assertEqual(b["worst_burst_frames"], 0)

    def test_collisions_monotone_in_duty_and_delivery_monotone_in_retries(self):
        duties = (0.0, 0.1, 0.25, 0.5, 0.75, 1.0)
        ctx = build(frames=4000, duties=duties, mesh_copies=1)
        doc = doc_of(ctx)
        cases = doc["cases"]
        probs = [c["mesh_channel_summary"][0]["pkt_collision_prob"] for c in cases]
        tfs = [c["mesh_channel_summary"][0]["tf_collision_prob"] for c in cases]
        self.assertEqual(probs, sorted(probs))
        self.assertEqual(tfs, sorted(tfs))
        self.assertGreater(probs[-1], 0.0)
        self.assertTrue(doc["sweep_monotonicity"]["collision_nondecreasing_in_duty"])
        self.assertTrue(doc["sweep_monotonicity"]["delivery_nonincreasing_in_duty"])
        for c in cases:
            d7 = c["d7_preload"]
            vals = [d7["by_retries"][str(r)]["delivery_pct"] for r in (0, 1, 2, 3)]
            self.assertEqual(vals, sorted(vals))
            self.assertTrue(d7["retries_monotone"])
        last = cases[-1]["d7_preload"]["by_retries"]
        self.assertGreater(last["3"]["delivery_pct"], last["0"]["delivery_pct"])

    def test_analytic_expectation_matches_monte_carlo(self):
        ctx = build(frames=40000, duties=(0.5,), mesh_copies=1)
        m = sim.run_case(ctx, 0.5)["mesh_channel_summary"][0]
        self.assertGreater(m["analytic_pkt_collision_prob"], 0.0)
        self.assertLess(abs(m["pkt_collision_prob"] - m["analytic_pkt_collision_prob"]), 0.015)

    def test_rk7_co_channel_blocks_only_2480_mesh_channel(self):
        ctx = build(frames=2000, duties=(0.0,), rk7_mode="co-channel",
                    uhf_ch_start_mhz=614.0, uhf_ch_width_mhz=6.875)
        case = sim.run_case(ctx, 0.0)
        by = {m["mesh_ch_id"]: m for m in case["mesh_channel_summary"]}
        self.assertEqual(by["mesh0"]["pkt_collision_prob"], 0.0)
        self.assertEqual(by["mesh1"]["pkt_collision_prob"], 0.0)
        self.assertEqual(by["mesh2"]["pkt_collision_prob"], 1.0)
        self.assertEqual(case["burst_loss"]["per_channel"]["mesh2"]["worst_burst_frames"], 2000)
        # advertising-bearer diversity still delivers the preload
        self.assertEqual(case["d7_preload"]["by_retries"]["0"]["delivery_pct"], 100.0)
        clean = sim.run_case(build(frames=2000, duties=(0.0,), rk7_mode="co-channel",
                                   uhf_ch_start_mhz=650.0), 0.0)
        for m in clean["mesh_channel_summary"]:
            self.assertEqual(m["pkt_collision_prob"], 0.0)

    def test_determinism_under_fixed_seed(self):
        a = doc_of(build(frames=3000, seed=99, duties=(0.25, 0.75), mesh_copies=1))
        b = doc_of(build(frames=3000, seed=99, duties=(0.25, 0.75), mesh_copies=1))
        sa = json.dumps(a, sort_keys=True, default=sim._jsonable)
        sb = json.dumps(b, sort_keys=True, default=sim._jsonable)
        self.assertEqual(sa, sb)
        c = doc_of(build(frames=3000, seed=100, duties=(0.25, 0.75), mesh_copies=1))
        self.assertNotEqual(sa, json.dumps(c, sort_keys=True, default=sim._jsonable))

    def test_json_and_csv_export(self):
        with tempfile.TemporaryDirectory() as td:
            jp, cp = os.path.join(td, "m.json"), os.path.join(td, "m.csv")
            doc = sim.main(["--repo-root", ROOT, "--quick", "--quiet", "--retries", "2",
                            "--quadlink-duty", "0.25,0.75", "--out-json", jp, "--out-csv", cp])
            self.assertTrue(os.path.isfile(jp) and os.path.isfile(cp))
            with open(jp, encoding="utf-8") as fh:
                loaded = json.load(fh)
            self.assertEqual(loaded["schema"], "wmas-2p4-coex-matrix/1")
            for key in ("provenance", "timing", "frequency_plan", "cases", "sweep_monotonicity"):
                self.assertIn(key, loaded)
            self.assertEqual(len(loaded["cases"]), 2)
            with open(cp, newline="", encoding="utf-8") as fh:
                rows = list(csv.DictReader(fh))
            self.assertEqual(set(r["row_type"] for r in rows),
                             {"pair", "mesh_summary", "d7_delivery", "burst_loss"})
            self.assertTrue(all(r["gate_pct"] == "99.9" for r in rows
                                if r["row_type"] == "d7_delivery"))
            self.assertTrue(doc["cases"][0]["gates"]["m3_desense_computed"] is False)


class HygieneTests(unittest.TestCase):
    def test_no_forbidden_dependencies(self):
        with open(TOOL, encoding="utf-8") as fh:
            src = fh.read()
        for bad in ("import scipy", "from scipy", "import pandas", "import matplotlib"):
            self.assertNotIn(bad, src)
        self.assertNotIn("desense_db =", src)

    def test_numbers_are_sourced_from_params(self):
        p, prov, info = sim.load_repo_params(ROOT)
        self.assertEqual(p["superframe_samples"], 4800)
        self.assertEqual(p["coex_setup_samples"], 2)
        self.assertEqual(p["d7_mesh_preload_lead_frames"], 100)
        self.assertEqual(p["m5_hop_delivery_pct"], 99.9)
        self.assertEqual(p["m3_desense_max_db"], 1.0)
        self.assertEqual(p["ctrl_band_ghz"], 2.4)
        ctx = build(frames=400)
        self.assertEqual(ctx.lead_frames, 100)
        self.assertEqual(ctx.c6_frames, 4)

    def test_stdlib_mini_yaml_parser_agrees_with_pyyaml(self):
        saved = sys.modules.get("yaml", "absent")
        try:
            sys.modules["yaml"] = None            # force the stdlib fallback path
            v_mini, _, info = sim.load_repo_params(ROOT)
            self.assertEqual(info["engine"], "stdlib-mini-parser")
        finally:
            if saved == "absent":
                sys.modules.pop("yaml", None)
            else:
                sys.modules["yaml"] = saved
        v_yaml, _, info2 = sim.load_repo_params(ROOT)
        for k in v_mini:
            self.assertEqual(v_mini[k], v_yaml[k], k)

    def test_quick_cli_finishes_under_ten_seconds(self):
        t0 = time.time()
        r = subprocess.run([sys.executable, TOOL, "--repo-root", ROOT, "--quick", "--quiet"],
                           capture_output=True, text=True)
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertLess(time.time() - t0, 10.0)


if __name__ == "__main__":
    unittest.main()
