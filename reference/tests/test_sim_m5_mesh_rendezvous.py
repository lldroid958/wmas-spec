"""Unit tests for tools/sim_m5_mesh_rendezvous.py (stdlib unittest + numpy).

Covers: strict zero-fallback YAML loading, mesh_tx_enable reuse/parity,
deterministic Map 0 split-brain fallback, STATE_REQ/STATE_RESP fleet rendezvous,
the 99.9 % hop-delivery gate (nominal PASS / jammed FAIL), D7 preload lead and
mic RX duty trade-off, and JSON/Markdown artifact generation.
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
for _p in (ROOT, os.path.join(ROOT, "reference")):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import numpy as np  # noqa: E402
from wmas_ref import coex_gating as cg  # noqa: E402
import tools.sim_m5_mesh_rendezvous as sim  # noqa: E402


def _ctx():
    p = sim.ParamStore(ROOT)
    p.require(sim.REQUIRED_PARAMS)
    cfg = sim.build_config(p)
    phy = sim.MeshPhy()
    crc = sim.MeshCrc.from_params(p)
    gating = sim.GatingModel(p)
    sched = sim.build_schedules(gating, phy, cfg)
    return p, cfg, phy, crc, gating, sched


class ParamLoadingTests(unittest.TestCase):
    def test_zero_fallback_count(self):
        p, cfg, *_ = _ctx()
        self.assertEqual(p.fallback_count, 0)
        self.assertEqual(cfg.fallback_count, 0)

    def test_repo_anchor_values(self):
        p, cfg, *_ = _ctx()
        self.assertEqual(p.get("ctrl_default_map_id"), 0)
        self.assertEqual(p.get("d7_mesh_preload_lead_frames"), 100)
        self.assertEqual(p.get("m5_hop_delivery_pct"), 99.9)
        self.assertEqual(p.get("remap_dwell_frames"), 100)
        self.assertEqual(p.get("remap_cooldown_frames"), 100)
        self.assertEqual(p.get("coex_mic_duty_pct"), 5.75)
        self.assertEqual(p.get("coex_mic_ext_duty_pct"), 51.75)
        self.assertEqual(cfg.lead_ms, 50.0)
        self.assertEqual(cfg.S, 4800)
        self.assertEqual(cfg.frames_per_s, 2000)

    def test_missing_param_raises(self):
        p = sim.ParamStore(ROOT)
        with self.assertRaises(KeyError):
            p.get("definitely_not_a_real_param_xyz")
        self.assertGreater(p.fallback_count, 0)

    def test_unparseable_line_raises_not_skipped(self):
        with tempfile.TemporaryDirectory() as td:
            os.makedirs(os.path.join(td, "params"))
            for fn in sim._PARAM_FILES:
                shutil.copy(os.path.join(ROOT, "params", fn), os.path.join(td, "params", fn))
            with open(os.path.join(td, "params", "ctrl_plane.yaml"), "a", encoding="utf-8") as f:
                f.write("this line is not a wmas param entry\n")
            with self.assertRaises(ValueError):
                sim.ParamStore(td)

    def test_missing_required_key_raises(self):
        with tempfile.TemporaryDirectory() as td:
            os.makedirs(os.path.join(td, "params"))
            for fn in sim._PARAM_FILES:
                shutil.copy(os.path.join(ROOT, "params", fn), os.path.join(td, "params", fn))
            path = os.path.join(td, "params", "ctrl_plane.yaml")
            with open(path, encoding="utf-8") as f:
                lines = [l for l in f if not l.startswith("ctrl_default_map_id:")]
            with open(path, "w", encoding="utf-8") as f:
                f.writelines(lines)
            p = sim.ParamStore(td)
            with self.assertRaises(KeyError):
                p.require(sim.REQUIRED_PARAMS)

    def test_crc16_ccitt_false_check_value(self):
        p, *_ = _ctx()
        crc = sim.MeshCrc.from_params(p)
        self.assertEqual(crc.compute(b"123456789"), 0x29B1)
        self.assertTrue(crc.verify(crc.append(sim.pack_hop_announce(1, 2, 3, 4, 140, 4096))))


class GatingTests(unittest.TestCase):
    def test_reuses_reference_function(self):
        self.assertIs(sim.mesh_tx_enable, cg.mesh_tx_enable)

    def test_enable_table_matches_reference_exhaustively(self):
        p, cfg, phy, crc, gating, sched = _ctx()
        for key in sim.DEVICE_KEYS:
            arr = gating.enabled(key)
            for ph in range(cfg.S):
                self.assertEqual(bool(arr[ph]), cg.mesh_tx_enable(ph, key[1], key[0]),
                                 f"{key} phase {ph}")

    def test_duty_cycle_table(self):
        p, cfg, phy, crc, gating, sched = _ctx()
        self.assertAlmostEqual(gating.rx_duty_pct(("mic", "baseline")), 5.75, places=9)
        self.assertAlmostEqual(gating.rx_duty_pct(("mic", "extended_rx")), 51.75, places=9)
        self.assertAlmostEqual(gating.tx_enable_pct(("mic", "baseline")),
                               100.0 * 4522 / 4800, places=9)
        self.assertAlmostEqual(gating.tx_enable_pct(("mic", "extended_rx")),
                               100.0 * 2314 / 4800, places=9)

    def test_feasible_exchange_starts_respect_blanking(self):
        p, cfg, phy, crc, gating, sched = _ctx()
        ann = sched["samples"]["hop_announce"]
        ack = sched["samples"]["ack"]
        ifs = sched["samples"]["ifs"]
        for key in sim.DEVICE_CLASSES:
            s = sched["fwd"][key]
            self.assertGreater(len(s.phases), 0)
            for ph in s.phases[::37]:
                for k in range(ann):
                    self.assertTrue(cg.mesh_tx_enable((ph + k) % cfg.S, "baseline", "base"))
                a0 = ph + ann + ifs
                for k in range(ack):
                    self.assertTrue(cg.mesh_tx_enable((a0 + k) % cfg.S, key[1], key[0]))
            rejected = [x for x in range(0, cfg.S, 53) if x not in set(s.phases)]
            self.assertTrue(rejected)
            for ph in rejected[:12]:
                bad = any(not cg.mesh_tx_enable((ph + k) % cfg.S, "baseline", "base")
                          for k in range(ann))
                a0 = ph + ann + ifs
                bad = bad or any(not cg.mesh_tx_enable((a0 + k) % cfg.S, key[1], key[0])
                                 for k in range(ack))
                self.assertTrue(bad, f"phase {ph} wrongly rejected for {key}")


class SplitBrainTests(unittest.TestCase):
    def test_map0_fallback_deterministic_and_bounded(self):
        p, cfg, phy, crc, gating, sched = _ctx()
        a = sim.scenario_a(cfg, sched, phy, sim.REGIME_NOMINAL, 42)
        self.assertEqual(a["verdict"], "PASS")
        self.assertEqual(a["fallback_map_ids"], [cfg.default_map_id])
        self.assertEqual(cfg.default_map_id, 0)
        self.assertLessEqual(a["max_direct_fallback_delay_frames"], 1)
        self.assertLessEqual(a["max_partition_fallback_delay_frames"],
                             a["partition_fallback_bound_frames"])
        self.assertEqual(a["spurious_fallbacks_on_unaffected"], 0)
        self.assertTrue(a["fleet_reconverged"])

    def test_fallback_trace_identical_across_seeds(self):
        p, cfg, phy, crc, gating, sched = _ctx()
        traces = [sim.scenario_a(cfg, sched, phy, sim.REGIME_NOMINAL, s)["fallback_trace"]
                  for s in (1, 42, 999)]
        self.assertEqual(traces[0], traces[1])
        self.assertEqual(traces[1], traces[2])
        causes = {t["cause"] for t in traces[0]}
        self.assertEqual(causes, {"mesh_loss_timeout", "map_conflict_same_epoch",
                                  "epoch_divergence"})

    def test_conflict_and_divergence_are_immediate(self):
        p, cfg, phy, crc, gating, sched = _ctx()
        a = sim.scenario_a(cfg, sched, phy, sim.REGIME_NOMINAL, 7)
        by_node = {t["node"]: t for t in a["fallback_trace"]}
        for nid in a["map_conflict_nodes"]:
            self.assertEqual(by_node[nid]["frame"], sim.A_CONFLICT_F)
        for nid in a["epoch_divergence_nodes"]:
            self.assertEqual(by_node[nid]["frame"], sim.A_DIVERGE_F)


class RendezvousTests(unittest.TestCase):
    def test_full_fleet_resync_after_total_loss(self):
        p, cfg, phy, crc, gating, sched = _ctx()
        b = sim.scenario_b(cfg, sched, phy, sim.REGIME_NOMINAL, 42)
        self.assertEqual(b["verdict"], "PASS")
        self.assertEqual(b["fleet_size"], cfg.n_beltpacks + cfg.n_mics)
        self.assertTrue(b["rendezvous_ok"])
        self.assertTrue(b["rendezvous_within_deadline"])
        self.assertEqual(b["fallback_map_ids"], [0])
        self.assertTrue(b["all_nodes_synced"])
        self.assertEqual(len(b["final_map_ids"]), 1)
        self.assertEqual(len(b["final_epochs"]), 1)

    def test_mesh_jitter_does_not_move_activation(self):
        p, cfg, phy, crc, gating, sched = _ctx()
        b = sim.scenario_b(cfg, sched, phy, sim.REGIME_NOMINAL, 42)
        self.assertGreater(b["resp_frame_spread_frames"], 0)
        self.assertEqual(b["activation_frames"], [sim.B_ACT_F])

    def test_directed_fsm_edge_cases(self):
        p, cfg, *_ = _ctx()
        checks = sim.directed_fsm_checks(cfg)
        self.assertEqual(checks["verdict"], "PASS")
        self.assertTrue(checks["late_state_resp_deferred"])
        self.assertTrue(checks["map0_dwell_holds_activation"])
        self.assertTrue(checks["cooldown_blocks_second_activation"])
        self.assertTrue(checks["crc_all_single_bit_detected"])


class HopDeliveryTests(unittest.TestCase):
    def test_nominal_passes_and_jammed_fails(self):
        p, cfg, phy, crc, gating, sched = _ctx()
        c = sim.scenario_c(cfg, sched, phy, crc, 600, 42)
        self.assertEqual(c["verdict"], "PASS")
        for r in c["rows"]:
            if r["regime"] == "nominal":
                self.assertGreaterEqual(r["delivery_pct"], cfg.hop_gate_pct)
                self.assertEqual(r["verdict"], "PASS")
            if r["regime"] == "jammed_stress":
                self.assertLess(r["delivery_pct"], cfg.hop_gate_pct)
                self.assertEqual(r["verdict"], "FAIL")
        self.assertTrue(c["nominal_all_pass"])
        self.assertTrue(c["stress_all_fail"])

    def test_retries_bounded_and_iid_matches_analytic(self):
        p, cfg, phy, crc, gating, sched = _ctx()
        c = sim.scenario_c(cfg, sched, phy, crc, 600, 42)
        self.assertTrue(c["retries_bounded"])
        for r in c["rows"]:
            self.assertLessEqual(r["max_attempts_used"], phy.max_attempts)
        self.assertLessEqual(c["iid_mc_vs_analytic_max_err_pct"], c["iid_tolerance_pct"])

    def test_every_attempt_inside_mesh_tx_enable(self):
        p, cfg, phy, crc, gating, sched = _ctx()
        key = ("beltpack", "baseline")
        s = sched["fwd"][key]
        ann, ack, ifs = (sched["samples"]["hop_announce"], sched["samples"]["ack"],
                         sched["samples"]["ifs"])
        seen = 0
        for i in range(20):
            rng = np.random.default_rng([4242, i])
            r = sim.simulate_announcement(rng, s, sim.REGIME_JAMMED, phy, crc, cfg,
                                          target_frame=5000, lead_frames=cfg.lead_frames,
                                          margin_frames=phy.preload_margin_frames,
                                          seq=i, trace=True)
            for start, end, _ok, _ack in r["trace"]:
                seen += 1
                self.assertEqual(end - start, s.span)
                for k in range(ann):
                    self.assertTrue(cg.mesh_tx_enable((start + k) % cfg.S, "baseline", "base"))
                a0 = start + ann + ifs
                for k in range(ack):
                    self.assertTrue(cg.mesh_tx_enable((a0 + k) % cfg.S, key[1], key[0]))
        self.assertGreater(seen, 20)


class PreloadTests(unittest.TestCase):
    def test_lead_frames_and_ms(self):
        p, cfg, *_ = _ctx()
        self.assertEqual(cfg.lead_frames, 100)
        self.assertEqual(cfg.lead_ms, 50.0)
        self.assertEqual(cfg.lead_frames * 1000.0 / cfg.frames_per_s, cfg.lead_ms)

    def test_preload_lands_before_activation_with_full_lead(self):
        p, cfg, phy, crc, gating, sched = _ctx()
        d = sim.scenario_d(cfg, gating, sched, phy, crc, 600, 42)
        self.assertEqual(d["verdict"], "PASS")
        self.assertTrue(d["lead_margin_ok"])
        self.assertGreaterEqual(d["min_lead_frames_actual"], cfg.lead_frames)
        for r in d["lead_check_rows"]:
            self.assertGreaterEqual(r["preload_lead_pct"], cfg.hop_gate_pct)
        self.assertTrue(d["lead_sweep_negative_control_ok"])
        self.assertEqual(d["lead_sweep"][0]["lead_gate"], "FAIL")
        self.assertEqual(d["lead_sweep"][-1]["lead_gate"], "PASS")

    def test_duty_tradeoff_and_fleet_capacity(self):
        p, cfg, phy, crc, gating, sched = _ctx()
        d = sim.scenario_d(cfg, gating, sched, phy, crc, 300, 42)
        self.assertTrue(d["duty_params_match"])
        self.assertAlmostEqual(d["mic_duty_delta_pct"], 51.75 - 5.75, places=6)
        self.assertAlmostEqual(d["mic_tx_enable_loss_pct"], 46.0, places=6)
        self.assertTrue(d["fleet_preload_within_margin"])
        for f in d["fleet_preload"]:
            self.assertEqual(f["fleet_size"], cfg.n_beltpacks + cfg.n_mics)
            self.assertLessEqual(f["preload_frames"], phy.preload_margin_frames)
        base = [x for x in d["exchange_opportunities"] if x["device_class"] == "mic/baseline"][0]
        ext = [x for x in d["exchange_opportunities"]
                if x["device_class"] == "mic/extended_rx"][0]
        self.assertGreater(base["feasible_starts"], ext["feasible_starts"])


class ReportTests(unittest.TestCase):
    def test_payload_schema_and_zero_fallbacks(self):
        pay = sim.run_all(seed=7, trials=200)
        for k in ("tool", "seed", "trials", "fallback_count", "gates", "timing",
                  "scenarios", "verdicts", "overall_verdict", "assumptions",
                  "param_provenance", "reuse", "yaml_files"):
            self.assertIn(k, pay)
        self.assertEqual(pay["fallback_count"], 0)
        self.assertEqual(pay["overall_verdict"], "PASS")
        for k in ("A_split_brain", "B_rendezvous", "C_hop_delivery", "D_preload_duty",
                  "directed_fsm"):
            self.assertIn(k, pay["scenarios"])
            self.assertEqual(pay["scenarios"][k]["verdict"], "PASS")
        self.assertEqual(pay["gates"]["ctrl_default_map_id"], 0)
        self.assertEqual(pay["gates"]["m5_hop_delivery_pct"], 99.9)
        json.dumps(pay)  # must be serialisable

    def test_determinism_same_seed(self):
        a = sim.run_all(seed=11, trials=200)
        b = sim.run_all(seed=11, trials=200)
        self.assertEqual(json.dumps(a, sort_keys=True), json.dumps(b, sort_keys=True))

    def test_cli_writes_json_and_md(self):
        with tempfile.TemporaryDirectory() as td:
            jp = os.path.join(td, "m5.json")
            mp = os.path.join(td, "m5.md")
            r = subprocess.run(
                [sys.executable, "tools/sim_m5_mesh_rendezvous.py", "--trials", "200",
                 "--seed", "7", "--out-json", jp, "--out-md", mp],
                cwd=ROOT, capture_output=True, text=True)
            self.assertEqual(r.returncode, 0, r.stderr)
            self.assertTrue(os.path.exists(jp))
            self.assertTrue(os.path.exists(mp))
            with open(jp, encoding="utf-8") as f:
                pay = json.load(f)
            self.assertEqual(pay["fallback_count"], 0)
            self.assertEqual(pay["seed"], 7)
            self.assertEqual(pay["trials"], 200)
            self.assertIn("C_hop_delivery", pay["scenarios"])
            self.assertEqual(pay["overall_verdict"], "PASS")
            with open(mp, encoding="utf-8") as f:
                md = f.read()
            self.assertIn("fallback_count: 0", md)
            self.assertIn("Scenario A", md)
            self.assertIn("Scenario C", md)
            self.assertIn("5.75", md)
            self.assertIn("51.75", md)


if __name__ == "__main__":
    unittest.main()
