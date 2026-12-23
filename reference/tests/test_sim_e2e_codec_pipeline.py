"""Unit tests for tools/sim_e2e_codec_pipeline.py (Qwen Task 23).

Uses Python unittest + the normative reference modules via the harness.  The SQNR
gate is asserted on the RQ-10 subject (Band 0 BFP quantizer peak SQNR >= params
sqnr_requirement_db) plus the CMFB NPR gate; the full-chain e2e SQNR is asserted
against the task-text 80 dB Band-0 floor and reported vs RQ-10 as a finding.
"""
import json
import os
import sys
import tempfile
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, os.path.join(ROOT, "reference"))
sys.path.insert(0, ROOT)
from tools import sim_e2e_codec_pipeline as sim  # noqa: E402


class E2ECodecPipelineTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.p = sim.Params(ROOT)
        cls.seed = 0x12345678

    def test_sqnr_gate(self):
        a = sim.test_a(self.p, self.seed, 400)
        # RQ-10 / M1-COD-1: Band 0 BFP quantizer peak SQNR >= sqnr_requirement_db.
        self.assertGreaterEqual(a["band0_quantizer_peak_sqnr_db"], self.p["sqnr_requirement_db"])
        self.assertTrue(a["band0_quantizer_pass"], a)
        # M2-COD-1: CMFB NPR error < cmfb_npr_error_max_db.
        self.assertTrue(a["cmfb_npr_pass"], a)
        self.assertLess(a["cmfb_npr_error_db"], self.p["cmfb_npr_error_max_db"])
        # Full-chain e2e Band-0 floor (task text 80 dB), delay-aligned.
        self.assertTrue(a["e2e_vs_task_floor_80db_pass"], a)
        self.assertGreaterEqual(a["e2e_1khz_peak_sqnr_db"], 80.0)
        self.assertTrue(a["csv_baseline_pass"], a)

    def test_c3_sync_reset_continuity(self):
        b = sim.test_b(self.p, self.seed, 450)
        self.assertGreaterEqual(len(b["boundaries"]), 2)
        self.assertEqual(b["encoder_reset_events"], b["decoder_reset_events"])
        # Exact encoder/decoder re-lock after the C3 boundary + CMFB synthesis flush.
        self.assertLess(b["post_reset_max_drift_lsb"], 1e-6)
        self.assertTrue(b["pass"], b)

    def test_c4_crc_concealment_zero_overshoot(self):
        c = sim.test_c(self.p, self.seed, 300)
        self.assertTrue(c["concealment_active"], c)
        self.assertTrue(c["zero_overshoot"], c)
        self.assertLessEqual(c["max_output_lsb"], c["clip_ceiling_lsb"] + 1e-6)
        self.assertTrue(c["pass"], c)

    def test_d5_partial_decode_nmse(self):
        c = sim.test_c(self.p, self.seed, 300)
        self.assertTrue(c["d5_partial_better"], c)
        self.assertLess(c["d5_nmse_partial"], c["d5_nmse_full"])

    def test_gap4_fullscale_clamp(self):
        d = sim.test_d(self.p, self.seed)
        self.assertEqual(d["pos_fullscale_2pow24_minus2"]["q0"], 32767)
        self.assertEqual(d["neg_fullscale_minus2pow24"]["q0"], -32768)
        self.assertTrue(d["no_wraparound"], d)
        self.assertTrue(d["output_bounded"], d)
        self.assertTrue(d["pass"], d)

    def test_report_schema_and_fallback(self):
        rep = sim.build_report(self.p, self.seed, 400)
        self.assertEqual(rep["fallback_count"], 0)
        for k in ("schema", "generated_utc", "seed", "frames", "fallback_count",
                  "repo_constants", "test_a_sqnr", "test_b_c3", "test_c_c4_d5",
                  "test_d_gap4", "overall_pass", "findings"):
            self.assertIn(k, rep)
        with tempfile.TemporaryDirectory() as td:
            jp = os.path.join(td, "report.json")
            mp = os.path.join(td, "report.md")
            with open(jp, "w", encoding="utf-8") as f:
                json.dump(rep, f, indent=2)
            with open(mp, "w", encoding="utf-8") as f:
                f.write(sim.to_markdown(rep))
            self.assertGreater(os.path.getsize(jp), 0)
            self.assertGreater(os.path.getsize(mp), 0)
            with open(jp, encoding="utf-8") as f:
                loaded = json.load(f)
            self.assertEqual(loaded["fallback_count"], 0)


if __name__ == "__main__":
    unittest.main()
