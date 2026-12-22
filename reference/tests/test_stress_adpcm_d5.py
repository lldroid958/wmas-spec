"""Task 9 stress-harness unittests (stdlib + numpy only, < 10 s).

Covers: stimulus integrity, C3 no-erasure strict lock, zero-on-relock decay,
D5 threshold boundaries exactly at params/codec_adpcm.yaml values, and
fixed-seed determinism.
"""
import math
import os
import sys
import unittest

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))                    # reference/
sys.path.insert(0, os.path.dirname(os.path.dirname(HERE)))   # repo root

from wmas_ref import adpcm
from wmas_ref.codec_decode import D5_THRESHOLDS, partial_decode_gate
from tools import stress_adpcm_d5 as h


class StressAdpcmD5Tests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        # Shared 120 ms suite (pink_noise + multitone) reused by several tests.
        cls.rows, cls.summary = h.run_suite(
            ["pink_noise", "multitone"], ["reset", "relock", "d5"], 120.0, seed=7)

    # ---- 1. stimulus integrity -------------------------------------------------
    def test_signal_generators_finite_nonclipping_exact_length(self):
        for name, gen in h.SIGNAL_GENERATORS.items():
            for n in (4800, 4801, 12000):
                x = gen(n, seed=7)
                self.assertEqual(len(x), n, name)
                self.assertTrue(np.issubdtype(x.dtype, np.integer), name)
                self.assertTrue(np.all(np.isfinite(x.astype(np.float64))), name)
                self.assertLessEqual(int(np.max(x)), (1 << 23) - 1, name)
                self.assertGreaterEqual(int(np.min(x)), -(1 << 23), name)
                self.assertGreater(float(np.max(np.abs(x))), 0.0, name)

    # ---- 2. C3 no-erasure strict encoder/decoder lock --------------------------
    def test_c3_no_erasure_strict_lock_zero_drift(self):
        x = h.gen_multitone(220 * 24, seed=7)   # 110 ms -> C3 boundaries at f=100, 200
        sb = h.analyze_signal(x)
        qs, sh_enc, deltas, st_enc = h.encode_pass(sb, h.DEFAULT_BITS, seed=7, c3_enabled=True)
        dec, st_dec = h.decode_pass(qs, deltas, h.DEFAULT_BITS, c3_enabled=True)
        # Exact sample-by-sample lock across every reset boundary (zero drift).
        self.assertTrue(np.array_equal(dec, sh_enc))
        for b in (1, 2, 3):
            e, d = st_enc[b], st_dec[b]
            self.assertEqual(
                (e.a1, e.a2, e.delta, e.s_hat_1, e.s_hat_2, e.prev_q),
                (d.a1, d.a2, d.delta, d.s_hat_1, d.s_hat_2, d.prev_q))
        for r in self.rows:
            if r["experiment"] == "reset":
                self.assertEqual(r["lock_drift_lsb"], 0.0)

    # ---- 3. zero-on-relock tracking-error decay --------------------------------
    def test_relock_tracking_error_decays(self):
        # Normative C3 ON, bursts 5/10: the 43 ms window lies fully after the next C3
        # boundary (f=200 in the 120 ms run), so exact encoder re-alignment is guaranteed
        # (C section 10: "bit-exact encoder alignment restored at the next ... multiple of 100").
        seen = 0
        for r in self.rows:
            if (r["experiment"] == "relock" and r["variant"] == "c3_on"
                    and r["burst_frames"] in (5, 10)):
                self.assertLessEqual(r["relock_43ms_err_db"], r["relock_0ms_err_db"],
                                     f'{r["signal"]} band {r["band"]} L={r["burst_frames"]}')
                self.assertEqual(r["relock_43ms_err_db"], h.DB_FLOOR)
                seen += 1
        self.assertGreater(seen, 0)
        # C3 OFF (LMS-only) on stationary stimuli: the initial relock transient peak
        # decays to a lower residual floor by 43 ms (coefficient-offset floor persists;
        # exact zero requires C3 -- see harness findings).
        for r in self.rows:
            if (r["experiment"] == "relock" and r["variant"] == "c3_off"
                    and r["burst_frames"] == 5):
                self.assertLessEqual(r["relock_43ms_err_db"], r["relock_peak_err_db"],
                                     f'{r["signal"]} band {r["band"]}')

    # ---- 4. D5 gating exactly at params/codec_adpcm.yaml boundaries ------------
    def test_d5_threshold_boundaries_match_params(self):
        p = h.load_codec_adpcm_params()
        thr = (p["d5_q1_threshold"], p["d5_q2_threshold"], p["d5_q3_threshold"])
        self.assertEqual(thr, D5_THRESHOLDS)
        self.assertEqual(thr, (0.90, 0.80, 0.60))
        self.assertEqual(int(p["adpcm_sync_reset_frames"]), adpcm.ADPCM_SYNC_RESET_FRAMES)
        self.assertEqual(int(p["adpcm_relock_partial_samples"]), h.RELOCK_PARTIAL)
        self.assertEqual(int(p["adpcm_relock_full_samples"]), h.RELOCK_FULL)
        # At-threshold passes (>=), just-below fails, per band independently.
        for q, expect in ((0.90, [True, True, True]),
                          (0.90 - 1e-9, [False, True, True]),
                          (0.80, [False, True, True]),
                          (0.80 - 1e-9, [False, False, True]),
                          (0.60, [False, False, True]),
                          (0.60 - 1e-9, [False, False, False])):
            ok, gates = partial_decode_gate(True, [q, q, q], header_crc_ok=True)
            self.assertTrue(ok)
            self.assertEqual(gates, expect, f"q={q}")
        # Header / Band 0 CRC failure mutes all upper bands regardless of quality.
        ok, gates = partial_decode_gate(True, [1.0, 1.0, 1.0], header_crc_ok=False)
        self.assertFalse(ok)
        self.assertEqual(gates, [False, False, False])
        ok, gates = partial_decode_gate(False, [1.0, 1.0, 1.0], header_crc_ok=True)
        self.assertFalse(ok)
        self.assertEqual(gates, [False, False, False])

    def test_d5_gain_staircase(self):
        # D5 beats hard mute only where per-band thresholds discriminate (0.60..0.89).
        for r in self.rows:
            if r["experiment"] == "d5" and r["signal"] == "multitone":
                g = r["d5_gain_vs_mute_db"]
                if r["quality"] in (0.50, 0.90, 0.95):
                    self.assertAlmostEqual(g, 0.0, places=9)
                if r["quality"] == 0.80 and r["band"] in (2, 3):
                    self.assertGreater(g, 3.0)
                if r["quality"] == 0.70 and r["band"] == 3:
                    self.assertGreater(g, 3.0)

    # ---- 5. determinism under fixed seed ---------------------------------------
    def test_determinism_fixed_seed(self):
        rows2, summary2 = h.run_suite(
            ["pink_noise", "multitone"], ["reset", "relock", "d5"], 120.0, seed=7)
        self.assertEqual(self.rows, rows2)
        self.assertEqual(self.summary, summary2)
        a = h.gen_pink_noise(4800, seed=1)
        b = h.gen_pink_noise(4800, seed=2)
        self.assertFalse(np.array_equal(a, b))
        self.assertTrue(np.array_equal(a, h.gen_pink_noise(4800, seed=1)))


if __name__ == "__main__":
    unittest.main()
