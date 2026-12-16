import math, os, sys, unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
from wmas_ref import adpcm
from wmas_ref import tpdf_prng as tp

sys.path.insert(0, os.path.dirname(os.path.dirname(HERE)))
from tools.params import load_params


class AdpcmGap7Tests(unittest.TestCase):
    def test_tables_match_params(self):
        p = load_params()
        self.assertEqual(adpcm.DELTA_MIN, p["adpcm_delta_min"]["value"])
        self.assertEqual(adpcm.DITHER_SCALE_DELTA, p["adpcm_dither_scale_lsb"]["value"])
        self.assertEqual(adpcm.A2_MAX, p["adpcm_a2_max"]["value"])
        self.assertEqual(adpcm.A1_MARGIN, p["adpcm_a1_margin"]["value"])
        self.assertEqual(list(adpcm.JAYANT_B_LE_4[1]), p["adpcm_jayant_b1"]["value"])
        self.assertEqual(list(adpcm.JAYANT_B_LE_4[2]), p["adpcm_jayant_b2"]["value"])
        self.assertEqual(list(adpcm.JAYANT_B_LE_4[3]), p["adpcm_jayant_b3"]["value"])
        self.assertEqual(list(adpcm.JAYANT_B_LE_4[4]), p["adpcm_jayant_b4"]["value"])
        self.assertEqual([list(r) for r in adpcm.JAYANT_GT4_BY_ELL], p["adpcm_jayant_gt4_by_ell"]["value"])

    def test_delta_bounds_and_jayant_lookup(self):
        self.assertEqual(adpcm.delta_max(10), 32768.0)
        self.assertEqual(adpcm.delta_max(6), 524288.0)
        self.assertEqual(adpcm.delta_max(3), 4194304.0)
        self.assertEqual(adpcm.jayant_multiplier(1, -1, prev_q=1), 0.90)
        self.assertEqual(adpcm.jayant_multiplier(1, -1, prev_q=-1), 1.10)
        self.assertEqual(adpcm.jayant_multiplier(2, 2), 1.20)
        self.assertEqual(adpcm.jayant_multiplier(3, -3), 1.15)
        self.assertEqual(adpcm.jayant_multiplier(3, -4), 1.25)
        self.assertEqual(adpcm.jayant_multiplier(4, 7), 1.08)
        self.assertEqual(adpcm.jayant_multiplier(4, -8), 1.12)
        self.assertEqual(adpcm.jayant_multiplier(10, 0), 0.95)
        self.assertEqual(adpcm.jayant_multiplier(10, 1), 0.98)
        self.assertEqual(adpcm.jayant_multiplier(10, 3), 1.02)
        self.assertEqual(adpcm.jayant_multiplier(10, 15), 1.05)
        self.assertEqual(adpcm.jayant_multiplier(10, 255), 1.10)
        self.assertEqual(adpcm.jayant_multiplier(16, 65535), 1.15)

    def test_encoder_decoder_lock_and_stability_clamp(self):
        enc = adpcm.AdpcmState(bits=10, delta=64.0)
        dec = adpcm.AdpcmState(bits=10, delta=64.0)
        # Adversarial swept chirp + step transient
        samples = []
        for n in range(1200):
            freq = 200.0 + (5000.0 * n / 1200.0)
            step = 400000.0 if 400 <= n < 800 else 0.0
            samples.append(250000.0 * math.sin(2.0 * math.pi * freq * n / 12000.0) + step)
        for x in samples:
            q, s_enc = adpcm.encode_step(enc, x)
            s_dec = adpcm.decode_step(dec, q)
            self.assertEqual(s_enc, s_dec)
            self.assertLessEqual(abs(enc.a2), adpcm.A2_MAX)
            self.assertLessEqual(abs(enc.a1), 1.0 - enc.a2 - adpcm.A1_MARGIN + 1e-12)
            self.assertGreaterEqual(enc.delta, adpcm.DELTA_MIN)
            self.assertLessEqual(enc.delta, adpcm.delta_max(10))
        self.assertEqual((enc.a1, enc.a2, enc.delta), (dec.a1, dec.a2, dec.delta))

    def test_b1_midrise_and_b3_b4_extreme_quantization(self):
        # C2: B=1 codes positive and negative residuals symmetrically (+-0.5 * Delta)
        enc1 = adpcm.AdpcmState(bits=1, delta=100.0)
        dec1 = adpcm.AdpcmState(bits=1, delta=100.0)
        q_pos, s_pos = adpcm.encode_step(enc1, 80.0)
        self.assertEqual(q_pos, 1)
        self.assertEqual(s_pos, 50.0)
        self.assertEqual(adpcm.decode_step(dec1, q_pos), 50.0)
        q_neg, s_neg = adpcm.encode_step(enc1, -200.0)
        self.assertEqual(q_neg, -1)
        self.assertEqual(adpcm.decode_step(dec1, q_neg), s_neg)
        # C1: B=3 q=-4 and B=4 q=-8 must encode/decode cleanly without IndexError
        for bits, x_neg, q_exp in ((3, -1000.0, -4), (4, -1000.0, -8)):
            enc = adpcm.AdpcmState(bits=bits, delta=10.0)
            dec = adpcm.AdpcmState(bits=bits, delta=10.0)
            q, se = adpcm.encode_step(enc, x_neg)
            self.assertEqual(q, q_exp)
            self.assertEqual(adpcm.decode_step(dec, q), se)

    def test_sync_periodic_reset_reconverges_rx_only_decoder(self):
        # C3: simulate RX-only frame drop mismatch then synchronized reset at frame_idx % 100 == 0
        enc = adpcm.AdpcmState(bits=6, delta=64.0, a1=0.6, a2=-0.2, s_hat_1=500.0, s_hat_2=-200.0)
        dec = adpcm.AdpcmState(bits=6, delta=64.0)
        dec.relock_reset(anchor_delta=64.0)
        self.assertNotEqual((enc.a1, enc.a2), (dec.a1, dec.a2))
        self.assertTrue(adpcm.sync_reset_if_due(enc, 100, anchor_delta=64.0))
        self.assertTrue(adpcm.sync_reset_if_due(dec, 100, anchor_delta=64.0))
        self.assertEqual((enc.a1, enc.a2, enc.s_hat_1, enc.s_hat_2, enc.delta), (dec.a1, dec.a2, dec.s_hat_1, dec.s_hat_2, dec.delta))

    def test_gap9_full_lsb_dither_boundary_clamp_and_lock(self):
        # GAP-1, GAP-3 & GAP-9 closed: exercise |a2| = +-0.75 stability clamp under +-1.0 * Delta_b[n]
        # driven by per-stream SplitMix32-seeded xorshift32 upper-16-bit Q16 PRNG (16-draw warm-up).
        # Also verify GAP-1 half-away-from-zero ties and PRNG independence from C3 sync reset.
        for x_tie, exp in ((0.5, 1), (-0.5, -1), (1.5, 2), (-1.5, -2), (2.5, 3), (-2.5, -3)):
            self.assertEqual(adpcm._round_half_away(x_tie), exp)

        for bits, sid in ((10, 1), (3, 2)):
            rng = tp.TpdfPrng(seed=tp.TPDF_BASE_SEED, stream_id=sid, width_bits=tp.TPDF_WIDTH_BITS)
            enc = adpcm.AdpcmState(bits=bits, delta=adpcm.DELTA_MIN)
            dec = adpcm.AdpcmState(bits=bits, delta=adpcm.DELTA_MIN)
            a2_clamps = 0
            for n in range(4800):
                if n < 3000:
                    x = 1200000.0 * math.sin(0.5 * math.pi * n + 0.3) + (400000.0 if 800 <= n < 1600 else 0.0)
                else:
                    k = n - 3000
                    freq = 200.0 + (5000.0 * k / 1800.0)
                    x = 250000.0 * math.sin(2.0 * math.pi * freq * k / 12000.0) + (400000.0 if 400 <= k < 1000 else 0.0)
                d = rng.tpdf_unit_span() * adpcm.DITHER_SCALE_DELTA * enc.delta
                q, se = adpcm.encode_step(enc, x, dither=d)
                sd = adpcm.decode_step(dec, q)
                self.assertEqual(se, sd)
                self.assertLessEqual(abs(enc.a2), adpcm.A2_MAX)
                self.assertLessEqual(abs(enc.a1), 1.0 - enc.a2 - adpcm.A1_MARGIN + 1e-12)
                if abs(enc.a2) >= adpcm.A2_MAX - 1e-12:
                    a2_clamps += 1
            self.assertGreater(a2_clamps, 100)
            self.assertEqual((enc.a1, enc.a2, enc.delta), (dec.a1, dec.a2, dec.delta))
            # Verify C3 sync reset does not reset PRNG state (never reseeded in operation)
            st_before = rng.state
            adpcm.sync_reset_if_due(enc, 100, anchor_delta=enc.delta)
            self.assertEqual(rng.state, st_before)

    def test_relock_reset(self):
        st = adpcm.AdpcmState(bits=6, delta=128.0, a1=0.5, a2=-0.3, s_hat_1=100.0, s_hat_2=-50.0)
        st.relock_reset(anchor_delta=256.0)
        self.assertEqual((st.a1, st.a2, st.s_hat_1, st.s_hat_2, st.delta), (0.0, 0.0, 0.0, 0.0, 256.0))


if __name__ == "__main__":
    unittest.main()
