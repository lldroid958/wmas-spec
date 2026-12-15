import math, os, sys, unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
from wmas_ref import adpcm

sys.path.insert(0, os.path.dirname(os.path.dirname(HERE)))
from tools.params import load_params


class AdpcmGap7Tests(unittest.TestCase):
    def test_tables_match_params(self):
        p = load_params()
        self.assertEqual(adpcm.DELTA_MIN, p["adpcm_delta_min"]["value"])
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
        self.assertEqual(adpcm.jayant_multiplier(1, 0), 0.90)
        self.assertEqual(adpcm.jayant_multiplier(1, -1), 1.10)
        self.assertEqual(adpcm.jayant_multiplier(2, 2), 1.20)
        self.assertEqual(adpcm.jayant_multiplier(3, -3), 1.15)
        self.assertEqual(adpcm.jayant_multiplier(4, 7), 1.08)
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

    def test_relock_reset(self):
        st = adpcm.AdpcmState(bits=6, delta=128.0, a1=0.5, a2=-0.3, s_hat_1=100.0, s_hat_2=-50.0)
        st.relock_reset(anchor_delta=256.0)
        self.assertEqual((st.a1, st.a2, st.s_hat_1, st.s_hat_2, st.delta), (0.0, 0.0, 0.0, 0.0, 256.0))


if __name__ == "__main__":
    unittest.main()
