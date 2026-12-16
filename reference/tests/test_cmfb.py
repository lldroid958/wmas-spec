import math
import os
import sys
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
from wmas_ref import cmfb

sys.path.insert(0, os.path.dirname(os.path.dirname(HERE)))
from tools.params import load_params


class CmfbAndMsTests(unittest.TestCase):
    def test_constants_and_prototype_match_params(self):
        p = load_params()
        self.assertEqual(cmfb.MS_INPUT_BITS, p["ms_input_bits"]["value"])
        self.assertEqual(cmfb.MS_DOMAIN_BITS, p["ms_domain_bits"]["value"])
        self.assertEqual(cmfb.CMFB_TAPS, p["cmfb_taps"]["value"])
        self.assertEqual(cmfb.CMFB_BANDS, p["cmfb_bands"]["value"])
        self.assertEqual(cmfb.CMFB_KAISER_BETA, p["cmfb_kaiser_beta"]["value"])
        self.assertEqual(cmfb.CMFB_GROUP_DELAY_SAMPLES, p["cmfb_group_delay_samples"]["value"])
        self.assertEqual(cmfb.CMFB_FRAME_SAMPLES_48K, p["cmfb_frame_samples_48k"]["value"])
        self.assertEqual(cmfb.CMFB_FRAME_SAMPLES_SB, p["cmfb_frame_samples_subband"]["value"])
        self.assertEqual(list(cmfb.CMFB_PROTO_HALF), p["cmfb_proto_half"]["value"])
        proto = cmfb.cmfb_prototype()
        self.assertEqual(len(proto), cmfb.CMFB_TAPS)
        self.assertEqual(proto, list(reversed(proto)))

    def test_ms_25bit_lossless_roundtrip(self):
        lo = -(1 << 23)
        hi = (1 << 23) - 1
        left = [lo, hi, lo, hi, 0, 123456]
        right = [lo, lo, hi, hi, 0, -654321]
        mid, side = cmfb.ms_forward_25bit(left, right)
        self.assertTrue(all(-(1 << 24) <= v <= (1 << 24) for v in mid))
        self.assertTrue(all(-(1 << 24) <= v <= (1 << 24) for v in side))
        l_rec, r_rec = cmfb.ms_inverse_25bit(mid, side)
        self.assertEqual([int(v) for v in l_rec], left)
        self.assertEqual([int(v) for v in r_rec], right)

    def test_cmfb_group_delay_47_samples(self):
        fb = cmfb.CmfbFilterbank()
        imp = [0.0] * 240
        imp[96] = 1.0
        out: list[float] = []
        for i in range(0, len(imp), cmfb.CMFB_FRAME_SAMPLES_48K):
            sb = fb.analyze_frame(imp[i : i + cmfb.CMFB_FRAME_SAMPLES_48K])
            out.extend(fb.synthesize_frame(sb))
        peak_idx = max(range(len(out)), key=lambda idx: abs(out[idx]))
        self.assertEqual(peak_idx - 96, cmfb.CMFB_GROUP_DELAY_SAMPLES)
        self.assertAlmostEqual(out[peak_idx], 1.0, places=3)

    def test_cmfb_npr_error_below_minus_80db(self):
        p = load_params()
        fb = cmfb.CmfbFilterbank()
        fs = float(p["audio_fs_hz"]["value"])
        n_samples = 4800
        freqs = (1000.0, 4000.0, 9000.0, 15000.0, 21000.0)
        x = [sum(math.sin(2.0 * math.pi * f * n / fs) for f in freqs) for n in range(n_samples)]
        y: list[float] = []
        for i in range(0, n_samples, cmfb.CMFB_FRAME_SAMPLES_48K):
            sb = fb.analyze_frame(x[i : i + cmfb.CMFB_FRAME_SAMPLES_48K])
            y.extend(fb.synthesize_frame(sb))
        d = cmfb.CMFB_GROUP_DELAY_SAMPLES
        skip = 240
        ref = x[skip : n_samples - d]
        rec = y[skip + d : n_samples]
        sig_pow = sum(v * v for v in ref) / len(ref)
        err_pow = sum((a - b) ** 2 for a, b in zip(ref, rec)) / len(ref)
        npr_err_db = 10.0 * math.log10(err_pow / sig_pow)
        self.assertLess(npr_err_db, p["cmfb_npr_error_max_db"]["value"])


if __name__ == "__main__":
    unittest.main()
