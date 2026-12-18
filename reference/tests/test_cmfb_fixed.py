import math
import random
import unittest

from wmas_ref.cmfb import CMFB_FRAME_SAMPLES_48K, CmfbFixed, cmfb_coeff_q17


class TestCmfbFixed(unittest.TestCase):
    def test_q17_bounds_and_delay(self) -> None:
        h = cmfb_coeff_q17()
        self.assertTrue(all(abs(v) < (1 << 17) for row in h for v in row))
        fb = CmfbFixed()
        imp = [1 << 23] + [0] * (CMFB_FRAME_SAMPLES_48K - 1)
        out = fb.synthesize_frame(fb.analyze_frame(imp))
        for _ in range(3):
            out.extend(fb.synthesize_frame(fb.analyze_frame([0] * CMFB_FRAME_SAMPLES_48K)))
        peak_idx = max(range(len(out)), key=lambda i: abs(out[i]))
        self.assertEqual(peak_idx, 47)

    def test_npr_gate_below_minus_80_db(self) -> None:
        fb = CmfbFixed()
        freqs = [1000, 4000, 9000, 15000, 21000]
        amp = 2097152
        n_frames = 30
        n_samp = n_frames * CMFB_FRAME_SAMPLES_48K
        x = [
            int(round(sum(amp * math.sin(2.0 * math.pi * f * n / 48000.0) for f in freqs)))
            for n in range(n_samp)
        ]
        y: list[int] = []
        for f in range(n_frames):
            seg = x[f * CMFB_FRAME_SAMPLES_48K : (f + 1) * CMFB_FRAME_SAMPLES_48K]
            y.extend(fb.synthesize_frame(fb.analyze_frame(seg)))
        skip = 240
        err_p = sum((y[i] - x[i - 47]) ** 2 for i in range(skip, n_samp))
        sig_p = sum(x[i - 47] ** 2 for i in range(skip, n_samp))
        npr_db = 10.0 * math.log10(err_p / sig_p)
        self.assertLess(npr_db, -80.0)

    def test_random_frames_within_25s_range(self) -> None:
        rng = random.Random(7)
        fb = CmfbFixed()
        for _ in range(20):
            frame = [rng.randint(-(1 << 23), (1 << 23) - 1) for _ in range(CMFB_FRAME_SAMPLES_48K)]
            sb = fb.analyze_frame(frame)
            rec = fb.synthesize_frame(sb)
            self.assertTrue(all(-(1 << 24) <= v <= (1 << 24) - 1 for row in sb for v in row))
            self.assertTrue(all(-(1 << 24) <= v <= (1 << 24) - 1 for v in rec))


if __name__ == "__main__":
    unittest.main()
