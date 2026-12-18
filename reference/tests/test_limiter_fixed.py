import random
import unittest

from wmas_ref.codec_decode import CLIP_CEILING_LSB, LimiterFixed


class TestLimiterFixed(unittest.TestCase):
    def test_zero_overshoot_and_transparency(self) -> None:
        lim = LimiterFixed()
        for val in (1000, -1000, 4194304, -4194304):
            self.assertEqual(lim.step(2 * val), val)

        rng = random.Random(99)
        lim2 = LimiterFixed()
        ceil = int(CLIP_CEILING_LSB)
        for _ in range(5000):
            x2 = rng.randint(-(1 << 25), (1 << 25) - 1)
            y = lim2.step(x2)
            self.assertLessEqual(abs(y), ceil)


if __name__ == "__main__":
    unittest.main()
