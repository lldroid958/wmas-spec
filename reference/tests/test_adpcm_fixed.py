import math
import unittest

from wmas_ref.adpcm import ADPCM_A2_MAX_Q11, ADPCM_DELTA_FRAC_BITS, AdpcmFixed
from wmas_ref.tpdf_prng import TpdfPrng


class TestAdpcmFixed(unittest.TestCase):
    def test_lock_triangle_and_clamp_events(self) -> None:
        enc = AdpcmFixed(10)
        dec = AdpcmFixed(10)
        prng = TpdfPrng(stream_id=1)
        a2_clamps = 0
        for n in range(2500):
            x = (1000000 if (n % 2 == 0) else -1000000) if n < 1800 else int(
                round(1200000.0 * math.sin(2.0 * math.pi * 1000.0 * n / 12000.0))
            )
            t_q16 = ((prng.next_u32() >> 16) + (prng.next_u32() >> 16)) - 65536
            q, sh_e = enc.encode_step(x, t_q16)
            sh_d = dec.decode_step(q)
            self.assertEqual(sh_e, sh_d)
            self.assertEqual((enc.A1, enc.A2, enc.D), (dec.A1, dec.A2, dec.D))
            self.assertTrue(-ADPCM_A2_MAX_Q11 <= enc.A2 <= ADPCM_A2_MAX_Q11)
            self.assertLessEqual(5 * abs(enc.A1), 5 * (2048 - enc.A2) - 512)
            self.assertTrue(enc.d_min <= enc.D <= enc.d_max)
            if abs(enc.A2) == ADPCM_A2_MAX_Q11:
                a2_clamps += 1
        self.assertGreater(a2_clamps, 10)

    def test_b1_mid_rise_and_sync_reset(self) -> None:
        enc = AdpcmFixed(1, delta_q10=100 << ADPCM_DELTA_FRAC_BITS)
        dec = AdpcmFixed(1, delta_q10=100 << ADPCM_DELTA_FRAC_BITS)
        q, sh_e = enc.encode_step(0, 0)
        sh_d = dec.decode_step(q)
        self.assertEqual(q, 1)
        self.assertEqual(sh_e, 50)
        self.assertEqual(sh_d, 50)
        enc.relock_reset(100 << ADPCM_DELTA_FRAC_BITS)
        dec.relock_reset(100 << ADPCM_DELTA_FRAC_BITS)
        self.assertEqual((enc.A1, enc.A2, enc.s1, enc.s2, enc.D), (dec.A1, dec.A2, dec.s1, dec.s2, dec.D))


if __name__ == "__main__":
    unittest.main()
