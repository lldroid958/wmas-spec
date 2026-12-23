"""Unit tests for tools/study_dl_fec_short_block.py (stdlib unittest + numpy).

Runtime target: < 5 s on a laptop.  All tests are deterministic.
Run:  python -m unittest reference.tests.test_study_dl_fec_short_block -v
  or: python -m unittest discover -s reference/tests -p 'test_study_dl_fec*.py' -v
"""
import sys
import unittest
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]  # repo root (reference/tests/..)
sys.path.insert(0, str(ROOT / "tools"))

import study_dl_fec_short_block as fec  # noqa: E402


def _rand_payload(rng, F):
    return rng.integers(0, 2, size=(F, fec.K_PAYLOAD), dtype=np.uint8)


class TestK7(unittest.TestCase):
    def test_exact_lengths(self):
        keep12, rep12 = fec.k7_rate_plan("r12")
        keep23, rep23 = fec.k7_rate_plan("r23")
        keep34, rep34 = fec.k7_rate_plan("r34")
        self.assertEqual(keep12.size, 768); self.assertEqual(rep12.size, 0)
        self.assertEqual(keep23.size, 576); self.assertEqual(rep23.size, 64)
        self.assertEqual(keep34.size, 512); self.assertEqual(rep34.size, 0)
        rng = np.random.default_rng(7)
        data = _rand_payload(rng, 4)
        for rate, n in (("r12", 768), ("r23", 640), ("r34", 512)):
            cw, info = fec.k7_encode_frame(data, rate)
            self.assertEqual(info.shape, (4, 384))
            self.assertEqual(cw.shape, (4, n))
            self.assertTrue(np.all(info[:, 378:] == 0))  # 6 zero tail bits

    def test_noiseless_roundtrip_all_rates(self):
        rng = np.random.default_rng(11)
        data = _rand_payload(rng, 8)
        for rate in ("r12", "r23", "r34"):
            cw, info = fec.k7_encode_frame(data, rate)
            llr = (1.0 - 2.0 * cw.astype(np.float64)) * 12.0
            hat = fec.viterbi_decode(fec.k7_depuncture(llr, rate))
            self.assertTrue(np.array_equal(hat, info),
                            f"rate {rate}: noiseless round-trip failed")
            self.assertTrue(np.array_equal(hat[:, :378], data))

    def test_single_coded_bit_flip_corrected(self):
        # dfree=10 mother code: one isolated hard channel error must vanish.
        rng = np.random.default_rng(13)
        data = _rand_payload(rng, 6)
        for rate, n in (("r12", 768), ("r23", 640), ("r34", 512)):
            cw, info = fec.k7_encode_frame(data, rate)
            llr = (1.0 - 2.0 * cw.astype(np.float64)) * 8.0
            for f, pos in enumerate((0, 7, n // 3, n // 2, n - 2, n - 1)):
                llr[f, pos] = -llr[f, pos]      # single sign flip per frame
            hat = fec.viterbi_decode(fec.k7_depuncture(llr, rate))
            self.assertTrue(np.array_equal(hat, info),
                            f"rate {rate}: single-flip correction failed")


class TestPolar(unittest.TestCase):
    def setUp(self):
        self.frozen = fec.polar_frozen_set(fec.K_INFO, fec.POLAR_MOTHER, "ga",
                                           10 ** 0.2 * 384 / 512)
        self.info_idx = np.flatnonzero(~self.frozen)

    def test_crc6_properties(self):
        z = np.zeros((3, fec.K_PAYLOAD), dtype=np.uint8)
        self.assertTrue(np.all(fec.crc6(z) == 0))
        rng = np.random.default_rng(3)
        d = _rand_payload(rng, 5)
        cw = np.concatenate([d, fec.crc6(d)], axis=1)
        self.assertTrue(np.all(fec.crc6(cw) == 0))  # zero syndrome on codeword

    def test_noiseless_roundtrip_512(self):
        rng = np.random.default_rng(17)
        data = _rand_payload(rng, 8)
        x = fec.polar_encode(data, self.info_idx)
        self.assertEqual(x.shape, (8, 512))
        llr = (1.0 - 2.0 * x.astype(np.float64)) * 12.0
        for decoder, L in (("sc", 1), ("scl", 8)):
            hat, ok = fec.polar_decode_payload(llr, self.frozen, self.info_idx,
                                               decoder, L)
            self.assertTrue(np.array_equal(hat, data), f"{decoder} round-trip")
            self.assertTrue(np.all(ok))

    def test_noiseless_roundtrip_r23_640(self):
        rng = np.random.default_rng(19)
        data = _rand_payload(rng, 4)
        x = fec.polar_encode(data, self.info_idx)
        cw, rep = fec.polar_rate_match(x, "r23")
        self.assertEqual(cw.shape, (4, 640))
        self.assertEqual(rep.size, 128)
        llr = (1.0 - 2.0 * cw.astype(np.float64)) * 12.0
        hat, ok = fec.polar_decode_payload(fec.polar_llr_combine(llr, rep),
                                           self.frozen, self.info_idx, "scl", 4)
        self.assertTrue(np.array_equal(hat, data))
        self.assertTrue(np.all(ok))


class TestPPV(unittest.TestCase):
    def test_strictly_monotonic_in_snr(self):
        # z(SNR) must be strictly increasing everywhere (mathematically exact
        # monotonicity of the PPV helper); BLER = Q(z) must be non-increasing
        # everywhere and strictly decreasing wherever float64 can represent
        # it (Q saturates at exactly 1.0 / 0.0 in the far tails).
        grid = np.arange(-2.0, 6.01, 0.5)
        for n in (512, 640):
            for constrained in (True, False):
                z = fec.ppv_zstat(grid, fec.K_INFO, n, constrained)
                self.assertTrue(np.all(np.diff(z) > 0.0),
                                f"PPV z not strictly increasing (n={n}, "
                                f"constrained={constrained}): {z}")
                b = fec.ppv_bler(grid, fec.K_INFO, n, constrained)
                self.assertTrue(np.all(np.diff(b) <= 0.0))
                interior = (b > 0.0) & (b < 1.0)
                bi = b[interior]
                self.assertTrue(np.all(np.diff(bi) < 0.0),
                                f"PPV BLER not strictly decreasing on (0,1) "
                                f"(n={n}, constrained={constrained}): {bi}")
                self.assertTrue(np.all((b >= 0.0) & (b <= 1.0)))

    def test_required_ebn0_consistency(self):
        for n in (512, 640):
            t = fec.ppv_required_ebn0(fec.K_INFO, n, 1e-2, True)
            self.assertAlmostEqual(fec.ppv_bler(t, fec.K_INFO, n, True),
                                   1e-2, delta=2e-4)


class TestDeterminism(unittest.TestCase):
    def test_fixed_seed_identical_results(self):
        cfg = fec.StudyConfig(codes=("k7", "polar"), rates=("r34", "r23"),
                              ebn0=(2.0, 3.0), frames=8, seed=424242,
                              scl_list=4, batch=8)
        r1 = fec.run_study(cfg)["rows"]
        r2 = fec.run_study(cfg)["rows"]
        self.assertEqual(len(r1), len(r2))
        for a, b in zip(r1, r2):
            for k in ("code", "rate", "ebn0_db", "bit_errors", "block_errors",
                      "bler", "ber", "undetected_blocks"):
                self.assertEqual(a[k], b[k], f"{k} differs under fixed seed")


if __name__ == "__main__":
    unittest.main()
