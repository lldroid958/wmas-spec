import json, math, os, random, sys, unittest
from fractions import Fraction
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
from wmas_ref import band0_bfp as b0
from wmas_ref import tpdf_prng as tp
sys.path.insert(0, os.path.dirname(os.path.dirname(HERE)))
from tools.params import load_params


class Band0(unittest.TestCase):
    def test_constants_match_params(self):
        p = load_params()
        self.assertEqual((b0.E_MIN, b0.E_MAX), (p["e_b_min"]["value"], p["e_b_max"]["value"]))
        self.assertEqual(b0.OFFSET, p["scale_offset"]["value"])
        self.assertEqual(b0.PCM_MAX, 2 ** (p["pcm_bits"]["value"] - 1) - 1)

    def test_exponent_extremes(self):
        self.assertEqual(b0.select_exponent(0), 15)
        # Spec C §5.1 says e_b = 15 "tracks peaks down to 2^9" and e_b = 0 maps 2^24 to 2^15.
        # Both land exactly on 2^15 = PCM_MAX + 1, so an exact power-of-two peak is ambiguous
        # (GAP-2).  The model's no-avoidable-saturation rule picks the next-lower exponent there.
        self.assertEqual(b0.select_exponent(2 ** 9 - 1), 15)
        self.assertEqual(b0.select_exponent(2 ** 9), 14)
        self.assertEqual(b0.select_exponent(2 ** 24), 0)

    def test_no_overflow_when_a_solution_exists(self):
        for peak in (1, 100, 5000, 2 ** 15, 2 ** 20, 16_776_704):
            e, q = b0.encode([peak, -peak, 0, 0, 0, 0])
            self.assertTrue(all(-32768 <= v <= 32767 for v in q))
            self.assertLess(abs(q[0]), 32768)
            # selected exponent is the largest feasible one
            if e < 15:
                self.assertGreater(peak << (e + 1), b0.PCM_MAX << b0.OFFSET)

    def test_full_scale_edge_saturates_by_one_lsb(self):
        # Spec C §5.1 says e_b = 0 maps 2^24 peaks to 2^15 "without saturation".
        # 2^15 > PCM_MAX, so the positive full-scale M/S peak does saturate (by 1 LSB).
        e, q = b0.encode([2 ** 24 - 2, 0, 0, 0, 0, 0])
        self.assertEqual((e, q[0]), (0, 32767))
        e, q = b0.encode([-(2 ** 24), 0, 0, 0, 0, 0])
        self.assertEqual((e, q[0]), (0, -32768))                 # negative side fits exactly

    def test_roundtrip_error_bound(self):
        x = [1234567, -987654, 31, -7, 0, 2 ** 20]
        e, q = b0.encode(x)
        xh = b0.decode(e, q)
        lsb = Fraction(2) ** (b0.OFFSET - e)
        for a, b in zip(x, xh):
            self.assertLessEqual(abs(Fraction(a) - b), lsb / 2)

    def test_stateless(self):
        x = [5, 4, 3, 2, 1, 0]
        self.assertEqual(b0.encode(x), b0.encode(x))

    def test_golden_vectors(self):
        path = os.path.join(os.path.dirname(HERE), "vectors", "band0_bfp_boundaries.json")
        with open(path, encoding="utf-8") as fh:
            doc = json.load(fh)
        self.assertEqual(doc["rounding"], b0.ROUNDING)
        for v in doc["vectors"]:
            e, q = b0.encode(v["x"])
            self.assertEqual((e, q), (v["e_b"], v["q"]), v["x"])
            self.assertEqual([str(t) for t in b0.decode(e, q)], v["x_hat"])

    def test_closed_form_exponent_formula(self):
        for p in (0, 1, 511, 512, 513, 1023, 1024, 32767, 32768, 2 ** 20, 16_776_704, 16_776_705, 2 ** 24):
            expected = max(0, min(15, math.floor(9 + math.log2(32767 / max(p, 1)))))
            self.assertEqual(b0.select_exponent(p), expected, f"peak={p}")

    def test_m1_cod1_post_scaling_tpdf_sqnr(self):
        rng = tp.TpdfPrng(seed=tp.TPDF_SEED, width_bits=tp.TPDF_WIDTH_BITS)
        n_samples = 600
        for e_target in range(b0.E_MIN, b0.E_MAX + 1):
            amp = (b0.PCM_MAX * 0.99) * (2.0 ** (b0.OFFSET - e_target))
            err_sq = 0.0
            for idx in range(0, n_samples, 6):
                frame = [round(amp * math.sin(2.0 * math.pi * 1000.0 * (idx + k) / 12000.0)) for k in range(6)]
                dither = [rng.tpdf_fraction() for _ in range(6)]
                e, q = b0.encode(frame, dither=dither)
                self.assertEqual(e, e_target)
                xh = b0.decode(e, q)
                for orig, rec in zip(frame, xh):
                    diff = float(orig) - float(rec)
                    err_sq += diff * diff
            mse = err_sq / n_samples
            peak_sqnr = 10.0 * math.log10((amp * amp) / mse)
            self.assertGreaterEqual(peak_sqnr, 95.0, f"e_b={e_target}")

    def test_tpdf_prng_and_dithered_golden_vectors(self):
        p = load_params()
        self.assertEqual(list(tp.TPDF_SHIFTS), p["tpdf_prng_shifts"]["value"])
        self.assertEqual(tp.TPDF_WIDTH_BITS, p["tpdf_prng_width_bits"]["value"])
        self.assertEqual(tp.TPDF_BASE_SEED, p["tpdf_prng_seed"]["value"])
        self.assertEqual(tp.TPDF_WARMUP_DRAWS, p["tpdf_prng_warmup_draws"]["value"])
        self.assertEqual(tp.TPDF_STREAMS_PER_PAIR, p["tpdf_streams_per_pair"]["value"])

        # Per-stream SplitMix32 seed independence across all 8 M/S x band streams
        seeds = [tp.derive_stream_seed(tp.TPDF_BASE_SEED, sid) for sid in range(tp.TPDF_STREAMS_PER_PAIR)]
        self.assertEqual(len(set(seeds)), tp.TPDF_STREAMS_PER_PAIR)
        self.assertTrue(all(s != 0 for s in seeds))

        # Warm-up discard (16 draws) and consumption order (u1 + u2 consecutive draws)
        rng_raw = tp.TpdfPrng(seed=tp.TPDF_BASE_SEED, stream_id=0, warmup_draws=0)
        for _ in range(tp.TPDF_WARMUP_DRAWS):
            rng_raw.next_u32()
        u1 = Fraction((rng_raw.next_u32() >> 16) & 0xFFFF, 65536) - Fraction(1, 2)
        u2 = Fraction((rng_raw.next_u32() >> 16) & 0xFFFF, 65536) - Fraction(1, 2)
        rng_norm = tp.TpdfPrng(seed=tp.TPDF_BASE_SEED, stream_id=0)
        self.assertEqual(rng_norm.tpdf_fraction(), u1 + u2)

        # GAP-1: half-away-from-zero tie behavior (avoids IEEE ties-to-even even-code bias)
        for num, expected in ((1, 1), (-1, -1), (3, 2), (-3, -2), (5, 3), (-5, -3)):
            self.assertEqual(b0._round(Fraction(num, 2)), expected)

        # Verify upper-16-bit slice Q16 golden vectors bit-for-bit
        path = os.path.join(os.path.dirname(HERE), "vectors", "band0_bfp_tpdf_vectors.json")
        with open(path, encoding="utf-8") as fh:
            doc = json.load(fh)
        self.assertEqual(doc["prng"], "xorshift32")
        self.assertEqual(doc["slice"], "upper_16_bits_q16")
        self.assertEqual(doc["seed_derivation"], "splitmix32_fmix32")
        self.assertEqual(doc["warmup_draws"], tp.TPDF_WARMUP_DRAWS)
        self.assertEqual(doc["reset_cadence"], "never_reseed_in_operation")
        self.assertEqual(doc["rounding"], "half_away_from_zero")
        rng = tp.TpdfPrng(seed=tp.TPDF_BASE_SEED, stream_id=doc["stream_id"], width_bits=tp.TPDF_WIDTH_BITS)
        for v in doc["vectors"]:
            dither = [rng.tpdf_fraction() for _ in range(6)]
            self.assertEqual([str(d) for d in dither], v["dither"])
            e, q = b0.encode(v["x"], dither=dither)
            self.assertEqual((e, q), (v["e_b"], v["q"]))
            self.assertEqual([str(t) for t in b0.decode(e, q)], v["x_hat"])


if __name__ == "__main__":
    unittest.main()
