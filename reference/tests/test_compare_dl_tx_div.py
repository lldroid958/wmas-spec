"""Unit tests for tools/compare_dl_tx_div.py (Area-2 DL TX diversity).

Run:  python -m unittest reference.tests.test_compare_dl_tx_div -v
Target runtime: < 5 s (stdlib + numpy only).
"""
from __future__ import annotations

import importlib.util
import io
import math
import tempfile
import unittest
from contextlib import redirect_stderr, redirect_stdout
from pathlib import Path

import numpy as np

_ROOT = Path(__file__).resolve().parents[2]
_spec = importlib.util.spec_from_file_location(
    "compare_dl_tx_div", _ROOT / "tools" / "compare_dl_tx_div.py")
mod = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(mod)


class TestEqualPower(unittest.TestCase):
    def test_total_tx_power_unity(self):
        for mode in ("siso", "switched_d1", "cdd", "sfbc"):
            self.assertAlmostEqual(mod.tx_total_power(mode), 1.0, delta=1e-12,
                                   msg=f"mode {mode} violates equal total power")

    def test_two_tx_minus_3db_per_antenna(self):
        for mode in ("cdd", "sfbc"):
            for a in mod.TX_SCALES[mode]:
                self.assertAlmostEqual(a * a, 0.5, delta=1e-12)


class TestAlamoutiFlat(unittest.TestCase):
    def _flat_H(self, fr=256, F=160, seed=3):
        rng = np.random.default_rng(seed)
        h = (rng.standard_normal((fr, 2, 2))
             + 1j * rng.standard_normal((fr, 2, 2))) / math.sqrt(2.0)
        H = np.broadcast_to(h[..., None], (fr, 2, 2, F)).copy()
        return h, H

    def test_zero_leakage_and_mrc_snr_1rx(self):
        h, H = self._flat_H()
        D, I, W, Gf = mod.combine_sfbc(H, rx=1)
        # Zero inter-symbol interference on a flat pair (float64 ~1e-32 round-off).
        np.testing.assert_allclose(I, 0.0, atol=1e-24)
        expect = 0.5 * (np.abs(h[:, 0, 0]) ** 2 + np.abs(h[:, 1, 0]) ** 2)
        np.testing.assert_allclose(D / W, np.broadcast_to(expect[:, None], D.shape),
                                   rtol=1e-12, atol=0.0)
        # Ideal-flat reference gain matches => 0 dB mismatch penalty.
        np.testing.assert_allclose(Gf, D / W, rtol=1e-12, atol=0.0)

    def test_zero_leakage_and_mrc_snr_2rx(self):
        h, H = self._flat_H()
        D, I, W, Gf = mod.combine_sfbc(H, rx=2)
        np.testing.assert_allclose(I, 0.0, atol=1e-24)
        expect = 0.5 * sum(np.abs(h[:, t, r]) ** 2 for t in (0, 1) for r in (0, 1))
        np.testing.assert_allclose(D / W, np.broadcast_to(expect[:, None], D.shape),
                                   rtol=1e-12, atol=0.0)


class TestClusterAlignment(unittest.TestCase):
    def test_all_symbols_partition_into_pairs(self):
        p = mod.load_params()
        arr, _ = mod.build_grid(p)
        self.assertEqual(arr.shape, (8, 160))
        for s in range(8):
            bins = arr[s]
            self.assertEqual(len(set(bins.tolist())), 160)  # no duplicates
            clusters = bins.reshape(40, 4)                 # 40 x 4-SC clusters
            pairs = clusters.reshape(40, 2, 2)             # 2 pairs per cluster
            self.assertEqual(pairs.shape, (40, 2, 2))
            self.assertEqual(160 % 2, 0)                   # no orphan subcarriers
            # Pairs stay inside their cluster; gaps are 1..3 bins (punctures).
            gaps = np.diff(pairs, axis=-1)[..., 0]
            self.assertTrue(np.all((gaps >= 1) & (gaps <= 3)))

    def test_pair_rotation_bijections(self):
        for n in range(16):
            for fn in (mod.dl_assign_10pair, mod.dl_assign_8pair):
                amap = fn(n)
                flat = sorted(j for js in amap.values() for j in js)
                self.assertEqual(flat, list(range(40)))


class TestDiversitySanity(unittest.TestCase):
    def test_sfbc_2x1_beats_siso_flat_uncorrelated(self):
        p = mod.load_params()
        arr, _ = mod.build_grid(p)
        rng = np.random.default_rng(7)
        h = mod.draw_taps(rng, 2000, mod.exp_pdp(0.0, p["ts_ns"]), 2, 2, 0.0)
        Hs = [mod.freq_response(h, arr[s], int(p["fft_n"])) for s in range(8)]
        Ds, _, _, _ = mod.eval_mode("siso", 1, Hs, arr, int(p["fft_n"]))
        Df, If, Wf, _ = mod.eval_mode("sfbc", 1, Hs, arr, int(p["fft_n"]))
        np.testing.assert_allclose(If, 0.0, atol=1e-24)
        g = 10.0 ** 2.5      # 25 dB Es/N0
        thr = 10.0           # 10 dB threshold
        ber_s = float(np.mean(mod.ber16(g * Ds)))
        ber_f = float(np.mean(mod.ber16(g * Df / Wf)))
        out_s = float(np.mean(thr / Ds > g))
        out_f = float(np.mean(thr * Wf / Df > g))
        self.assertLess(ber_f, ber_s)
        self.assertLess(out_f, out_s)


class TestSfbcSelectivity(unittest.TestCase):
    def test_mismatch_monotonic_in_tau(self):
        p = mod.load_params()
        ms = [mod.sfbc_selectivity_metric(600, 11, tau, 0.3, p)
              for tau in (0.0, 50.0, 100.0, 200.0)]
        self.assertEqual(ms[0], 0.0)
        for a, b in zip(ms, ms[1:]):
            self.assertLess(a, b)


class TestCpMargin(unittest.TestCase):
    def test_cp_rule(self):
        p = mod.load_params()
        pdp = mod.exp_pdp(200.0, p["ts_ns"])
        self.assertEqual(len(pdp) - 1, 11)  # floor(6 * 200ns / 104.167ns)
        self.assertTrue(mod.cdd_cp_ok(pdp, 4, int(p["cp_samples"])))
        self.assertFalse(mod.cdd_cp_ok(pdp, 25, int(p["cp_samples"])))


class TestNumerics(unittest.TestCase):
    def test_erfc_vs_math(self):
        x = np.linspace(0.0, 26.0, 2001)
        ref = np.array([math.erfc(float(v)) for v in x])
        got = mod.erfc_pos(x)
        nz = ref > 1e-300
        np.testing.assert_allclose(got[nz], ref[nz], rtol=1e-10, atol=0.0)

    def test_ber16_limits(self):
        self.assertAlmostEqual(float(mod.ber16(np.array([0.0]))[0]), 0.5, delta=1e-12)
        self.assertAlmostEqual(float(mod.ser16(np.array([0.0]))[0]), 0.9375, delta=1e-12)


class TestDeterminism(unittest.TestCase):
    def test_same_seed_identical_output_and_csv(self):
        argv = ["--mode", "all", "--frames", "64", "--snr-min", "0",
                "--snr-max", "12", "--snr-step", "6", "--seed", "5",
                "--tau-rms-ns", "100"]
        outs, csvs = [], []
        for _ in range(2):
            with tempfile.TemporaryDirectory() as td:
                csv_path = str(Path(td) / "r.csv")
                buf, err = io.StringIO(), io.StringIO()
                with redirect_stdout(buf), redirect_stderr(err):
                    rc = mod.main(argv + ["--out-csv", csv_path])
                self.assertEqual(rc, 0)
                outs.append(buf.getvalue())
                csvs.append(Path(csv_path).read_bytes())
        self.assertEqual(outs[0], outs[1])
        self.assertEqual(csvs[0], csvs[1])


if __name__ == "__main__":
    unittest.main()
