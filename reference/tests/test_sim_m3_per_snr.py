"""Unit tests for tools/sim_m3_per_snr.py (M3-RF-1 / Area 3 PER vs. RF SNR harness)."""
from __future__ import annotations

import csv
import math
import os
import sys
import tempfile
import unittest

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
REPO_ROOT = os.path.dirname(os.path.dirname(HERE))
if REPO_ROOT not in sys.path:
    sys.path.insert(0, REPO_ROOT)
REF_DIR = os.path.join(REPO_ROOT, "reference")
if REF_DIR not in sys.path:
    sys.path.insert(0, REF_DIR)

from tools import sim_m3_per_snr as sim  # noqa: E402
from wmas_ref import phy_alloc as pa  # noqa: E402
from wmas_ref import zc_sync as zs  # noqa: E402


class TestSimM3PerSnr(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls.params = sim.PhyParams.from_repo(REPO_ROOT)
        cls.codec = sim.ConvCodecK7()
        cls.estimator = sim.DftCpChannelEstimator(cls.params, dft_mode="wls")

    def test_effective_sinr_matches_link05_and_link12(self) -> None:
        """Verify effective SINR helper reproduces LINK-05 (30.2 dB) & LINK-12 (33.3 dB) within 0.1 dB."""
        sinr_sr1 = sim.compute_effective_sinr_db(
            self.params.dl_snr_nominal_db,
            self.params.dl_evm_floor_db,
            self.params.dl_nmse_gate_db,
        )
        sinr_dft = sim.compute_effective_sinr_db(
            self.params.dl_snr_nominal_db,
            self.params.dl_evm_floor_db,
            self.params.dl_est_nmse_200ns_k0_db,
        )
        self.assertAlmostEqual(sinr_sr1, self.params.dl_sinr_sr1_gate_db, delta=0.1)
        self.assertAlmostEqual(sinr_dft, self.params.dl_sinr_dft_ceiling_db, delta=0.1)
        # Thermal-only (no EVM, no NMSE) must equal physical RF SNR exactly
        sinr_thermal = sim.compute_effective_sinr_db(self.params.dl_snr_nominal_db, None, None)
        self.assertAlmostEqual(sinr_thermal, self.params.dl_snr_nominal_db, places=9)

    def test_dft_iter_smoother_matches_zc_sync_reference(self) -> None:
        """Verify vectorized NumPy CP smoother matches reference/wmas_ref/zc_sync.dl_dft_cp_smooth."""
        active = pa.dl_active_bins()
        active_idx = np.array([b % zs.N_FFT for b in active], dtype=np.int32)
        h_t = np.zeros(zs.N_FFT, dtype=np.complex128)
        h_t[0] = 1.0 + 0j
        h_t[4] = 0.35 - 0.25j
        h_t[17] = -0.1 + 0.15j
        h_freq = np.fft.fft(h_t)[active_idx]

        ref_est = np.array(zs.dl_dft_cp_smooth(active, h_freq.tolist(), iters=10), dtype=np.complex128)
        np_est = self.estimator.smooth_iter_np(h_freq[None, :], iters=10)[0]
        self.assertLess(float(np.max(np.abs(ref_est - np_est))), 1e-12)

    def test_determinism_identical_seed(self) -> None:
        """Identical --seed produces bit-identical PER, BER, NMSE, and effective SINR."""
        kwargs = dict(
            regime="all",
            mode="both",
            snr_points=[12.0, 24.0],
            frames=16,
            seed=1337,
            params=self.params,
            evm_floor_db=self.params.dl_evm_floor_db,
        )
        res1 = sim.run_sweep(**kwargs)
        res2 = sim.run_sweep(**kwargs)
        self.assertEqual(len(res1), len(res2))
        for r1, r2 in zip(res1, res2):
            self.assertEqual(r1.regime, r2.regime)
            self.assertEqual(r1.mode, r2.mode)
            self.assertEqual(r1.frame_errors, r2.frame_errors)
            self.assertEqual(r1.per, r2.per)
            self.assertEqual(r1.ber, r2.ber)
            self.assertEqual(r1.eff_sinr_db, r2.eff_sinr_db)
            self.assertEqual(r1.est_nmse_db, r2.est_nmse_db)

    def test_zero_noise_sanity(self) -> None:
        """At very high SNR with ideal CSI and no EVM floor, both modes produce 0 frame errors."""
        for ch_type in ("awgn", "multipath"):
            for mode in ("10pair", "8pair"):
                res = sim.simulate_point(
                    regime_label=f"{ch_type}_noiseless",
                    channel_type=ch_type,
                    csi_type="ideal",
                    mode=mode,
                    rf_snr_db=60.0,
                    frames=20,
                    seed=42,
                    params=self.params,
                    evm_floor_db=None,
                    tau_rms_ns=self.params.dl_est_tau_rms_max_ns,
                    rician_k_db=0.0,
                    body_loss_db=self.params.dl_body_loss_db,
                    codec=self.codec,
                    estimator=self.estimator,
                )
                self.assertEqual(res.frame_errors, 0, msg=f"{ch_type}/{mode} had errors at 60 dB")
                self.assertEqual(res.ber, 0.0)
                self.assertEqual(res.per, 0.0)
                self.assertTrue(math.isinf(res.est_nmse_db) and res.est_nmse_db < 0)

    def test_monotonicity_and_mode_coding_gain(self) -> None:
        """Higher SNR reduces PER; 8-pair R=2/3 outperforms 10-pair R=3/4 in the error waterfall."""
        # AWGN monotonicity & coding gain check around the waterfall (6 -> 10 -> 14 dB)
        awgn_10 = sim.run_sweep(
            regime="awgn",
            mode="10pair",
            snr_points=[6.0, 10.0, 14.0],
            frames=40,
            seed=99,
            params=self.params,
            evm_floor_db=None,
        )
        awgn_8 = sim.run_sweep(
            regime="awgn",
            mode="8pair",
            snr_points=[6.0, 10.0, 14.0],
            frames=40,
            seed=99,
            params=self.params,
            evm_floor_db=None,
        )
        # Non-increasing PER across SNR sweep (allow small Monte Carlo tolerance = 0.05)
        for curve in (awgn_10, awgn_8):
            self.assertGreaterEqual(curve[0].per + 0.05, curve[1].per)
            self.assertGreaterEqual(curve[1].per + 0.05, curve[2].per)
            self.assertGreater(curve[0].per, curve[2].per)

        # At 10 dB AWGN (high error waterfall), 8-pair R=2/3 has strictly lower PER/BER than 10-pair R=3/4
        self.assertLess(awgn_8[1].per, awgn_10[1].per)
        self.assertLess(awgn_8[1].ber, awgn_10[1].ber)

        # Multipath DFT monotonicity across 8 -> 16 -> 28 dB
        mp_dft = sim.run_sweep(
            regime="multipath",
            mode="10pair",
            snr_points=[8.0, 16.0, 28.0],
            frames=30,
            seed=77,
            params=self.params,
            evm_floor_db=self.params.dl_evm_floor_db,
            csi_option="dft",
        )
        self.assertGreaterEqual(mp_dft[0].per + 0.05, mp_dft[1].per)
        self.assertGreaterEqual(mp_dft[1].per + 0.05, mp_dft[2].per)
        self.assertGreater(mp_dft[0].per, mp_dft[2].per)
        # At 28 dB RF SNR, DFT CP-windowed estimator must clear the -33 dB SR-1 NMSE gate
        self.assertLessEqual(mp_dft[2].est_nmse_db, self.params.dl_nmse_gate_db)

    def test_csv_output_schema_and_cli(self) -> None:
        """Output CSV schema matches documented columns and CLI writes valid numeric rows."""
        with tempfile.TemporaryDirectory() as tmpdir:
            out_csv = os.path.join(tmpdir, "m3_results.csv")
            rc = sim.main(
                [
                    "--regime",
                    "multipath",
                    "--mode",
                    "10pair",
                    "--snr-min",
                    "12",
                    "--snr-max",
                    "24",
                    "--snr-step",
                    "12",
                    "--frames",
                    "10",
                    "--seed",
                    "7",
                    "--out-csv",
                    out_csv,
                ]
            )
            self.assertEqual(rc, 0)
            self.assertTrue(os.path.exists(out_csv))
            with open(out_csv, encoding="utf-8", newline="") as fh:
                reader = csv.DictReader(fh)
                self.assertEqual(reader.fieldnames, sim.CSV_COLUMNS)
                rows = list(reader)
            # multipath auto mode produces multipath_ideal + multipath_dft x 2 SNR points = 4 rows
            self.assertEqual(len(rows), 4)
            regimes_seen = {r["regime"] for r in rows}
            self.assertEqual(regimes_seen, {"multipath_ideal", "multipath_dft"})
            for r in rows:
                self.assertEqual(r["mode"], "10pair")
                self.assertEqual(int(r["frames_run"]), 10)
                self.assertGreaterEqual(int(r["frame_errors"]), 0)
                self.assertLessEqual(int(r["frame_errors"]), 10)
                self.assertTrue(0.0 <= float(r["per"]) <= 1.0)
                self.assertTrue(0.0 <= float(r["ber"]) <= 1.0)
                float(r["rf_snr_db"])
                float(r["eff_sinr_db"])
                float(r["est_nmse_db"])


if __name__ == "__main__":
    unittest.main()
