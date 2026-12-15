import cmath, math, os, sys, unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
from wmas_ref import zc_sync as zs


class ZcSyncM1(unittest.TestCase):
    def test_zc90_periodicity_and_cazac(self):
        for u in (7, 13):
            seq = zs.zc90_sequence(u)
            # Periodicity x[n + 90] = x[n]
            max_per_err = max(
                abs(cmath.exp(-1j * math.pi * u * ((n + 90) ** 2) / 90) - seq[n])
                for n in range(90)
            )
            self.assertLess(max_per_err, 1e-11)
            # Zero periodic autocorrelation sidelobes
            max_sidelobe = max(
                abs(sum(seq[n] * seq[(n + tau) % 90].conjugate() for n in range(90))) / 90.0
                for tau in range(1, 90)
            )
            self.assertLess(max_sidelobe, 1e-12)

    def test_zc90_cross_correlation_bounded(self):
        # Verify co-prime roots u=7 and u=13 maintain bounded cross-correlation on the 256-IFFT grid.
        t7 = zs.dl_sync_time_symbol(7)[zs.N_CP:]
        t13 = zs.dl_sync_time_symbol(13)[zs.N_CP:]
        norm = (sum(abs(x) ** 2 for x in t7) * sum(abs(x) ** 2 for x in t13)) ** 0.5
        peak = max(
            abs(sum(t7[n] * t13[(n + tau) % zs.N_FFT].conjugate() for n in range(zs.N_FFT))) / norm
            for tau in range(zs.N_FFT)
        )
        self.assertLess(peak, 0.26)

    def test_cfo_acquisition_and_dcxo_envelope(self):
        sym = zs.dl_sync_time_symbol(7)
        ref = sym[zs.N_CP:]  # 256-sample useful part
        # Exact zero-CFO reference peak
        peak0 = abs(sum(ref[n] * ref[n].conjugate() for n in range(zs.N_FFT)))
        for df_frac, max_loss_db in ((0.0, 1e-9), (0.25, 1.0), (0.50, 3.90)):
            rx = [sym[i] * cmath.exp(2j * math.pi * df_frac * i / zs.N_FFT) for i in range(len(sym))]
            mags = [
                abs(sum(rx[start + n] * ref[n].conjugate() for n in range(zs.N_FFT)))
                for start in range(len(sym) - zs.N_FFT + 1)
            ]
            best_idx = max(range(len(mags)), key=mags.__getitem__)
            self.assertEqual(best_idx, zs.N_CP)
            loss_db = 20.0 * math.log10(peak0 / mags[best_idx])
            self.assertLessEqual(loss_db, max_loss_db)


if __name__ == "__main__":
    unittest.main()
