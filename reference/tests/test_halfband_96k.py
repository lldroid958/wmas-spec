"""
reference/tests/test_halfband_96k.py

Unit tests for the 47-tap half-band 96k<->48k bridge reference model.
stdlib unittest + numpy only. Run from repo root:

    python -m unittest reference/tests/test_halfband_96k.py -v

# ASSUMPTION: hard anchors are 17.5 kHz passband / 31 kHz stopband because
#   fp=20 kHz AND fsb=28 kHz AND >80 dB is infeasible at N=47 (see module
#   feasibility note). The 28 kHz tone is checked for transition-band
#   sanity only, and its measured attenuation is printed for the record.
# ASSUMPTION: sweep floors (60/70/80/80 dB for Q1.15/17/19/23) are chosen
#   with provable worst-case margin: stopband error <= float floor +
#   sum|coeff error| <= float floor + 18.5 LSB (25 taps, <=6 residual
#   adjustments of +1 LSB). Tighten after the first verified local run.
"""
import importlib.util
import os
import unittest

import numpy as np

try:
    from reference.wmas_ref.halfband_96k import (
        design_halfband_47, quantize_coeffs, symmetric_pairs,
        HalfBandDecim2, HalfBandInterp2, analyze_response, atten_db_at,
        emit_sv_coeffs, N_TAPS, CENTER, AUDIO_BITS, DEFAULT_BETA,
        RECOMMENDED_FRAC, PB_TEST_EDGE_HZ, SB_TEST_EDGE_HZ,
    )
except Exception:
    # Fallback: load the module directly by path (robust to package init).
    _p = os.path.abspath(os.path.join(
        os.path.dirname(__file__), "..", "wmas_ref", "halfband_96k.py"))
    _spec = importlib.util.spec_from_file_location("halfband_96k", _p)
    _mod = importlib.util.module_from_spec(_spec)
    _spec.loader.exec_module(_mod)
    design_halfband_47 = _mod.design_halfband_47
    quantize_coeffs = _mod.quantize_coeffs
    symmetric_pairs = _mod.symmetric_pairs
    HalfBandDecim2 = _mod.HalfBandDecim2
    HalfBandInterp2 = _mod.HalfBandInterp2
    analyze_response = _mod.analyze_response
    atten_db_at = _mod.atten_db_at
    emit_sv_coeffs = _mod.emit_sv_coeffs
    N_TAPS, CENTER, AUDIO_BITS = _mod.N_TAPS, _mod.CENTER, _mod.AUDIO_BITS
    DEFAULT_BETA = _mod.DEFAULT_BETA
    RECOMMENDED_FRAC = _mod.RECOMMENDED_FRAC
    PB_TEST_EDGE_HZ, SB_TEST_EDGE_HZ = _mod.PB_TEST_EDGE_HZ, _mod.SB_TEST_EDGE_HZ

FS_HI, FS_LO = 96000.0, 48000.0
INT24_LO, INT24_HI = -(1 << 23), (1 << 23) - 1
FRAC = RECOMMENDED_FRAC


def _tone_amp(y, f_hz, fs):
    """Coherent single-tone amplitude via complex projection."""
    m = np.arange(y.size)
    c = np.mean(np.asarray(y, dtype=np.float64)
                * np.exp(-2j * np.pi * f_hz * m / fs))
    return 2.0 * abs(c)


def _sine_int24(f_hz, n_samples, amp_frac=0.9, fs=FS_HI):
    n = np.arange(n_samples)
    x = amp_frac * INT24_HI * np.sin(2.0 * np.pi * f_hz * n / fs)
    return np.round(x).astype(np.int64)


class TestDesignStructure(unittest.TestCase):
    def test_tap_count_zeros_center_symmetry_dc(self):
        h = design_halfband_47()
        self.assertEqual(h.size, 47)
        self.assertEqual(h[CENTER], 0.5)                 # exact
        for m in range(1, 12):
            self.assertEqual(h[CENTER + 2 * m], 0.0)     # exact zeros
            self.assertEqual(h[CENTER - 2 * m], 0.0)
        np.testing.assert_array_equal(h, h[::-1])        # exact mirror
        self.assertAlmostEqual(float(h.sum()), 1.0, places=12)

    def test_twelve_unique_pairs_plus_center(self):
        # 12 non-zero symmetric pairs (odd offsets 1..23) + center tap.
        # (The task's "11 outer pairs" parenthetical is inconsistent with
        # N=47; there are 11 ZERO pairs and 12 NON-ZERO pairs.)
        h = design_halfband_47()
        q = quantize_coeffs(h, FRAC)
        pairs, center = symmetric_pairs(q)
        self.assertEqual(len(pairs), 12)
        self.assertTrue(all(v != 0 for _, v in pairs))
        for k, v in pairs:
            self.assertEqual(int(q[k]), int(q[N_TAPS - 1 - k]))
        self.assertEqual(center, 1 << (FRAC - 1))
        self.assertEqual(int(q.sum()), 1 << FRAC)        # DC-exact


class TestFrequencyResponse(unittest.TestCase):
    def test_float_stopband_passband_dc_delay(self):
        h = design_halfband_47()
        a = analyze_response(h)
        self.assertGreater(a["stopband_atten_db"], 80.0)   # >=31 kHz band
        self.assertLess(a["stopband_edge_hz"], SB_TEST_EDGE_HZ)
        self.assertGreater(a["passband_edge_hz"], 17000.0)
        a175 = analyze_response(h, pb_edge_hz=PB_TEST_EDGE_HZ)
        self.assertLessEqual(a175["passband_ripple_db"], 0.01)
        self.assertAlmostEqual(a["dc_gain"], 1.0, places=12)
        self.assertEqual(a["group_delay_samples"], 23.0)
        self.assertAlmostEqual(a["group_delay_us"], 239.583333, places=4)
        self.assertTrue(a["symmetric"])

    def test_fixed_recommended_width_stopband(self):
        h = design_halfband_47()
        q = quantize_coeffs(h, FRAC)
        hf = q.astype(np.float64) / float(1 << FRAC)
        a = analyze_response(hf, pb_edge_hz=PB_TEST_EDGE_HZ)
        self.assertGreater(a["stopband_atten_db"], 80.0)
        self.assertLessEqual(a["passband_ripple_db"], 0.01)
        self.assertAlmostEqual(a["dc_gain"], 1.0, places=12)

    def test_quantization_sweep_all_widths(self):
        h = design_halfband_47()
        # Floors with provable worst-case margin (see module header).
        floors = {15: 60.0, 17: 70.0, 19: 80.0, 23: 80.0}
        for frac, floor in floors.items():
            with self.subTest(frac=frac):
                q = quantize_coeffs(h, frac)
                hf = q.astype(np.float64) / float(1 << frac)
                a = analyze_response(hf, pb_edge_hz=PB_TEST_EDGE_HZ)
                self.assertGreater(a["stopband_atten_db"], floor)
                self.assertLessEqual(a["passband_ripple_db"], 0.01)
                self.assertEqual(int(q.sum()), 1 << frac)      # DC-exact
                self.assertEqual(int(q[CENTER]), 1 << (frac - 1))
                np.testing.assert_array_equal(q, q[::-1])
                for m in range(1, 12):
                    self.assertEqual(int(q[CENTER + 2 * m]), 0)
                    self.assertEqual(int(q[CENTER - 2 * m]), 0)
                pairs, _ = symmetric_pairs(q)
                nz = sum(1 for _, v in pairs if v != 0)
                self.assertGreaterEqual(nz, 11)   # Q1.15 loses outer pair
                self.assertLessEqual(nz, 12)
                # Accumulator bound: L1 < 2 -> |acc| < 2**(24+frac)
                self.assertLess(int(np.abs(q).sum()), 1 << (frac + 1))
                self.assertLessEqual(25 + frac, 48)  # fits DSP48E1 P
                # Each width runs cleanly through the streaming cores.
                rng = np.random.default_rng(100 + frac)
                x = rng.integers(INT24_LO, INT24_HI + 1, 256, dtype=np.int64)
                y = HalfBandDecim2(q, frac).process(x)
                z = HalfBandInterp2(q, frac).process(y)
                self.assertEqual(y.size, 128)
                self.assertEqual(z.size, 256)
                self.assertTrue(np.all((y >= INT24_LO) & (y <= INT24_HI)))
                self.assertTrue(np.all((z >= INT24_LO) & (z <= INT24_HI)))


class TestImpulseDelays(unittest.TestCase):
    def test_one_way_23_round_trip_46(self):
        q = quantize_coeffs(design_halfband_47(), FRAC)
        imp = np.zeros(120, dtype=np.int64)
        imp[0] = INT24_HI
        y = HalfBandDecim2(q, FRAC).process(imp)        # 60 outputs @48k
        nz = np.flatnonzero(y)
        self.assertEqual(int(nz.min()), 0)
        self.assertEqual(int(nz.max()), 23)             # 24-tap response
        # Symmetric about m = 11.5 @48k == 23 samples @96k (one-way).
        for m in range(24):
            self.assertEqual(int(y[m]), int(y[23 - m]))
        self.assertTrue(np.all(y[24:] == 0))
        z = HalfBandInterp2(q, FRAC).process(y)         # 120 outputs @96k
        self.assertEqual(int(np.argmax(z)), 46)         # round-trip peak
        for d in range(47):                             # exact mirror @46
            self.assertEqual(int(z[46 - d]), int(z[46 + d]))
        self.assertTrue(np.all(z[93:] == 0))            # support 0..92
        # Interpolator alone: impulse response centered at 23 @96k.
        zi = HalfBandInterp2(q, FRAC).process(imp[:60])
        for d in range(24):
            self.assertEqual(int(zi[23 - d]), int(zi[23 + d]))


class TestBitExactness(unittest.TestCase):
    def test_push_equals_process_across_blocks(self):
        q = quantize_coeffs(design_halfband_47(), FRAC)
        rng = np.random.default_rng(42)
        x = rng.integers(INT24_LO, INT24_HI + 1, 501, dtype=np.int64)
        dec_a, dec_b = HalfBandDecim2(q, FRAC), HalfBandDecim2(q, FRAC)
        pushed = [v for v in (dec_a.push(int(s)) for s in x) if v is not None]
        blocked = np.concatenate([dec_b.process(c) for c in
                                  (x[:100], x[100:107], x[107:108],
                                   x[108:308], x[308:])])
        np.testing.assert_array_equal(np.array(pushed, dtype=np.int64),
                                      blocked)
        y = blocked
        int_a, int_b = HalfBandInterp2(q, FRAC), HalfBandInterp2(q, FRAC)
        pushed_z = []
        for s in y:
            e, o = int_a.push(int(s))
            pushed_z.extend((e, o))
        blocked_z = np.concatenate([int_b.process(c) for c in
                                    (y[:33], y[33:200], y[200:])])
        np.testing.assert_array_equal(np.array(pushed_z, dtype=np.int64),
                                      blocked_z)


class TestDcAndSaturation(unittest.TestCase):
    def test_dc_gain_exact_both_directions(self):
        q = quantize_coeffs(design_halfband_47(), FRAC)
        const = 1234567
        y = HalfBandDecim2(q, FRAC).process(np.full(120, const, np.int64))
        self.assertTrue(np.all(y[23:] == const))        # steady state exact
        z = HalfBandInterp2(q, FRAC).process(np.full(60, const, np.int64))
        self.assertTrue(np.all(z[46:] == const))

    def test_worst_case_saturation_no_wraparound(self):
        q = quantize_coeffs(design_halfband_47(), FRAC)
        # Sign-aligned full-scale input maximizes |acc| = 2**23 * sum|q|.
        signs = np.sign(q).astype(np.int64)
        x_neg = np.zeros(60, dtype=np.int64)
        x_pos = np.zeros(60, dtype=np.int64)
        for j in range(N_TAPS):
            s = int(signs[N_TAPS - 1 - j])
            x_neg[j] = INT24_LO if s > 0 else (INT24_HI if s < 0 else 0)
            x_pos[j] = INT24_HI if s > 0 else (INT24_LO if s < 0 else 0)
        y_neg = HalfBandDecim2(q, FRAC).process(x_neg)
        y_pos = HalfBandDecim2(q, FRAC).process(x_pos)
        self.assertEqual(int(y_neg[23]), INT24_LO)      # clean saturation
        self.assertEqual(int(y_pos[23]), INT24_HI)
        for y in (y_neg, y_pos):
            self.assertTrue(np.all((y >= INT24_LO) & (y <= INT24_HI)))
        g = q[0::2]
        gs = np.sign(g).astype(np.int64)
        xi = np.zeros(30, dtype=np.int64)
        for m in range(24):
            xi[m] = INT24_HI * gs[23 - m]
        zi = HalfBandInterp2(q, FRAC).process(xi)
        self.assertEqual(int(zi[46]), INT24_HI)
        self.assertTrue(np.all((zi >= INT24_LO) & (zi <= INT24_HI)))


class TestTddAlignment(unittest.TestCase):
    def test_zero_slip_2000_frames(self):
        q = quantize_coeffs(design_halfband_47(), FRAC)
        dec, interp = HalfBandDecim2(q, FRAC), HalfBandInterp2(q, FRAC)
        rng = np.random.default_rng(7)
        stream = rng.integers(INT24_LO, INT24_HI + 1, 96000, dtype=np.int64)
        n96 = n48 = clk = 0
        ys, zs = [], []
        for fr in range(2000):
            y = dec.process(stream[fr * 48:(fr + 1) * 48])
            self.assertEqual(y.size, 24)                # 48@96k -> 24@48k
            z = interp.process(y)
            self.assertEqual(z.size, 48)                # 24@48k -> 48@96k
            ys.append(y)
            zs.append(z)
            n96 += 48
            n48 += int(y.size)
            clk += 4800                                 # 48 * 100 clocks
            self.assertEqual(n96 * 100, clk)            # 9.6 MSPS exact
            self.assertEqual(n48 * 200, clk)
            self.assertEqual(clk % 4800, 0)             # superframe boundary
            self.assertEqual((clk // 300) % 16, 0)      # tdd_phase[3:0]==0
        self.assertEqual(n96, 96000)                    # 1.000000 s
        self.assertEqual(n48, 48000)
        self.assertEqual(clk, 9600000)                  # zero drift/slip
        # Frame-chunked streaming == single-block streaming (state check).
        dec2, interp2 = HalfBandDecim2(q, FRAC), HalfBandInterp2(q, FRAC)
        y_full = dec2.process(stream)
        z_full = interp2.process(y_full)
        np.testing.assert_array_equal(np.concatenate(ys), y_full)
        np.testing.assert_array_equal(np.concatenate(zs), z_full)
        self.assertEqual(z_full.size, 96000)


class TestAliasRejection(unittest.TestCase):
    def test_stopband_tones_gt_80db(self):
        h = design_halfband_47()
        q = quantize_coeffs(h, FRAC)
        amp = 0.9 * INT24_HI
        for f_tone in (31000.0, 33000.0, 37000.0, 41000.0, 45000.0, 47000.0):
            with self.subTest(f=f_tone):
                self.assertGreater(atten_db_at(h, f_tone), 80.0)  # float
                x = _sine_int24(f_tone, 96000)
                y = HalfBandDecim2(q, FRAC).process(x)
                f_alias = FS_LO - f_tone                # folds into 0..24k
                a_out = _tone_amp(y, f_alias, FS_LO)
                atten = 20.0 * np.log10(amp / max(a_out, 1e-12))
                self.assertGreater(atten, 80.0)         # fixed-point

    def test_28khz_transition_band_documented(self):
        # 28 kHz is in the transition band at N=47 (feasibility note).
        # Sanity only; the measured value is printed for the record.
        h = design_halfband_47()
        a28 = atten_db_at(h, 28000.0)
        a24 = atten_db_at(h, 24000.0)                   # ~6.02 dB (-6 dB pt)
        self.assertGreater(a28, a24 + 6.0)
        self.assertGreater(a28, 20.0)
        self.assertLess(a28, 80.0)
        print("\n[info] 28 kHz attenuation (float): %.2f dB "
              "(transition band; 80 dB infeasible at N=47)" % a28)


class TestSignalQuality(unittest.TestCase):
    def test_multitone_sqnr_decim_and_interp(self):
        h = design_halfband_47()
        q = quantize_coeffs(h, FRAC)
        freqs = [37, 101, 211, 449, 997, 1553, 2399, 3571,
                 5003, 7001, 9973, 13001, 16999]         # <=17.5 kHz, coherent
        n = np.arange(96000)
        xf = np.zeros(96000)
        for i, f in enumerate(freqs):
            xf += np.sin(2.0 * np.pi * f * n / FS_HI + 0.7 * i)
        xf *= 0.9 / np.max(np.abs(xf))
        x = np.round(xf * INT24_HI).astype(np.int64)
        # Decimator: fixed vs float on the SAME quantized stimulus.
        y_ref = np.convolve(x.astype(np.float64), h)[:x.size][0::2]
        y_fix = HalfBandDecim2(q, FRAC).process(x).astype(np.float64)
        err = y_fix[64:-64] - y_ref[64:-64]
        sqnr = 10.0 * np.log10(np.sum(y_ref[64:-64] ** 2)
                               / max(np.sum(err ** 2), 1e-30))
        self.assertGreater(sqnr, 80.0)
        # Interpolator: fixed vs float (zero-stuff + 2h prototype).
        u = np.zeros(192000)
        u[0::2] = x.astype(np.float64)
        z_ref = np.convolve(u, 2.0 * h)[:192000]
        z_fix = HalfBandInterp2(q, FRAC).process(x).astype(np.float64)
        errz = z_fix[128:-128] - z_ref[128:-128]
        sqnrz = 10.0 * np.log10(np.sum(z_ref[128:-128] ** 2)
                                / max(np.sum(errz ** 2), 1e-30))
        self.assertGreater(sqnrz, 80.0)
        print("\n[info] multitone SQNR: decim %.1f dB, interp %.1f dB"
              % (sqnr, sqnrz))

    def test_single_tone_thdn(self):
        # 5 kHz coherent tone; LTI coeff error cannot create harmonics,
        # so residual after fundamental removal is rounding artifacts only.
        q = quantize_coeffs(design_halfband_47(), FRAC)
        x = _sine_int24(5000.0, 96000)
        y = HalfBandDecim2(q, FRAC).process(x).astype(np.float64)[48:]
        m = np.arange(y.size)
        th = 2.0 * np.pi * 5000.0 * m / FS_LO           # 5 kHz @48k (47952 = 999*48 exact)
        c = np.mean(y * np.exp(-1j * th))
        tone = 2.0 * (c.real * np.cos(th) - c.imag * np.sin(th))
        res = y - y.mean() - tone
        thdn = 10.0 * np.log10(max(np.sum(res ** 2), 1e-30)
                               / np.sum(tone ** 2))
        self.assertLess(thdn, -100.0)
        print("\n[info] 5 kHz THD+N (fixed decim): %.1f dB" % thdn)

    def test_sine_sweep_20hz_20khz_fixed_vs_float(self):
        h = design_halfband_47()
        q = quantize_coeffs(h, FRAC)
        L = 19200                                       # 0.2 s, 5 Hz bins
        pad = 96                                        # steady-state lead-in (48 @48k)
        worst_pb = 0.0
        for f in np.geomspace(20.0, 20000.0, 25):
            fc = round(f / 5.0) * 5.0                   # coherent @96k & 48k
            x = _sine_int24(fc, L + pad, amp_frac=0.5)
            y_ref = np.convolve(x.astype(np.float64), h)[:x.size][0::2]
            y_fix = HalfBandDecim2(q, FRAC).process(x)
            a_ref = _tone_amp(y_ref[pad // 2:], fc, FS_LO)
            a_fix = _tone_amp(y_fix[pad // 2:], fc, FS_LO)
            err_db = abs(20.0 * np.log10(a_fix / a_ref))
            if fc <= PB_TEST_EDGE_HZ:
                self.assertLessEqual(err_db, 0.01)
                self.assertLessEqual(abs(20.0 * np.log10(a_ref
                                                         / (0.5 * INT24_HI))),
                                     0.01)              # float flat to 17.5k
                worst_pb = max(worst_pb, err_db)
            else:
                # 17.5k..20k is the droop region at N=47; fixed must still
                # track float closely (coeff error, not shape error).
                self.assertLessEqual(err_db, 0.05)
        print("\n[info] sweep worst fixed-vs-float gain error "
              "(<=17.5 kHz): %.5f dB" % worst_pb)


class TestSvEmission(unittest.TestCase):
    def test_icarus_safe_snippet(self):
        q = quantize_coeffs(design_halfband_47(), FRAC)
        sv = emit_sv_coeffs(q, FRAC)
        self.assertIn("function automatic signed [%d:0]" % FRAC, sv)
        self.assertIn("case (k)", sv)
        self.assertIn("endfunction", sv)
        self.assertEqual(sv.count("hb96k_coeff ="), N_TAPS + 1)  # +default
        self.assertIn("%d'sd" % (FRAC + 1), sv)
        self.assertNotIn("localparam logic signed [", sv)  # no unpacked arr
        # Center literal must be exactly 2**(frac-1).
        self.assertIn("23: hb96k_coeff = %d'sd%d;"
                      % (FRAC + 1, 1 << (FRAC - 1)), sv)


if __name__ == "__main__":
    unittest.main(verbosity=2)
