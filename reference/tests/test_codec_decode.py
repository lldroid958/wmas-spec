import os
import sys
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
from wmas_ref import codec_decode as cd  # noqa: E402

sys.path.insert(0, os.path.dirname(os.path.dirname(HERE)))
from tools.params import load_params  # noqa: E402


class CodecDecodeTests(unittest.TestCase):
    def test_params_match(self):
        p = load_params()
        self.assertEqual(cd.HDR_CRC_BITS, p["hdr_crc_bits"]["value"])
        self.assertEqual(cd.HDR_CRC_POLY, p["crc_hdr_poly"]["value"])
        self.assertEqual(cd.HDR_CRC_INIT, p["crc_hdr_init"]["value"])
        self.assertEqual(cd.HDR_CRC_XOROUT, p["crc_hdr_xorout"]["value"])
        self.assertEqual(cd.HDR_CRC_REFIN, p["crc_hdr_refin"]["value"])
        self.assertEqual(cd.BAND0_CRC_BITS, p["band0_crc_bits"]["value"])
        self.assertEqual(cd.BAND0_CRC_POLY, p["crc_band0_poly"]["value"])
        self.assertEqual(cd.BAND0_CRC_INIT, p["crc_band0_init"]["value"])
        self.assertEqual(cd.BAND0_CRC_XOROUT, p["crc_band0_xorout"]["value"])
        self.assertEqual(cd.BAND0_CRC_REFIN, p["crc_band0_refin"]["value"])
        self.assertEqual(cd.BAND0_CRC_PAYLOAD_BITS, p["crc_band0_payload_bits"]["value"])
        self.assertEqual(cd.BAND0_CRC_MID_BITS, p["crc_band0_mid_bits"]["value"])
        self.assertEqual(cd.BAND0_CRC_SIDE_BITS, p["crc_band0_side_bits"]["value"])
        self.assertEqual(cd.BAND4_CRC_BITS, p["band_crc_bits"]["value"])
        self.assertEqual(cd.BAND4_CRC_POLY, p["crc_band4_poly"]["value"])
        self.assertEqual(cd.BAND4_CRC_INIT, p["crc_band4_init"]["value"])
        self.assertEqual(cd.BAND4_CRC_XOROUT, p["crc_band4_xorout"]["value"])
        self.assertEqual(cd.BAND4_CRC_REFIN, p["crc_band4_refin"]["value"])
        self.assertEqual(cd.UL_CRC_BITS, p["ul_crc_bits"]["value"])
        self.assertEqual(cd.UL_CRC_POLY, p["crc_ul_poly"]["value"])
        self.assertEqual(cd.UL_CRC_INIT, p["crc_ul_init"]["value"])
        self.assertEqual(cd.UL_CRC_XOROUT, p["crc_ul_xorout"]["value"])
        self.assertEqual(cd.UL_CRC_REFIN, p["crc_ul_refin"]["value"])
        self.assertEqual(cd.PLC_TIER1_MAX_FRAMES, p["plc_tier1_max_frames"]["value"])
        self.assertEqual(cd.PLC_TIER2_MAX_FRAMES, p["plc_tier2_max_frames"]["value"])
        self.assertEqual(cd.PLC_FRAME_SAMPLES, p["cmfb_frame_samples_subband"]["value"])
        self.assertEqual(cd.PLC_SAMPLE_RATE_HZ, int(p["adpcm_subband_rate_khz"]["value"] * 1000))
        self.assertEqual(cd.MICROFADE_MIN_MS, p["microfade_min_ms"]["value"])
        self.assertEqual(cd.MICROFADE_MAX_MS, p["microfade_max_ms"]["value"])
        self.assertEqual(cd.LIMITER_THRESHOLD_DBFS, p["limiter_threshold_dbfs"]["value"])
        self.assertEqual(cd.LIMITER_THRESHOLD_LSB, p["limiter_threshold_lsb"]["value"])
        self.assertEqual(cd.LIMITER_ATTACK_MS, p["limiter_attack_ms"]["value"])
        self.assertEqual(cd.LIMITER_RELEASE_MS, p["limiter_release_ms"]["value"])
        self.assertEqual(cd.CLIP_CEILING_LSB, p["clip_ceiling_lsb"]["value"])
        self.assertEqual(cd.LBRR_ENABLED, p["lbrr_enabled"]["value"])
        self.assertEqual(
            cd.D5_THRESHOLDS,
            (
                p["d5_q1_threshold"]["value"],
                p["d5_q2_threshold"]["value"],
                p["d5_q3_threshold"]["value"],
            ),
        )

    def test_crc_single_bit_errors(self):
        cases = [
            (cd.HDR_CRC_BITS, cd.HDR_CRC_POLY, cd.HDR_CRC_INIT, cd.HDR_CRC_XOROUT),
            (cd.BAND0_CRC_BITS, cd.BAND0_CRC_POLY, cd.BAND0_CRC_INIT, cd.BAND0_CRC_XOROUT),
            (cd.BAND4_CRC_BITS, cd.BAND4_CRC_POLY, cd.BAND4_CRC_INIT, cd.BAND4_CRC_XOROUT),
            (cd.UL_CRC_BITS, cd.UL_CRC_POLY, cd.UL_CRC_INIT, cd.UL_CRC_XOROUT),
        ]
        bits = [0, 1, 1, 0, 1, 0, 0, 1, 1, 1, 0, 1, 0, 0, 1, 1,
                0, 0, 1, 0, 1, 1, 0, 1, 1, 0, 0, 1, 0, 1, 1, 0]
        for width, poly, init, xorout in cases:
            crc = cd.crc_bits(bits, width, poly, init, xorout)
            for i in range(len(bits)):
                flipped = list(bits)
                flipped[i] ^= 1
                self.assertNotEqual(
                    cd.crc_bits(flipped, width, poly, init, xorout),
                    crc,
                    msg=f"CRC-{width} missed single-bit error at bit {i}",
                )

    def test_d5_gate_truth_table(self):
        g = cd.partial_decode_gate
        self.assertEqual(g(False, (1.0, 1.0, 1.0)), (False, [False, False, False]))
        self.assertEqual(g(True, (0.90, 0.80, 0.60)), (True, [True, True, True]))
        self.assertEqual(g(True, (0.89, 0.80, 0.60)), (True, [False, True, True]))
        self.assertEqual(g(True, (0.90, 0.79, 0.60)), (True, [True, False, True]))
        self.assertEqual(g(True, (0.90, 0.80, 0.59)), (True, [True, True, False]))
        self.assertEqual(
            g(True, (1.0, 1.0, 1.0), header_crc_ok=False),
            (False, [False, False, False]),
        )

    def test_plc_tiers_and_relock(self):
        sm = cd.PlcStateMachine()
        for _ in range(2):
            sm.update(True, [1.0] * cd.PLC_FRAME_SAMPLES)
        self.assertEqual(sm.lost_frames, 0)

        sm.update(False)
        self.assertEqual((sm.lost_frames, sm.tier), (1, 1))
        sm.update(False)
        self.assertEqual((sm.lost_frames, sm.tier), (2, 1))
        sm.update(False)
        self.assertEqual((sm.lost_frames, sm.tier), (3, 2))
        for _ in range(7):
            sm.update(False)
        self.assertEqual((sm.lost_frames, sm.tier), (10, 2))
        out = sm.update(False)
        self.assertEqual((sm.lost_frames, sm.tier), (11, 3))
        self.assertEqual(out, [0.0] * cd.PLC_FRAME_SAMPLES)

        out = sm.update(True, [2.0] * cd.PLC_FRAME_SAMPLES)
        self.assertEqual(sm.lost_frames, 0)
        self.assertEqual(len(out), cd.PLC_FRAME_SAMPLES)

    def test_hard_clipper_zero_overshoot(self):
        ceiling = cd.CLIP_CEILING_LSB
        samples = [10.0 * ceiling, -10.0 * ceiling, ceiling, -ceiling, 0.0]
        out = cd.safety_limiter_clip(samples)
        for y in out:
            self.assertLessEqual(abs(y), ceiling + 1e-9)
        self.assertGreaterEqual(out[0], ceiling - 1e-9)


if __name__ == "__main__":
    unittest.main()
