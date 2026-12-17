import os
import sys
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
from wmas_ref import ctrl_plane as cp
from wmas_ref.codec_decode import crc_bits

sys.path.insert(0, os.path.dirname(os.path.dirname(HERE)))
from tools.params import load_params


class CtrlPlaneParamsTests(unittest.TestCase):
    def test_params_match(self):
        p = load_params()
        self.assertEqual(cp.CTRL_EPOCH_BITS, p["ctrl_epoch_bits"]["value"])
        self.assertEqual(cp.CTRL_NEXT_EPOCH_BITS, p["ctrl_next_epoch_bits"]["value"])
        self.assertEqual(cp.CTRL_ACTIVATION_DELTA_BITS, p["ctrl_activation_delta_bits"]["value"])
        self.assertEqual(cp.CTRL_MAP_ID_BITS, p["ctrl_map_id_bits"]["value"])
        self.assertEqual(cp.CTRL_CRC_BITS, p["ctrl_crc_bits"]["value"])
        self.assertEqual(cp.CTRL_RESERVED_BITS, p["ctrl_reserved_bits"]["value"])
        self.assertEqual(cp.CTRL_PAYLOAD_BITS, p["ctrl_payload_bits"]["value"])
        self.assertEqual(cp.CTRL_HEADER_BITS, p["ctrl_header_bits"]["value"])
        self.assertEqual(cp.CTRL_CRC_COVER_BITS, p["ctrl_crc_cover_bits"]["value"])
        self.assertEqual(float(p["ctrl_rate_r12"]["value"]), 0.5)
        self.assertEqual(cp.CTRL_CRC_POLY, p["ctrl_crc_poly"]["value"])
        self.assertEqual(cp.CTRL_CRC_INIT, p["ctrl_crc_init"]["value"])
        self.assertEqual(cp.CTRL_CRC_XOROUT, p["ctrl_crc_xorout"]["value"])
        self.assertEqual(cp.CTRL_CRC_REFIN, p["ctrl_crc_refin"]["value"])
        self.assertEqual(cp.CTRL_CRC_REFOUT, p["ctrl_crc_refout"]["value"])
        self.assertEqual(cp.CTRL_CRC_CHECK, p["ctrl_crc_check"]["value"])
        self.assertEqual(cp.REMAP_EMA_LAMBDA, p["remap_ema_lambda"]["value"])
        self.assertEqual(cp.REMAP_SWAP_OFFSET_DB, p["remap_swap_offset_db"]["value"])
        self.assertEqual(cp.REMAP_RETURN_OFFSET_DB, p["remap_return_offset_db"]["value"])
        self.assertEqual(cp.REMAP_DWELL_FRAMES, p["remap_dwell_frames"]["value"])
        self.assertEqual(cp.REMAP_DWELL_MS, p["remap_dwell_ms"]["value"])
        self.assertEqual(cp.REMAP_COOLDOWN_FRAMES, p["remap_cooldown_frames"]["value"])
        self.assertEqual(cp.REMAP_COOLDOWN_MS, p["remap_cooldown_ms"]["value"])
        self.assertEqual(cp.REMAP_STANDBY_MIN_SEP_MHZ, p["remap_standby_min_sep_mhz"]["value"])
        self.assertEqual(cp.IFMAP_BINS, p["ifmap_bins"]["value"])
        self.assertEqual(cp.IFMAP_BIN_WIDTH_MHZ, p["ifmap_bin_width_mhz"]["value"])
        self.assertEqual(cp.CTRL_DEFAULT_MAP_ID, p["ctrl_default_map_id"]["value"])
        self.assertEqual(cp.D7_MESH_PRELOAD_LEAD_FRAMES, p["d7_mesh_preload_lead_frames"]["value"])
        # shared PHY / bit-budget mirrors
        self.assertEqual(cp.TAIL_BITS, p["tail_bits"]["value"])
        self.assertEqual(cp.CONTROL_SC, p["control_sc"]["value"])
        self.assertEqual(cp.N_SYM_DL_DATA, p["n_sym_dl_data"]["value"])
        self.assertEqual(cp.BITS_PER_SYM_QPSK, p["bits_per_sym_qpsk"]["value"])
        self.assertEqual(cp.FRAMES_PER_S, p["frames_per_s"]["value"])
        self.assertEqual(cp.FRAME_COUNTER_BITS, p["frame_counter_bits"]["value"])

    def test_payload_capacity_derivation(self):
        p = load_params()
        info_bits = cp.CONTROL_SC * cp.N_SYM_DL_DATA * cp.BITS_PER_SYM_QPSK * float(p["ctrl_rate_r12"]["value"])
        self.assertEqual(int(info_bits), cp.CTRL_PAYLOAD_BITS)
        self.assertEqual(
            cp.CTRL_HEADER_BITS + cp.CTRL_CRC_BITS + cp.CTRL_RESERVED_BITS + cp.TAIL_BITS,
            cp.CTRL_PAYLOAD_BITS,
        )
        self.assertEqual(cp.CTRL_HEADER_BITS + cp.CTRL_RESERVED_BITS, cp.CTRL_CRC_COVER_BITS)


class DlControlScTests(unittest.TestCase):
    def test_pack_layout_and_roundtrip(self):
        cases = [
            (0, 0, 0, 0, 0),
            (1, 2, 3, 4, 0),
            (15, 15, 4095, 15, (1 << 34) - 1),
            (5, 6, 100, 0, 0),
        ]
        for e, ne, ad, mi, res in cases:
            bits = cp.pack_dl_control(e, ne, ad, mi, res)
            self.assertEqual(len(bits), cp.CTRL_PAYLOAD_BITS)
            u = cp.unpack_dl_control(bits)
            self.assertEqual(u["epoch"], e)
            self.assertEqual(u["next_epoch"], ne)
            self.assertEqual(u["activation_delta"], ad)
            self.assertEqual(u["map_id"], mi)
            self.assertEqual(u["reserved"], res)
            self.assertEqual(u["tail"], 0)
            self.assertTrue(u["crc_ok"])
        # reserved defaults to zero
        self.assertEqual(cp.unpack_dl_control(cp.pack_dl_control(1, 2, 3, 4))["reserved"], 0)

    def test_field_offsets_msb_first(self):
        bits = cp.pack_dl_control(0b1010, 0b0101, 0x123, 0b1100, 0)
        self.assertEqual(bits[0:4], [1, 0, 1, 0])
        self.assertEqual(bits[4:8], [0, 1, 0, 1])
        self.assertEqual(bits[8:20], cp._int_to_bits(0x123, 12))
        self.assertEqual(bits[20:24], [1, 1, 0, 0])
        self.assertEqual(bits[74:80], [0] * 6)

    def test_crc16_ccitt_false_check_value(self):
        bits = []
        for ch in b"123456789":
            for i in range(7, -1, -1):
                bits.append((ch >> i) & 1)
        got = crc_bits(bits, 16, cp.CTRL_CRC_POLY, cp.CTRL_CRC_INIT, cp.CTRL_CRC_XOROUT)
        self.assertEqual(got, cp.CTRL_CRC_CHECK)
        self.assertEqual(cp.CTRL_CRC_CHECK, 0x29B1)

    def test_single_bit_error_detection(self):
        base = cp.pack_dl_control(3, 4, 500, 7, 0x123456789 & ((1 << 34) - 1))
        self.assertTrue(cp.unpack_dl_control(base)["crc_ok"])
        # Every covered bit and every CRC-field bit (positions 0..73) must fail CRC.
        for i in range(74):
            bad = base[:]
            bad[i] ^= 1
            self.assertFalse(cp.unpack_dl_control(bad)["crc_ok"], f"bit {i}")
        # Tail bits (74..79) are excluded from coverage, so CRC still passes.
        for i in range(74, 80):
            bad = base[:]
            bad[i] ^= 1
            self.assertTrue(cp.unpack_dl_control(bad)["crc_ok"], f"tail bit {i}")

    def test_range_and_length_validation(self):
        with self.assertRaises(ValueError):
            cp.pack_dl_control(16, 0, 0, 0)
        with self.assertRaises(ValueError):
            cp.pack_dl_control(0, 0, 4096, 0)
        with self.assertRaises(ValueError):
            cp.pack_dl_control(0, 0, 0, 16)
        with self.assertRaises(ValueError):
            cp.pack_dl_control(0, 0, 0, 0, 1 << 34)
        with self.assertRaises(ValueError):
            cp.unpack_dl_control([0] * 79)
        with self.assertRaises(ValueError):
            cp.unpack_dl_control([0] * 81)

    def test_default_map_id(self):
        self.assertEqual(cp.CTRL_DEFAULT_MAP_ID, 0)
        bits = cp.pack_dl_control(0, 0, 0, cp.CTRL_DEFAULT_MAP_ID)
        self.assertTrue(cp.unpack_dl_control(bits)["crc_ok"])


class RemapStateMachineTests(unittest.TestCase):
    def test_ema_formula_exact(self):
        sm = cp.RemapStateMachine(42.4)
        prev = sm.snr_ema
        sm.update(10.0)
        self.assertAlmostEqual(sm.snr_ema, 0.98 * prev + 0.02 * 10.0, places=12)

    def test_swap_dwell_return_cooldown_boundaries(self):
        p = load_params()
        ref = p["dl_snr_nominal_db"]["value"]  # 42.4 dB
        sm = cp.RemapStateMachine(ref)
        self.assertAlmostEqual(sm.t_swap_db, ref - 3.0)
        self.assertAlmostEqual(sm.t_return_db, ref + 1.0)
        # Phase 1: degrade to 0 dB -> EMA crosses T_swap at the 4th update.
        states = [sm.update(0.0) for _ in range(4)]
        self.assertEqual(states, ["primary", "primary", "primary", "standby"])
        self.assertEqual(sm.swaps, 1)
        # Phase 2: recover to 60 dB; dwell forces return at exactly 100 standby frames.
        for _ in range(99):
            self.assertEqual(sm.update(60.0), "standby")
        self.assertEqual(sm.update(60.0), "primary")  # 100th standby frame
        self.assertEqual(sm.returns, 1)
        self.assertEqual(sm.standby_frames, 100)
        # Phase 3: cooldown inhibits swap for 100 frames even at 0 dB.
        for _ in range(100):
            self.assertEqual(sm.update(0.0), "primary")
        self.assertEqual(sm.update(0.0), "standby")  # swap allowed after cooldown
        self.assertEqual(sm.swaps, 2)

    def test_no_return_before_dwell_even_if_snr_high(self):
        sm = cp.RemapStateMachine(42.4)
        for _ in range(4):
            sm.update(0.0)
        self.assertEqual(sm.state, "standby")
        for _ in range(50):
            sm.update(60.0)
        self.assertGreaterEqual(sm.snr_ema, sm.t_return_db)
        self.assertEqual(sm.state, "standby")

    def test_no_return_if_snr_never_recovers(self):
        sm = cp.RemapStateMachine(42.4)
        for _ in range(4):
            sm.update(0.0)
        for _ in range(300):
            sm.update(42.0)  # converges to 42 dB < T_return (43.4 dB)
        self.assertEqual(sm.state, "standby")

    def test_no_swap_within_hysteresis(self):
        sm = cp.RemapStateMachine(42.4)
        for _ in range(300):
            sm.update(40.0)  # converges to 40 dB > T_swap (39.4 dB)
        self.assertEqual(sm.state, "primary")
        self.assertEqual(sm.swaps, 0)


class StandbySlotTests(unittest.TestCase):
    def test_exact_16mhz_boundary_passes(self):
        self.assertEqual(cp.select_standby_slot(650.0, [666.0]), 666.0)

    def test_below_16mhz_rejected(self):
        with self.assertRaises(ValueError):
            cp.select_standby_slot(650.0, [665.9])

    def test_first_eligible_in_rank_order(self):
        self.assertEqual(cp.select_standby_slot(650.0, [655.0, 670.0, 666.0]), 670.0)

    def test_negative_direction(self):
        self.assertEqual(cp.select_standby_slot(650.0, [634.0]), 634.0)

    def test_no_candidate_raises(self):
        with self.assertRaises(ValueError):
            cp.select_standby_slot(650.0, [651.0, 660.0])

    def test_min_sep_matches_params(self):
        p = load_params()
        self.assertEqual(cp.REMAP_STANDBY_MIN_SEP_MHZ, p["remap_standby_min_sep_mhz"]["value"])


if __name__ == "__main__":
    unittest.main()
