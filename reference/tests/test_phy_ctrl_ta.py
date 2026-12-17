import os
import sys
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
from wmas_ref import coex_gating as cg
from wmas_ref import phy_ctrl_ta as pc

sys.path.insert(0, os.path.dirname(os.path.dirname(HERE)))
from tools.params import load_params


class PhyCtrlTaTests(unittest.TestCase):
    def test_params_match(self):
        p = load_params()
        self.assertEqual(pc.F_S_HZ, p["f_s"]["value"])
        self.assertEqual(pc.SUPERFRAME_SAMPLES, p["superframe_samples"]["value"])
        self.assertEqual(pc.SYM_SAMPLES, p["sym_samples"]["value"])

        self.assertEqual(pc.UL_PC_TARGET_DBM, p["ul_pc_target_dbm"]["value"])
        self.assertEqual(pc.UL_PC_DEADBAND_DB, p["ul_pc_deadband_db"]["value"])
        self.assertEqual(pc.UL_PC_STEP_DB, p["ul_pc_step_db"]["value"])
        self.assertEqual(pc.UL_PC_RANGE_DB, p["ul_pc_range_db"]["value"])
        self.assertEqual(pc.UL_PC_MIN_ERP_DBM, p["ul_pc_min_erp_dbm"]["value"])
        self.assertEqual(pc.UL_PC_MAX_ERP_DBM, p["ul_erp_dbm"]["value"])
        self.assertEqual(pc.UL_PC_SLEW_DB_PER_S, p["ul_pc_slew_db_per_s"]["value"])
        self.assertEqual(pc.UL_PC_MAX_STEPS_PER_CMD, p["ul_pc_max_steps_per_cmd"]["value"])
        self.assertEqual(pc.UL_PC_CMD_BITS, p["ul_pc_cmd_bits"]["value"])
        self.assertEqual(pc.UL_PC_UPDATE_INTERVAL_FRAMES, p["ul_pc_update_interval_frames"]["value"])

        self.assertEqual(pc.TA_RESOLUTION_SAMPLES, p["ta_resolution_samples"]["value"])
        self.assertAlmostEqual(pc.TA_SAMPLE_NS, p["ta_sample_ns"]["value"], places=6)
        self.assertEqual(pc.TA_MAX_SAMPLES, p["ta_max_samples"]["value"])
        self.assertEqual(pc.TA_MAX_RANGE_M, p["ta_max_range_m"]["value"])
        self.assertEqual(pc.TA_TRACKING_ERROR_SAMPLES, p["ta_tracking_error_samples"]["value"])
        self.assertEqual(pc.TA_UPDATE_INTERVAL_FRAMES, p["ta_update_interval_frames"]["value"])

        self.assertEqual(pc.TDD_PHASE_BITS, p["tdd_phase_bits"]["value"])
        self.assertEqual(pc.TDD_PHASE_STATES, p["tdd_phase_states"]["value"])
        self.assertEqual(pc.TDD_PHASE_DL_SYNC, p["tdd_phase_code_dl_sync"]["value"])
        self.assertEqual(pc.TDD_PHASE_DL_DATA_FIRST, p["tdd_phase_code_dl_data_first"]["value"])
        self.assertEqual(pc.TDD_PHASE_DL_DATA_LAST, p["tdd_phase_code_dl_data_last"]["value"])
        self.assertEqual(pc.TDD_PHASE_GUARD, p["tdd_phase_code_guard"]["value"])
        self.assertEqual(pc.TDD_PHASE_UL_SYNC, p["tdd_phase_code_ul_sync"]["value"])
        self.assertEqual(pc.TDD_PHASE_UL_DATA_FIRST, p["tdd_phase_code_ul_data_first"]["value"])
        self.assertEqual(pc.TDD_PHASE_UL_DATA_LAST, p["tdd_phase_code_ul_data_last"]["value"])

        self.assertEqual(pc.UL_ROTATION_SYMS, p["ul_rotation_syms"]["value"])
        self.assertEqual(pc.FRAME_COUNTER_BITS, p["frame_counter_bits"]["value"])

        # coex windows constants
        self.assertEqual(pc.DL_SYNC_START, p["dl_sync_start_sample"]["value"])
        self.assertEqual(pc.DL_SYNC_END, p["dl_sync_end_sample"]["value"])
        self.assertEqual(pc.DL_DATA_START, p["dl_data_start_sample"]["value"])
        self.assertEqual(pc.DL_DATA_END, p["dl_data_end_sample"]["value"])
        self.assertEqual(pc.GUARD1_START, p["guard1_start_sample"]["value"])
        self.assertEqual(pc.GUARD1_END, p["guard1_end_sample"]["value"])
        self.assertEqual(pc.UL_SYNC_START, p["ul_sync_start_sample"]["value"])
        self.assertEqual(pc.UL_SYNC_END, p["ul_sync_end_sample"]["value"])
        self.assertEqual(pc.UL_DATA_START, p["ul_data_start_sample"]["value"])
        self.assertEqual(pc.UL_DATA_END, p["ul_data_end_sample"]["value"])
        self.assertEqual(pc.GUARD2_START, p["guard2_start_sample"]["value"])
        self.assertEqual(pc.GUARD2_END, p["guard2_end_sample"]["value"])

    def test_power_control_step_clamp_and_slew(self):
        # below target -> increase
        self.assertEqual(pc.ul_power_control_step(-19.0, -70.0), -18.0)
        # above target -> decrease
        self.assertEqual(pc.ul_power_control_step(11.0, -40.0), 10.0)
        # inside deadband -> no change
        self.assertEqual(pc.ul_power_control_step(-19.0, -56.0), -19.0)
        self.assertEqual(pc.ul_power_control_step(11.0, -54.0), 11.0)
        # clamp at both ends
        self.assertEqual(pc.ul_power_control_step(-19.0, -100.0), -18.0)
        self.assertEqual(pc.ul_power_control_step(11.0, 0.0), 10.0)

        p = load_params()
        actual_slew = pc.UL_PC_STEP_DB / (p["superframe_us"]["value"] / 1e6)
        self.assertGreaterEqual(actual_slew, pc.UL_PC_SLEW_DB_PER_S)

    def test_timing_advance_calculation_and_clamp(self):
        self.assertEqual(pc.timing_advance_samples(0.0), 0)
        self.assertEqual(pc.timing_advance_samples(50.0), 3)
        self.assertEqual(pc.timing_advance_samples(100.0), 6)
        self.assertEqual(pc.timing_advance_samples(1000.0), pc.TA_MAX_SAMPLES)
        with self.assertRaises(ValueError):
            pc.timing_advance_samples(-1.0)

    def test_tdd_phase_coverage_and_coex_alignment(self):
        codes = {pc.tdd_phase_code(s) for s in range(pc.SUPERFRAME_SAMPLES)}
        self.assertEqual(codes, set(range(pc.TDD_PHASE_STATES)))

        # both guard intervals share the guard code
        for s in list(range(pc.GUARD1_START, pc.GUARD1_END + 1)) + list(
            range(pc.GUARD2_START, pc.GUARD2_END + 1)
        ):
            self.assertEqual(pc.tdd_phase_code(s), pc.TDD_PHASE_GUARD)

        # beltpack RX [DL Sync..DL Data 8] -> states 0..8
        for s in range(pc.DL_SYNC_START, pc.DL_DATA_END + 1):
            self.assertIn(pc.tdd_phase_code(s), range(pc.TDD_PHASE_DL_SYNC, pc.TDD_PHASE_DL_DATA_LAST + 1))
            self.assertFalse(cg.mesh_tx_enable(s, "baseline", "beltpack"))

        # mic RX [DL Sync only] -> state 0
        for s in range(pc.DL_SYNC_START, pc.DL_SYNC_END + 1):
            self.assertEqual(pc.tdd_phase_code(s), pc.TDD_PHASE_DL_SYNC)
            self.assertFalse(cg.mesh_tx_enable(s, "baseline", "mic"))

        # base RX [UL Sync..UL Data 5] -> states 10..15
        for s in range(pc.UL_SYNC_START, pc.UL_DATA_END + 1):
            self.assertIn(pc.tdd_phase_code(s), range(pc.TDD_PHASE_UL_SYNC, pc.TDD_PHASE_UL_DATA_LAST + 1))
            self.assertFalse(cg.mesh_tx_enable(s, "baseline", "base"))


if __name__ == "__main__":
    unittest.main()
