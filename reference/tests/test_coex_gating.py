import os, sys, unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
from wmas_ref import coex_gating as cg

sys.path.insert(0, os.path.dirname(os.path.dirname(HERE)))
from tools.params import load_params


class CoexGatingTests(unittest.TestCase):
    def test_windows_match_params(self):
        p = load_params()
        self.assertEqual(cg.SUPERFRAME_SAMPLES, p["superframe_samples"]["value"])
        self.assertEqual(cg.SETUP_MARGIN_SAMPLES, p["coex_setup_samples"]["value"])
        self.assertEqual(
            cg.UHF_RX_WINDOWS[("beltpack", "baseline")],
            (p["dl_sync_start_sample"]["value"], p["dl_data_end_sample"]["value"]),
        )
        self.assertEqual(
            cg.UHF_RX_WINDOWS[("mic", "baseline")],
            (p["dl_sync_start_sample"]["value"], p["dl_sync_end_sample"]["value"]),
        )
        self.assertEqual(
            cg.UHF_RX_WINDOWS[("base", "baseline")],
            (p["ul_sync_start_sample"]["value"], p["ul_data_end_sample"]["value"]),
        )

    def test_tx_blanked_during_uhf_rx_with_2_sample_setup(self):
        for device in ("beltpack", "mic", "base"):
            for mode in ("baseline", "extended_rx"):
                margin = cg.SETUP_MARGIN_SAMPLES
                for phase in range(cg.SUPERFRAME_SAMPLES):
                    if cg.is_uhf_rx_active(phase, mode, device):
                        self.assertFalse(cg.mesh_tx_enable(phase, mode, device))
                        for k in range(1, margin + 1):
                            pre = (phase - k) % cg.SUPERFRAME_SAMPLES
                            self.assertFalse(cg.mesh_tx_enable(pre, mode, device))

    def test_boundary_vectors_and_duty_cycles(self):
        for phase, mode, device, expected in cg.boundary_vectors():
            self.assertEqual(cg.mesh_tx_enable(phase, mode, device), expected, (phase, mode, device))
        # Check exact TX-allowed sample counts (4800 - rx_samples - 2 setup samples)
        p = load_params()
        bp_tx = sum(cg.mesh_tx_enable(s, "baseline", "beltpack") for s in range(cg.SUPERFRAME_SAMPLES))
        mic_tx = sum(cg.mesh_tx_enable(s, "baseline", "mic") for s in range(cg.SUPERFRAME_SAMPLES))
        base_tx = sum(cg.mesh_tx_enable(s, "baseline", "base") for s in range(cg.SUPERFRAME_SAMPLES))
        self.assertEqual(bp_tx, 4800 - p["coex_beltpack_rx_samples"]["value"] - 2)
        self.assertEqual(mic_tx, 4800 - p["coex_mic_rx_samples"]["value"] - 2)
        self.assertEqual(base_tx, 4800 - p["coex_base_rx_samples"]["value"] - 2)


if __name__ == "__main__":
    unittest.main()
