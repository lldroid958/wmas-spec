import json
import os
import sys
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
REF_DIR = os.path.dirname(HERE)
sys.path.insert(0, REF_DIR)
sys.path.insert(0, os.path.dirname(REF_DIR))

from tools.params import load_params  # noqa: E402
from wmas_ref import (  # noqa: E402
    adpcm,
    band0_bfp,
    cmfb,
    codec_decode,
    coex_gating,
    ctrl_plane,
    phy_alloc,
    phy_ctrl_ta,
    tpdf_prng,
    zc_sync,
)


class VerifGatesTests(unittest.TestCase):
    def test_verif_gates_match_params_and_vectors(self):
        p = load_params()
        self.assertEqual(p["m2_encode_max_us"]["value"], int(round(p["enc_fast"]["value"] * 1000)))
        self.assertEqual(p["m2_decode_max_us"]["value"], int(round(p["dec_fast"]["value"] * 1000)))
        self.assertEqual(p["m1_sweep_frames"]["value"], p["adpcm_sync_reset_frames"]["value"])
        self.assertGreater(p["m3_desense_max_db"]["value"], 0.0)
        self.assertGreater(p["m5_hop_delivery_pct"]["value"], 99.0)

        vec_dir = os.path.join(REF_DIR, "vectors")
        with open(os.path.join(vec_dir, "band0_bfp_boundaries.json"), encoding="utf-8") as fh:
            b_doc = json.load(fh)
        with open(os.path.join(vec_dir, "band0_bfp_tpdf_vectors.json"), encoding="utf-8") as fh:
            t_doc = json.load(fh)
        self.assertEqual(len(b_doc["vectors"]), p["m1_band0_boundary_vectors"]["value"])
        self.assertEqual(len(t_doc["vectors"]), p["m1_band0_tpdf_vectors"]["value"])

    def test_all_reference_modules_importable(self):
        modules = (
            adpcm,
            band0_bfp,
            cmfb,
            codec_decode,
            coex_gating,
            ctrl_plane,
            phy_alloc,
            phy_ctrl_ta,
            tpdf_prng,
            zc_sync,
        )
        self.assertEqual(len(modules), 10)


if __name__ == "__main__":
    unittest.main()
