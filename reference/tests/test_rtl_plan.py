"""Unit tests for tools/rtl_plan.py (stdlib only)."""

from __future__ import annotations

import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT / "tools") not in sys.path:
    sys.path.insert(0, str(ROOT / "tools"))

import rtl_plan  # noqa: E402


class TestRtlPlan(unittest.TestCase):
    def test_discovers_all_tb_targets(self) -> None:
        targets = rtl_plan.discover_targets(ROOT)
        names = [t["target"] for t in targets]
        expected = sorted(p.stem for p in (ROOT / "tb").glob("*.mk"))
        self.assertGreaterEqual(len(names), 12)
        self.assertEqual(names, expected)
        for item in targets:
            self.assertEqual(len(item["hash"]), 16)
            self.assertEqual(item["cache_key"], f"rtl-{item['target']}-{item['hash']}")

    def test_hashes_are_deterministic_and_stress_sensitive(self) -> None:
        t1 = rtl_plan.discover_targets(ROOT, stress="500")
        t2 = rtl_plan.discover_targets(ROOT, stress="500")
        t3 = rtl_plan.discover_targets(ROOT, stress="50")
        self.assertEqual(t1, t2)
        self.assertNotEqual(t1[0]["hash"], t3[0]["hash"])

    def test_parse_mk_resolves_rtl_and_tb_sources(self) -> None:
        deps = rtl_plan.parse_mk_dependencies(ROOT / "tb" / "phy_sync.mk", ROOT)
        rels = {p.relative_to(ROOT).as_posix() for p in deps}
        self.assertIn("rtl/dl_sync_corr.sv", rels)
        self.assertIn("rtl/ul_sync_est.sv", rels)
        self.assertIn("tb/tb_phy_sync_top.sv", rels)
        self.assertIn("tb/test_phy_sync_rtl.py", rels)
        self.assertIn("tb/gen_sync_coeffs.py", rels)

    def test_scoped_dependencies_isolate_unrelated_modules(self) -> None:
        adpcm_rels = {
            p.relative_to(ROOT).as_posix()
            for p in rtl_plan.target_dependencies(ROOT / "tb" / "adpcm.mk", ROOT)
        }
        self.assertIn("reference/wmas_ref/adpcm.py", adpcm_rels)
        self.assertIn("reference/wmas_ref/tpdf_prng.py", adpcm_rels)
        self.assertNotIn("tb/Makefile", adpcm_rels)
        self.assertNotIn("reference/wmas_ref/zc_sync.py", adpcm_rels)
        self.assertNotIn("reference/vectors/band0_bfp_boundaries.json", adpcm_rels)

        band0_rels = {
            p.relative_to(ROOT).as_posix()
            for p in rtl_plan.target_dependencies(ROOT / "tb" / "band0_enc.mk", ROOT)
        }
        self.assertIn("reference/vectors/band0_bfp_boundaries.json", band0_rels)
        self.assertIn("reference/vectors/band0_bfp_tpdf_vectors.json", band0_rels)
        self.assertNotIn("reference/wmas_ref/adpcm.py", band0_rels)

        pack_rels = {
            p.relative_to(ROOT).as_posix()
            for p in rtl_plan.target_dependencies(ROOT / "tb" / "codec_pack.mk", ROOT)
        }
        self.assertIn("reference/wmas_ref/codec_pack.py", pack_rels)
        self.assertIn("reference/wmas_ref/codec_decode.py", pack_rels)

        phy_timing_rels = {
            p.relative_to(ROOT).as_posix()
            for p in rtl_plan.target_dependencies(ROOT / "tb" / "phy_timing.mk", ROOT)
        }
        self.assertIn("tools/params.py", phy_timing_rels)
        self.assertIn("params/phy_ctrl_ta.yaml", phy_timing_rels)

        phy_sync_rels = {
            p.relative_to(ROOT).as_posix()
            for p in rtl_plan.target_dependencies(ROOT / "tb" / "phy_sync.mk", ROOT)
        }
        self.assertIn("reference/wmas_ref/zc_sync.py", phy_sync_rels)

    def test_crlf_normalization(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            (root / "tb").mkdir()
            mk = root / "tb" / "demo.mk"
            mk.write_bytes(b"TOPLEVEL := demo\n")
            h_lf = rtl_plan.compute_target_hash("demo", mk, root, shared_deps=[])
            mk.write_bytes(b"TOPLEVEL := demo\r\n")
            h_crlf = rtl_plan.compute_target_hash("demo", mk, root, shared_deps=[])
            self.assertEqual(h_lf, h_crlf)

    def test_path_filters_for_docs_only_pr(self) -> None:
        plan = rtl_plan.build_plan(
            ROOT,
            event_name="pull_request",
            changed_files=["eco/BACKLOG.adoc", "reports/WMAS-NOTE-96K-BRIDGE.adoc"],
        )
        self.assertFalse(plan["run_rtl"])
        self.assertFalse(plan["run_pdf"])

    def test_path_filters_for_rtl_and_spec_prs(self) -> None:
        rtl_only = rtl_plan.build_plan(
            ROOT,
            event_name="pull_request",
            changed_files=["rtl/plc_band0.sv"],
        )
        self.assertTrue(rtl_only["run_rtl"])
        self.assertFalse(rtl_only["run_pdf"])

        spec_only = rtl_plan.build_plan(
            ROOT,
            event_name="pull_request",
            changed_files=["spec/sections/a-system.adoc"],
        )
        self.assertFalse(spec_only["run_rtl"])
        self.assertTrue(spec_only["run_pdf"])

    def test_force_all_and_main_push_override(self) -> None:
        forced = rtl_plan.build_plan(
            ROOT,
            event_name="pull_request",
            force_all=True,
            changed_files=["README.md"],
        )
        self.assertTrue(forced["run_rtl"])
        self.assertTrue(forced["run_pdf"])

        main_push = rtl_plan.build_plan(
            ROOT,
            event_name="push",
            changed_files=["README.md"],
        )
        self.assertTrue(main_push["run_rtl"])
        self.assertTrue(main_push["run_pdf"])


if __name__ == "__main__":
    unittest.main()
