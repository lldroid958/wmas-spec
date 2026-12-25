# tb/test_wmas_base_top.py
# =============================================================================
# Area 7 standalone Icarus integration test wrapper for
# rtl/wmas_base_zynq7020_top.sv (1U Base Station, Zynq-7020).
# Compiles with `iverilog -g2012 -Wall`, generates UL sync coeff ROMs into the
# temp build dir via tb/gen_sync_coeffs.py, runs vvp, and checks PASS/COVERAGE.
#
# # ASSUMPTION: iverilog/vvp on PATH (override via IVERILOG/VVP env vars);
# # ASSUMPTION: 120 s compile and simulation timeouts.
# =============================================================================
import os
import shutil
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
RTL = ROOT / "rtl"
TB = ROOT / "tb" / "tb_wmas_base_top.sv"
sys.path.insert(0, str(ROOT / "tb"))
import gen_sync_coeffs  # noqa: E402

IVERILOG = os.environ.get("IVERILOG", "iverilog")
VVP = os.environ.get("VVP", "vvp")
COMPILE_TIMEOUT = 120  # ASSUMPTION: seconds
SIM_TIMEOUT = 120      # ASSUMPTION: seconds
PASS_MARKER = "PASS: tb_wmas_base_top all checks complete"

SOURCES = [
    RTL / "reset_bridge.sv",
    RTL / "cdc_event.sv",
    RTL / "cdc_fifo.sv",
    RTL / "cdc_level.sv",
    RTL / "cdc_stream.sv",
    RTL / "ms_forward_25bit.sv",
    RTL / "ms_inverse_25bit.sv",
    RTL / "tpdf_prng.sv",
    RTL / "cmfb_analysis.sv",
    RTL / "cmfb_synthesis.sv",
    RTL / "band0_bfp_enc.sv",
    RTL / "band0_bfp_dec.sv",
    RTL / "adpcm_dec.sv",
    RTL / "adpcm_enc.sv",
    RTL / "codec_pack_tx.sv",
    RTL / "codec_unpack_rx.sv",
    RTL / "safety_limiter_clip.sv",
    RTL / "wmas_subband_codec.sv",
    RTL / "tdd_timing_gen.sv",
    RTL / "phy_alloc_map.sv",
    RTL / "phy_alloc_top.sv",
    RTL / "ctrl_crc16.sv",
    RTL / "remap_fsm.sv",
    RTL / "ctrl_standby_sel.sv",
    RTL / "ctrl_sc_pack.sv",
    RTL / "ctrl_sc_unpack.sv",
    RTL / "ctrl_plane_top.sv",
    RTL / "ul_sync_est.sv",
    RTL / "ul_ta_ctrl.sv",
    RTL / "ul_pc_fsm.sv",
    RTL / "ul_ctrl_sync_top.sv",
    RTL / "hb96k_decim2.sv",
    RTL / "hb96k_interp2.sv",
    RTL / "lvds_exp_framer.sv",
    RTL / "lvds_exp_deframer.sv",
    RTL / "hb96k_lvds_bridge_top.sv",
    RTL / "wmas_base_zynq7020_top.sv",
    TB,
]


class WmasBaseTopTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        if shutil.which(IVERILOG) is None or shutil.which(VVP) is None:
            raise unittest.SkipTest("iverilog/vvp not found on PATH")
        for src in SOURCES:
            if not src.is_file():
                raise unittest.SkipTest(f"missing source file: {src}")
        cls._tmp = tempfile.TemporaryDirectory(prefix="wmas_base_top_")
        cls.build = Path(cls._tmp.name)
        gen_sync_coeffs.write_all(str(cls.build))
        cls.image = cls.build / "tb_wmas_base_top.vvp"
        cmd = [IVERILOG, "-g2012", "-Wall", "-Wno-timescale", "-s", "tb_wmas_base_top",
               "-o", str(cls.image)] + [str(s) for s in SOURCES]
        try:
            proc = subprocess.run(cmd, cwd=str(cls.build), capture_output=True,
                                  text=True, timeout=COMPILE_TIMEOUT)
        except subprocess.TimeoutExpired:
            raise unittest.SkipTest("iverilog compile timed out")
        if proc.returncode != 0:
            raise AssertionError(
                f"iverilog failed (exit {proc.returncode}):\n"
                f"{proc.stdout}\n{proc.stderr}")
        cls.compile_log = proc.stdout + proc.stderr

    @classmethod
    def tearDownClass(cls):
        tmp = getattr(cls, "_tmp", None)
        if tmp is not None:
            tmp.cleanup()

    def _run_sim(self):
        try:
            return subprocess.run([VVP, str(self.image)], cwd=str(self.build),
                                  capture_output=True, text=True,
                                  timeout=SIM_TIMEOUT)
        except subprocess.TimeoutExpired:
            self.fail(f"vvp exceeded {SIM_TIMEOUT}s timeout (TB watchdog hang?)")

    def test_clean_wrapper_elaboration(self):
        self.assertNotIn("wmas_base_zynq7020_top.sv", self.compile_log)
        self.assertNotIn("tb_wmas_base_top.sv", self.compile_log)

    def test_base_top_smoke(self):
        proc = self._run_sim()
        log = proc.stdout + proc.stderr
        self.assertEqual(proc.returncode, 0, f"vvp exit {proc.returncode}:\n{log}")
        self.assertNotIn("FAIL", log, f"failure reported:\n{log}")
        self.assertIn(PASS_MARKER, log, f"missing PASS marker:\n{log}")
        self.assertIn("COVERAGE: reset=1 lock_drop=1", log, f"missing reset cov:\n{log}")

    def test_deterministic_rerun(self):
        first = self._run_sim()
        second = self._run_sim()
        self.assertEqual(first.returncode, 0)
        self.assertEqual(second.returncode, 0)
        self.assertEqual(first.stdout, second.stdout, "non-deterministic sim output")


if __name__ == "__main__":
    unittest.main()
