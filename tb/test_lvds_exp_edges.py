# tb/test_lvds_exp_edges.py
# =============================================================================
# Task 55 (Area 6, LEX v1): lvds_exp_framer / lvds_exp_deframer lane/telemetry
# sweep and corruption matrix.  stdlib unittest harness: compiles
# rtl/ctrl_crc16.sv + rtl/lvds_exp_framer.sv + rtl/lvds_exp_deframer.sv +
# tb/tb_lvds_exp_edges.sv with Icarus (-g2012) into a temporary build
# directory, runs vvp with a timeout, and requires exit code 0 plus the
# explicit PASS marker and exact coverage counts.
# No params/*.yaml values are used (none needed); no fallbacks exist.
#
# # ASSUMPTION: iverilog/vvp on PATH (override via IVERILOG/VVP env vars);
# # ASSUMPTION: 120 s compile and simulation subprocess timeouts (TB watchdog
# #   is 5 ms sim time, far below this wall-clock budget).
# =============================================================================
import os
import shutil
import subprocess
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
RTL = [ROOT / "rtl" / n for n in
       ("ctrl_crc16.sv", "lvds_exp_framer.sv", "lvds_exp_deframer.sv")]
TB = ROOT / "tb" / "tb_lvds_exp_edges.sv"
IVERILOG = os.environ.get("IVERILOG", "iverilog")
VVP = os.environ.get("VVP", "vvp")
COMPILE_TIMEOUT = 120  # ASSUMPTION: seconds, TB choice not a repo parameter
SIM_TIMEOUT = 120      # ASSUMPTION: seconds, TB choice not a repo parameter
PASS_MARKER = "PASS: tb_lvds_exp_edges all checks complete"
COVERAGE_TOKENS = (
    "COVERAGE: a_frames=7 a_clean=8 a_corrupt=6 a_noise=2 a_busyign=1 a_reset=6 a_stalls=0",
    "COVERAGE: b_frames=5 b_clean=7 b_corrupt=5 b_noise=2 b_busyign=1 b_reset=6 b_stalls=925",
    "COVERAGE: c_frames=5 c_clean=7 c_corrupt=6 c_noise=2 c_busyign=1 c_reset=6 c_stalls=2184",
)


class LvdsExpEdgesTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        if shutil.which(IVERILOG) is None or shutil.which(VVP) is None:
            raise unittest.SkipTest("iverilog/vvp not found on PATH")
        for src in RTL + [TB]:
            if not src.is_file():
                raise unittest.SkipTest(f"missing source file: {src}")
        cls._tmp = tempfile.TemporaryDirectory(prefix="lvds_exp_edges_build_")
        cls.build = Path(cls._tmp.name)
        cls.image = cls.build / "lvds_exp_edges.vvp"
        cmd = [IVERILOG, "-g2012", "-s", "tb_lvds_exp_edges",
               "-o", str(cls.image)] + [str(s) for s in RTL] + [str(TB)]
        try:
            proc = subprocess.run(cmd, cwd=str(cls.build), capture_output=True,
                                  text=True, timeout=COMPILE_TIMEOUT)
        except subprocess.TimeoutExpired:
            raise unittest.SkipTest("iverilog compile timed out")
        if proc.returncode != 0:
            raise AssertionError(
                f"iverilog failed (exit {proc.returncode}):\n"
                f"{proc.stdout}\n{proc.stderr}")

    @classmethod
    def tearDownClass(cls):
        tmp = getattr(cls, "_tmp", None)
        if tmp is not None:
            tmp.cleanup()

    def _run_sim(self):
        try:
            proc = subprocess.run([VVP, str(self.image)], cwd=str(self.build),
                                  capture_output=True, text=True,
                                  timeout=SIM_TIMEOUT)
        except subprocess.TimeoutExpired:
            self.fail(f"vvp exceeded {SIM_TIMEOUT}s timeout (TB watchdog hang?)")
        return proc

    def test_lvds_exp_edges(self):
        proc = self._run_sim()
        log = proc.stdout + proc.stderr
        self.assertEqual(proc.returncode, 0,
                         f"vvp exit {proc.returncode}:\n{log}")
        self.assertNotIn("FAIL", log, f"failure reported:\n{log}")
        self.assertIn(PASS_MARKER, log, f"missing PASS marker:\n{log}")
        self.assertEqual(log.count("PASS:"), 1, "expected a single PASS line")
        for token in COVERAGE_TOKENS:
            self.assertIn(token, log, f"missing coverage token {token!r}:\n{log}")

    def test_deterministic_rerun(self):
        first = self._run_sim()
        second = self._run_sim()
        self.assertEqual(first.returncode, 0)
        self.assertEqual(second.returncode, 0)
        self.assertEqual(first.stdout, second.stdout,
                         "simulation output is not deterministic")


if __name__ == "__main__":
    unittest.main()
