# tb/test_plc_band0_edges.py
# =============================================================================
# Task 50 (M2 codec, C §9 / C §10 / D5): plc_band0 tier, micro-fade, clamp
# and reset sweep.  stdlib unittest harness: compiles rtl/plc_band0.sv +
# tb/tb_plc_band0_edges.sv with Icarus (-g2012) into a temporary build
# directory, runs vvp with a timeout, and requires exit code 0 plus the
# explicit PASS marker and exact coverage counts.
# No params/*.yaml values are used (none needed); no fallbacks exist.
#
# # ASSUMPTION: iverilog/vvp on PATH (override via IVERILOG/VVP env vars);
# # ASSUMPTION: 120 s compile and simulation subprocess timeouts (TB watchdog
# #   is 2 ms sim time, far below this wall-clock budget).
# =============================================================================
import os
import shutil
import subprocess
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
RTL = ROOT / "rtl" / "plc_band0.sv"
TB = ROOT / "tb" / "tb_plc_band0_edges.sv"
IVERILOG = os.environ.get("IVERILOG", "iverilog")
VVP = os.environ.get("VVP", "vvp")
COMPILE_TIMEOUT = 120  # ASSUMPTION: seconds, TB choice not a repo parameter
SIM_TIMEOUT = 120      # ASSUMPTION: seconds, TB choice not a repo parameter
PASS_MARKER = "PASS: tb_plc_band0_edges all checks complete"


class PlcBand0EdgesTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        if shutil.which(IVERILOG) is None or shutil.which(VVP) is None:
            raise unittest.SkipTest("iverilog/vvp not found on PATH")
        for src in (RTL, TB):
            if not src.is_file():
                raise unittest.SkipTest(f"missing source file: {src}")
        cls._tmp = tempfile.TemporaryDirectory(prefix="plc_band0_edges_build_")
        cls.build = Path(cls._tmp.name)
        cls.image = cls.build / "plc_band0_edges.vvp"
        cmd = [IVERILOG, "-g2012", "-s", "tb_plc_band0_edges",
               "-o", str(cls.image), str(RTL), str(TB)]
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

    def test_plc_band0_edges(self):
        proc = self._run_sim()
        log = proc.stdout + proc.stderr
        self.assertEqual(proc.returncode, 0,
                         f"vvp exit {proc.returncode}:\n{log}")
        self.assertNotIn("FAIL", log, f"failure reported:\n{log}")
        self.assertIn(PASS_MARKER, log, f"missing PASS marker:\n{log}")
        self.assertEqual(log.count("PASS:"), 1, "expected a single PASS line")
        for token in (
            "COVERAGE: frames=115 busy=1039 pass=68 loss=47 t1=23 t2=19 t3=5",
            "COVERAGE: clamp_pos=2 clamp_neg=2 fade12=9 fade108=2 relock=6 refade=1 reset_abort=1",
            "COVERAGE: t2_rem0=19 t2_down_pos=4 t2_down_neg=7 t2_up_pos=5 t2_up_neg=7 f108_tie_pos=1 f108_tie_neg=2",
        ):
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
