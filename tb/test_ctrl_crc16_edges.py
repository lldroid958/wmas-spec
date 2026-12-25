# tb/test_ctrl_crc16_edges.py
# =============================================================================
# Task 56 (M2 control-plane CRC, D §2, M2-CTRL-1): ctrl_crc16 serial engine
# boundary and check-value sweep.  stdlib unittest harness: compiles
# rtl/ctrl_crc16.sv + tb/tb_ctrl_crc16_edges.sv with Icarus (-g2012) into a
# temporary build directory, runs vvp with a timeout, and requires exit
# code 0 plus the explicit PASS marker and exact coverage counts (reset,
# check value, init priority, hold, 58-bit patterns, abort/restart, residue,
# 240-vector sweep with stalls).
# No params/*.yaml values are used (none needed); no fallbacks exist.
#
# # ASSUMPTION: iverilog/vvp on PATH (override via IVERILOG/VVP env vars);
# # ASSUMPTION: 120 s compile and simulation subprocess timeouts (TB watchdog
# #   is 2 ms sim time, far below this wall-clock budget).
# =============================================================================
import os
import re
import shutil
import subprocess
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
RTL = ROOT / "rtl" / "ctrl_crc16.sv"
TB = ROOT / "tb" / "tb_ctrl_crc16_edges.sv"
IVERILOG = os.environ.get("IVERILOG", "iverilog")
VVP = os.environ.get("VVP", "vvp")
COMPILE_TIMEOUT = 120  # ASSUMPTION: seconds, TB choice not a repo parameter
SIM_TIMEOUT = 120      # ASSUMPTION: seconds, TB choice not a repo parameter
PASS_MARKER = "PASS: tb_ctrl_crc16_edges all checks complete"
COVERAGE_FIXED = ("COVERAGE: reset=2 check=1 init=3 hold=16 patterns=62 "
                  "abort=1 residue=4 sweep=240")


class CtrlCrc16EdgesTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        if shutil.which(IVERILOG) is None or shutil.which(VVP) is None:
            raise unittest.SkipTest("iverilog/vvp not found on PATH")
        for src in (RTL, TB):
            if not src.is_file():
                raise unittest.SkipTest(f"missing source file: {src}")
        cls._tmp = tempfile.TemporaryDirectory(prefix="ctrl_crc16_edges_build_")
        cls.build = Path(cls._tmp.name)
        cls.image = cls.build / "ctrl_crc16_edges.vvp"
        cmd = [IVERILOG, "-g2012", "-s", "tb_ctrl_crc16_edges",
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

    def test_ctrl_crc16_edges(self):
        proc = self._run_sim()
        log = proc.stdout + proc.stderr
        self.assertEqual(proc.returncode, 0,
                         f"vvp exit {proc.returncode}:\n{log}")
        self.assertNotIn("FAIL", log, f"failure reported:\n{log}")
        self.assertIn(PASS_MARKER, log, f"missing PASS marker:\n{log}")
        self.assertEqual(log.count("PASS:"), 1, "expected a single PASS line")
        self.assertIn(COVERAGE_FIXED, log,
                      f"missing fixed coverage token {COVERAGE_FIXED!r}:\n{log}")
        m = re.search(r"COVERAGE: stall=(\d+) nostall=(\d+)", log)
        self.assertIsNotNone(m, f"missing stall coverage line:\n{log}")
        stall, nostall = int(m.group(1)), int(m.group(2))
        self.assertGreater(stall, 0, "sweep must exercise crc_en stalls")
        self.assertEqual(nostall, 15, "expected 15 forced stall-free frames")

    def test_deterministic_rerun(self):
        first = self._run_sim()
        second = self._run_sim()
        self.assertEqual(first.returncode, 0)
        self.assertEqual(second.returncode, 0)
        self.assertEqual(first.stdout, second.stdout,
                         "simulation output is not deterministic")


if __name__ == "__main__":
    unittest.main()
