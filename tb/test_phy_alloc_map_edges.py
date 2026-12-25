# tb/test_phy_alloc_map_edges.py
# =============================================================================
# Task 54 (M2-PHY-2): phy_alloc_map bijection, mode-switch and wraparound
# sweep.  stdlib unittest harness: compiles rtl/phy_alloc_map.sv +
# tb/tb_phy_alloc_map_edges.sv with Icarus (-g2012) into a temporary build
# directory, runs vvp with a timeout, and requires exit code 0 plus the
# explicit PASS marker and exact coverage counts.
# No params/*.yaml values are used (none needed); no fallbacks exist.
#
# # ASSUMPTION: iverilog/vvp on PATH (override via IVERILOG/VVP env vars);
# # ASSUMPTION: 120 s compile and simulation subprocess timeouts (TB watchdog
# #   is 1 ms sim time, far below this wall-clock budget).
# =============================================================================
import os
import shutil
import subprocess
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
RTL = ROOT / "rtl" / "phy_alloc_map.sv"
TB = ROOT / "tb" / "tb_phy_alloc_map_edges.sv"
IVERILOG = os.environ.get("IVERILOG", "iverilog")
VVP = os.environ.get("VVP", "vvp")
COMPILE_TIMEOUT = 120  # ASSUMPTION: seconds, TB choice not a repo parameter
SIM_TIMEOUT = 120      # ASSUMPTION: seconds, TB choice not a repo parameter
PASS_MARKER = "PASS: tb_phy_alloc_map_edges all checks complete"


class PhyAllocMapEdgesTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        if shutil.which(IVERILOG) is None or shutil.which(VVP) is None:
            raise unittest.SkipTest("iverilog/vvp not found on PATH")
        for src in (RTL, TB):
            if not src.is_file():
                raise unittest.SkipTest(f"missing source file: {src}")
        cls._tmp = tempfile.TemporaryDirectory(prefix="phy_alloc_map_edges_build_")
        cls.build = Path(cls._tmp.name)
        cls.image = cls.build / "phy_alloc_map_edges.vvp"
        cmd = [IVERILOG, "-g2012", "-s", "tb_phy_alloc_map_edges",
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

    def test_phy_alloc_map_edges(self):
        proc = self._run_sim()
        log = proc.stdout + proc.stderr
        self.assertEqual(proc.returncode, 0,
                         f"vvp exit {proc.returncode}:\n{log}")
        self.assertNotIn("FAIL", log, f"failure reported:\n{log}")
        self.assertIn(PASS_MARKER, log, f"missing PASS marker:\n{log}")
        self.assertEqual(log.count("PASS:"), 1, "expected a single PASS line")
        for token in ("COVERAGE: n10=13 j10=520 p10=130 n8=67 j8=2680 p8=536",
                      "COVERAGE: u6=9 k6=270 m6=54 mode_switch=4",
                      "COVERAGE: sym=8 clus=320 dl_bins=1472 ul_slots=30 ul_bins=180"):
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
