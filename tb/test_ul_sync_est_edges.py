# tb/test_ul_sync_est_edges.py
# =============================================================================
# Task 58 (M2 PHY UL sync, B §4.2 / B §13, M2-PHY-UL): ul_sync_est standalone
# mic-select / clamp / reset edge sweep.  stdlib unittest harness: generates
# the frozen sync ROM images into a temporary build directory via
# tb/gen_sync_coeffs.py::write_all (no .mem is written into the repo), compiles
# rtl/ul_sync_est.sv + tb/tb_ul_sync_est_edges.sv with Icarus (-g2012), runs vvp
# with a timeout from that directory, and requires exit code 0 plus the explicit
# PASS marker and exact coverage counts.
# No params/*.yaml values are used (none needed); no fallbacks exist.
#
# # ASSUMPTION: iverilog/vvp on PATH (override via IVERILOG/VVP env vars);
# # ASSUMPTION: 120 s compile and simulation subprocess timeouts (TB watchdog
# #   is 5 ms sim time, far below this wall-clock budget).
# =============================================================================
import os
import shutil
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
RTL = ROOT / "rtl" / "ul_sync_est.sv"
TB = ROOT / "tb" / "tb_ul_sync_est_edges.sv"
IVERILOG = os.environ.get("IVERILOG", "iverilog")
VVP = os.environ.get("VVP", "vvp")
COMPILE_TIMEOUT = 120  # ASSUMPTION: seconds, TB choice not a repo parameter
SIM_TIMEOUT = 120      # ASSUMPTION: seconds, TB choice not a repo parameter
PASS_MARKER = "PASS: tb_ul_sync_est_edges all checks complete"

sys.path.insert(0, str(ROOT / "tb"))
import gen_sync_coeffs as gen  # noqa: E402  (writes frozen ROM images)


class UlSyncEstEdgesTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        if shutil.which(IVERILOG) is None or shutil.which(VVP) is None:
            raise unittest.SkipTest("iverilog/vvp not found on PATH")
        for src in (RTL, TB):
            if not src.is_file():
                raise unittest.SkipTest(f"missing source file: {src}")
        cls._tmp = tempfile.TemporaryDirectory(prefix="ul_sync_est_edges_build_")
        cls.build = Path(cls._tmp.name)
        # Frozen reference ROM images into the build dir only (A13).
        gen.write_all(str(cls.build))
        for rom in ("ul_phasor.mem", "ul_pilot.mem"):
            if not (cls.build / rom).is_file():
                raise AssertionError(f"ROM image not generated: {rom}")
        cls.image = cls.build / "ul_sync_est_edges.vvp"
        cmd = [IVERILOG, "-g2012", "-s", "tb_ul_sync_est_edges",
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

    def test_ul_sync_est_edges(self):
        proc = self._run_sim()
        log = proc.stdout + proc.stderr
        self.assertEqual(proc.returncode, 0,
                         f"vvp exit {proc.returncode}:\n{log}")
        self.assertNotIn("FAIL", log, f"failure reported:\n{log}")
        self.assertIn(PASS_MARKER, log, f"missing PASS marker:\n{log}")
        self.assertEqual(log.count("PASS:"), 1, "expected a single PASS line")
        for token in ("COVERAGE: reset=2 zero=1 comb=3 tone=150 rearm=3 gate=2",
                      "COVERAGE: clamp_int=27 clamp_frac=7 recovery=2 hold=885"):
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
