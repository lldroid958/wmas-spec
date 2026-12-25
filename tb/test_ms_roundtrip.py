# path: tb/test_ms_roundtrip.py
"""Task 44 integrator: build and run the M/S lossless round-trip testbench.

Stdlib only. Builds into a temporary directory, enforces timeouts, and
checks exit codes plus the explicit PASS token from the simulation.
Run from repository root:
    python -m unittest discover -s tb -p test_ms_roundtrip.py -v
"""

import os
import shutil
import subprocess
import tempfile
import unittest

# ASSUMPTION: repo root is the parent of tb/ (dispatch layout).
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
# ASSUMPTION: tool names on PATH (Icarus Verilog); no fallbacks.
IVERILOG = "iverilog"
VVP = "vvp"
# ASSUMPTION: timeouts in seconds; sim is <1000 cycles, so these are generous.
COMPILE_TIMEOUT_S = 120
SIM_TIMEOUT_S = 120
PASS_TOKEN = "PASS: tb_ms_roundtrip"

SOURCES = [
    os.path.join(ROOT, "rtl", "ms_forward_25bit.sv"),
    os.path.join(ROOT, "rtl", "ms_inverse_25bit.sv"),
    os.path.join(ROOT, "tb", "tb_ms_roundtrip.sv"),
]


class TestMsRoundtrip(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        for path in SOURCES:
            if not os.path.isfile(path):
                raise unittest.SkipTest("missing required source: %s" % path)
        for tool in (IVERILOG, VVP):
            if shutil.which(tool) is None:
                raise unittest.SkipTest("required tool not on PATH: %s" % tool)

        cls._tmp = tempfile.TemporaryDirectory(prefix="ms_roundtrip_")
        cls.vvp_path = os.path.join(cls._tmp.name, "ms_roundtrip.vvp")

        compile_cmd = [IVERILOG, "-g2012", "-s", "tb_ms_roundtrip",
                       "-o", cls.vvp_path] + SOURCES
        try:
            cls.compile_result = subprocess.run(
                compile_cmd, cwd=ROOT, capture_output=True, text=True,
                timeout=COMPILE_TIMEOUT_S)
        except subprocess.TimeoutExpired:
            cls.compile_result = None
            cls.compile_error = "iverilog timed out after %ds" % COMPILE_TIMEOUT_S
            return
        cls.compile_error = None

        cls.sim_result = None
        cls.sim_error = None
        if cls.compile_result.returncode == 0:
            try:
                cls.sim_result = subprocess.run(
                    [VVP, cls.vvp_path], cwd=ROOT, capture_output=True,
                    text=True, timeout=SIM_TIMEOUT_S)
            except subprocess.TimeoutExpired:
                cls.sim_error = "vvp timed out after %ds" % SIM_TIMEOUT_S

    @classmethod
    def tearDownClass(cls):
        cls._tmp.cleanup()

    def test_01_compile_exit_zero(self):
        if self.compile_result is None:
            self.fail(self.compile_error)
        self.assertEqual(
            self.compile_result.returncode, 0,
            "iverilog failed:\n%s\n%s" % (self.compile_result.stdout,
                                         self.compile_result.stderr))

    def test_02_sim_exit_zero(self):
        if self.compile_result is None or self.compile_result.returncode != 0:
            self.fail("compile did not succeed; see test_01")
        if self.sim_result is None:
            self.fail(self.sim_error or "simulation did not run")
        self.assertEqual(
            self.sim_result.returncode, 0,
            "vvp failed (fatal/watchdog?):\n%s\n%s" % (self.sim_result.stdout,
                                                      self.sim_result.stderr))

    def test_03_explicit_pass_and_coverage(self):
        if self.sim_result is None:
            self.fail(self.sim_error or "simulation did not run")
        out = self.sim_result.stdout
        self.assertIn(PASS_TOKEN, out,
                      "explicit PASS token missing:\n%s" % out)
        self.assertIn("COVERAGE:", out,
                      "coverage summary missing:\n%s" % out)
        self.assertNotIn("FAIL", out, "failure marker in output:\n%s" % out)
        self.assertNotIn("FATAL", out, "fatal marker in output:\n%s" % out)

    def test_04_no_watchdog_or_x_errors(self):
        if self.sim_result is None:
            self.fail(self.sim_error or "simulation did not run")
        combined = self.sim_result.stdout + self.sim_result.stderr
        self.assertNotIn("WATCHDOG", combined,
                         "watchdog fired:\n%s" % combined)


if __name__ == "__main__":
    unittest.main()
