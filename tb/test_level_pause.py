# tb/test_level_pause.py
"""Task 42 (Area 7): stopped destination clock test for rtl/cdc_level.sv.

Stdlib-only unittest driver: compiles tb/tb_level_pause.sv together with
rtl/cdc_level.sv using Icarus Verilog (-g2012) into a temporary build
directory, runs vvp with a timeout, and checks exit status plus the explicit
PASS marker and coverage output. Read-only with respect to the repository:
all build artifacts live in a TemporaryDirectory that is removed on teardown.

No params/*.yaml files are loaded by this test (none are needed), so there
are no fallbacks (fallback_count == 0 by construction).
"""

import shutil
import subprocess
import tempfile
import unittest
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
RTL_SRC = REPO_ROOT / "rtl" / "cdc_level.sv"
TB_SRC = REPO_ROOT / "tb" / "tb_level_pause.sv"

# ASSUMPTION: tool names on PATH; the integrator environment provides Icarus.
IVERILOG = "iverilog"
VVP = "vvp"
# ASSUMPTION: timeouts (seconds) are TB harness choices, not repo values.
COMPILE_TIMEOUT_S = 120
SIM_TIMEOUT_S = 120
# ASSUMPTION: PASS marker text matches tb_level_pause.sv's final $display.
PASS_MARKER = "PASS: tb_level_pause"


class TestLevelPause(unittest.TestCase):
    """Build once per class in a temporary directory; assert on the results."""

    @classmethod
    def setUpClass(cls):
        cls._tmp = tempfile.TemporaryDirectory(prefix="tb_level_pause_")
        cls.build_dir = Path(cls._tmp.name)
        cls.vvp_path = cls.build_dir / "level_pause.vvp"

        for src in (RTL_SRC, TB_SRC):
            if not src.is_file():
                raise unittest.SkipTest(f"required source missing: {src}")
        if shutil.which(IVERILOG) is None or shutil.which(VVP) is None:
            raise unittest.SkipTest("iverilog/vvp not found on PATH")

        compile_cmd = [
            IVERILOG, "-g2012", "-s", "tb_level_pause",
            "-o", str(cls.vvp_path), str(RTL_SRC), str(TB_SRC),
        ]
        try:
            cls.compile_proc = subprocess.run(
                compile_cmd, cwd=str(REPO_ROOT),
                capture_output=True, text=True,
                timeout=COMPILE_TIMEOUT_S,
            )
        except subprocess.TimeoutExpired:
            raise AssertionError("iverilog compile timed out")

        cls.sim_proc = None
        if cls.compile_proc.returncode == 0:
            try:
                cls.sim_proc = subprocess.run(
                    [VVP, str(cls.vvp_path)], cwd=str(cls.build_dir),
                    capture_output=True, text=True,
                    timeout=SIM_TIMEOUT_S,
                )
            except subprocess.TimeoutExpired:
                raise AssertionError("vvp simulation timed out (watchdog or hang)")

    @classmethod
    def tearDownClass(cls):
        cls._tmp.cleanup()

    def test_compile_clean(self):
        self.assertEqual(
            self.compile_proc.returncode, 0,
            msg=f"iverilog failed:\n{self.compile_proc.stderr}",
        )
        self.assertNotIn(
            "error", self.compile_proc.stderr.lower(),
            msg=f"compile stderr reports errors:\n{self.compile_proc.stderr}",
        )

    def test_sim_exit_zero(self):
        self.assertIsNotNone(self.sim_proc, "simulation did not run")
        self.assertEqual(
            self.sim_proc.returncode, 0,
            msg=f"vvp exit {self.sim_proc.returncode}\n"
                f"stdout:\n{self.sim_proc.stdout}\n"
                f"stderr:\n{self.sim_proc.stderr}",
        )
        combined = (self.sim_proc.stdout + self.sim_proc.stderr).lower()
        self.assertNotIn("fatal", combined,
                         msg="simulation reported a $fatal")

    def test_explicit_pass_marker(self):
        self.assertIsNotNone(self.sim_proc, "simulation did not run")
        self.assertIn(PASS_MARKER, self.sim_proc.stdout,
                      msg=f"PASS marker missing:\n{self.sim_proc.stdout}")

    def test_coverage_reported(self):
        self.assertIsNotNone(self.sim_proc, "simulation did not run")
        out = self.sim_proc.stdout
        self.assertIn("tb_level_pause coverage:", out)
        for stages in (2, 3, 5):
            self.assertIn(f"tb_level_pause S={stages}:", out,
                          msg=f"coverage line for STAGES={stages} missing")


if __name__ == "__main__":
    unittest.main()
