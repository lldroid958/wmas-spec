"""Task 45 — limiter burst recovery harness (stdlib unittest).

Builds rtl/safety_limiter_clip.sv + tb/tb_limiter_recovery.sv with Icarus
(-g2012) into a temporary directory, runs vvp with a timeout, and requires
exit code 0 plus an explicit PASS line. No repository files are modified.
No params/*.yaml are used by this test (fallback_count == 0 by construction).
"""

import os
import shutil
import subprocess
import tempfile
import unittest

# ASSUMPTION: tool names on PATH; repo documents iverilog/vvp usage but no env spec
IVERILOG = os.environ.get("IVERILOG", "iverilog")
VVP = os.environ.get("VVP", "vvp")
# ASSUMPTION: build/run timeouts in seconds; not specified by the repo
BUILD_TIMEOUT = 120
SIM_TIMEOUT = 300

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
RTL = os.path.join(ROOT, "rtl", "safety_limiter_clip.sv")
TB = os.path.join(ROOT, "tb", "tb_limiter_recovery.sv")


class LimiterRecoveryTest(unittest.TestCase):
    def test_burst_recovery(self):
        for path in (RTL, TB):
            self.assertTrue(os.path.isfile(path), "missing source: %s" % path)
        for tool in (IVERILOG, VVP):
            self.assertIsNotNone(shutil.which(tool), "tool not found: %s" % tool)

        with tempfile.TemporaryDirectory(prefix="limiter_recovery_") as build:
            vvp_path = os.path.join(build, "limiter_recovery.vvp")
            compile_cmd = [
                IVERILOG, "-g2012", "-s", "tb_limiter_recovery",
                "-o", vvp_path, RTL, TB,
            ]
            try:
                comp = subprocess.run(
                    compile_cmd, cwd=build, capture_output=True, text=True,
                    timeout=BUILD_TIMEOUT,
                )
            except subprocess.TimeoutExpired:
                self.fail("iverilog timed out after %ds" % BUILD_TIMEOUT)
            self.assertEqual(
                comp.returncode, 0,
                "iverilog failed:\n%s\n%s" % (comp.stdout, comp.stderr),
            )

            try:
                sim = subprocess.run(
                    [VVP, vvp_path], cwd=build, capture_output=True, text=True,
                    timeout=SIM_TIMEOUT,
                )
            except subprocess.TimeoutExpired:
                self.fail("vvp timed out after %ds (watchdog should have fired)"
                          % SIM_TIMEOUT)
            log = sim.stdout + "\n" + sim.stderr
            self.assertEqual(sim.returncode, 0,
                             "vvp exit %d:\n%s" % (sim.returncode, log))
            self.assertNotIn("FATAL", log.upper().replace("FATAL_ERROR", "FATAL"),
                             "fatal reported:\n%s" % log)
            pass_lines = [ln for ln in sim.stdout.splitlines()
                          if ln.startswith("PASS: tb_limiter_recovery")]
            self.assertEqual(len(pass_lines), 1,
                             "expected exactly one explicit PASS line:\n%s" % log)
            # coverage sanity from the PASS line
            fields = dict(
                tok.split("=", 1) for tok in pass_lines[0].split()
                if "=" in tok
            )
            self.assertEqual(int(fields["accepts"]), 67)   # 3*20 + 7
            self.assertEqual(int(fields["outputs"]), 66)   # aborted sample excluded
            self.assertGreaterEqual(int(fields["ii28"]), 38)
            self.assertGreaterEqual(int(fields["aborted"]), 1)


if __name__ == "__main__":
    unittest.main()
