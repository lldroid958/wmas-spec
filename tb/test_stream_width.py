"""Task 43 (Area 7): cdc_stream DATA_W sweep regression.

Builds rtl/cdc_fifo.sv + rtl/cdc_stream.sv + tb/tb_stream_width.sv with
Icarus Verilog (-g2012) in a temporary directory, runs vvp, and checks the
exit code, the explicit PASS line, per-lane coverage lines, and absence of
fatal/error output. Nothing is written inside the repository.

# ASSUMPTION: tool names "iverilog" and "vvp" are on PATH (repo integrator
#   verification uses the same names).
# ASSUMPTION: 120 s compile / 120 s simulation timeouts are generous for a
#   bench whose internal watchdog bounds runtime to 200 us of sim time.
"""

import os
import re
import shutil
import subprocess
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SOURCES = [
    ROOT / "rtl" / "cdc_fifo.sv",
    ROOT / "rtl" / "cdc_stream.sv",
    ROOT / "tb" / "tb_stream_width.sv",
]
TOP = "tb_stream_width"
COMPILE_TIMEOUT_S = 120  # ASSUMPTION: bench-scale compile budget
SIM_TIMEOUT_S = 120      # ASSUMPTION: bench-scale simulation budget
EXPECTED_WIDTHS = (1, 17, 24, 33)


class TestStreamWidth(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        for tool in ("iverilog", "vvp"):
            if shutil.which(tool) is None:
                raise unittest.SkipTest(f"{tool} not found on PATH")
        for src in SOURCES:
            if not src.is_file():
                raise AssertionError(f"missing required source: {src}")

        cls._tmp = tempfile.TemporaryDirectory(prefix="stream_width_")
        cls.addClassCleanup(cls._tmp.cleanup)
        build = Path(cls._tmp.name)
        vvp = build / "stream_width.vvp"

        compile_cmd = ["iverilog", "-g2012", "-s", TOP, "-o", str(vvp)]
        compile_cmd += [str(s) for s in SOURCES]
        try:
            comp = subprocess.run(
                compile_cmd,
                cwd=str(build),
                capture_output=True,
                text=True,
                timeout=COMPILE_TIMEOUT_S,
            )
        except subprocess.TimeoutExpired:
            raise AssertionError("iverilog compile timed out")
        if comp.returncode != 0:
            raise AssertionError(
                "iverilog failed "
                f"(exit {comp.returncode}):\n{comp.stdout}\n{comp.stderr}"
            )

        try:
            sim = subprocess.run(
                ["vvp", str(vvp)],
                cwd=str(build),
                capture_output=True,
                text=True,
                timeout=SIM_TIMEOUT_S,
            )
        except subprocess.TimeoutExpired:
            raise AssertionError("vvp simulation timed out")
        cls.sim_returncode = sim.returncode
        cls.sim_output = sim.stdout + sim.stderr

    def test_exit_code(self):
        self.assertEqual(
            self.sim_returncode, 0,
            f"vvp exited {self.sim_returncode}:\n{self.sim_output}",
        )

    def test_pass_marker(self):
        self.assertRegex(
            self.sim_output, r"(?m)^PASS: tb_stream_width\b",
            f"no explicit PASS line:\n{self.sim_output}",
        )

    def test_no_fatal_or_error(self):
        self.assertNotRegex(
            self.sim_output, r"(?i)\bfatal\b|\berror\b",
            f"fatal/error in simulation output:\n{self.sim_output}",
        )

    def test_coverage_all_widths(self):
        cov = re.findall(
            r"COV W=(\d+) beats=(\d+) wraps=(\d+) bubbles=(\d+) stalls=(\d+)",
            self.sim_output,
        )
        widths = sorted(int(c[0]) for c in cov)
        self.assertEqual(
            widths, sorted(EXPECTED_WIDTHS),
            f"coverage lines missing/extra widths: {cov}",
        )
        for w, beats, wraps, bubbles, _stalls in cov:
            w, beats, wraps, bubbles = int(w), int(beats), int(wraps), int(bubbles)
            self.assertGreaterEqual(beats, 2 + 2 * w, f"W={w}: too few beats")
            self.assertGreaterEqual(wraps, 6, f"W={w}: insufficient wraps")
            self.assertGreater(bubbles, 0, f"W={w}: no source bubbles")


if __name__ == "__main__":
    unittest.main()
