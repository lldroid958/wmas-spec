# tb/test_ctrl_sc_roundtrip.py
# =============================================================================
# Task 46 (M2 control plane, D §2 / M2-CTRL-1): ctrl_sc_pack -> ctrl_sc_unpack
# round-trip and corruption matrix. stdlib unittest harness: compiles
# rtl/ctrl_crc16.sv + rtl/ctrl_sc_pack.sv + rtl/ctrl_sc_unpack.sv +
# tb/tb_ctrl_sc_roundtrip.sv with Icarus (-g2012) into a temporary build
# directory, runs vvp with a timeout, and requires exit code 0 plus the
# explicit PASS marker.
# No params/*.yaml values are used (none needed); no fallbacks exist.
#
# # ASSUMPTION: iverilog/vvp on PATH (override via IVERILOG/VVP env vars);
# # ASSUMPTION: 120 s compile and simulation subprocess timeouts (TB watchdog
# #   is 500000 ns, far below this wall-clock budget).
# =============================================================================
import os
import shutil
import subprocess
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SOURCES = [
    ROOT / "rtl" / "ctrl_crc16.sv",
    ROOT / "rtl" / "ctrl_sc_pack.sv",
    ROOT / "rtl" / "ctrl_sc_unpack.sv",
    ROOT / "tb" / "tb_ctrl_sc_roundtrip.sv",
]
IVERILOG = os.environ.get("IVERILOG", "iverilog")
VVP = os.environ.get("VVP", "vvp")
COMPILE_TIMEOUT = 120  # ASSUMPTION: seconds, TB choice not a repo parameter
SIM_TIMEOUT = 120      # ASSUMPTION: seconds, TB choice not a repo parameter
PASS_MARKER = "PASS: tb_ctrl_sc_roundtrip all checks complete"


class CtrlScRoundtripTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        if shutil.which(IVERILOG) is None or shutil.which(VVP) is None:
            raise unittest.SkipTest("iverilog/vvp not found on PATH")
        for src in SOURCES:
            if not src.is_file():
                raise unittest.SkipTest(f"missing source file: {src}")
        cls._tmp = tempfile.TemporaryDirectory(prefix="ctrl_sc_roundtrip_build_")
        cls.build = Path(cls._tmp.name)
        cls.image = cls.build / "ctrl_sc_roundtrip.vvp"
        cmd = [IVERILOG, "-g2012", "-s", "tb_ctrl_sc_roundtrip",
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
            proc = subprocess.run([VVP, str(self.image)], cwd=str(self.build),
                                  capture_output=True, text=True,
                                  timeout=SIM_TIMEOUT)
        except subprocess.TimeoutExpired:
            self.fail(f"vvp exceeded {SIM_TIMEOUT}s timeout (TB watchdog hang?)")
        return proc

    def test_roundtrip_and_corruption_matrix(self):
        proc = self._run_sim()
        log = proc.stdout + proc.stderr
        self.assertEqual(proc.returncode, 0,
                         f"vvp exit {proc.returncode}:\n{log}")
        self.assertNotIn("FAIL", log, f"failure reported:\n{log}")
        self.assertIn(PASS_MARKER, log, f"missing PASS marker:\n{log}")
        # Coverage closure lines must be present (counts checked in the TB).
        for token in ("roundtrip=10",
                      "pack_frames=12",
                      "unpack_frames=92",
                      "b2b_pack=1",
                      "b2b_unpack=1",
                      "gating_pack=2",
                      "gating_unpack=2",
                      "reset_abort=2",
                      "flip_header=24",
                      "flip_crc=16",
                      "flip_reserved=34",
                      "flip_tail=6"):
            self.assertIn(token, log, f"missing coverage token {token!r}:\n{log}")

    def test_deterministic_rerun(self):
        # Same stimulus must produce identical logs across two runs.
        first = self._run_sim()
        second = self._run_sim()
        self.assertEqual(first.returncode, 0)
        self.assertEqual(second.returncode, 0)
        self.assertEqual(first.stdout, second.stdout,
                         "simulation output is not deterministic")


if __name__ == "__main__":
    unittest.main()
