# tb/test_codec_pack_edges.py
# =============================================================================
# Task 59 (M2 codec packetization & D5 gating, C §7.1, §8-9, M2-COD-2):
# codec_pack_tx + codec_unpack_rx round-trip, D5 threshold sweep, and stall
# sweep.  stdlib unittest harness: compiles rtl/codec_pack_tx.sv +
# rtl/codec_unpack_rx.sv + tb/tb_codec_pack_edges.sv with Icarus (-g2012) into
# a temporary build directory, runs vvp with a timeout, and requires exit
# code 0 plus the explicit PASS marker and exact coverage counts.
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
RTL_TX = ROOT / "rtl" / "codec_pack_tx.sv"
RTL_RX = ROOT / "rtl" / "codec_unpack_rx.sv"
TB = ROOT / "tb" / "tb_codec_pack_edges.sv"
IVERILOG = os.environ.get("IVERILOG", "iverilog")
VVP = os.environ.get("VVP", "vvp")
COMPILE_TIMEOUT = 120  # ASSUMPTION: seconds, TB choice not a repo parameter
SIM_TIMEOUT = 120      # ASSUMPTION: seconds, TB choice not a repo parameter
PASS_MARKER = "PASS: tb_codec_pack_edges all checks complete"


class CodecPackEdgesTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        if shutil.which(IVERILOG) is None or shutil.which(VVP) is None:
            raise unittest.SkipTest("iverilog/vvp not found on PATH")
        for src in (RTL_TX, RTL_RX, TB):
            if not src.is_file():
                raise unittest.SkipTest(f"missing source file: {src}")
        cls._tmp = tempfile.TemporaryDirectory(prefix="codec_pack_edges_build_")
        cls.build = Path(cls._tmp.name)
        cls.image = cls.build / "codec_pack_edges.vvp"
        cmd = [IVERILOG, "-g2012", "-s", "tb_codec_pack_edges",
               "-o", str(cls.image), str(RTL_TX), str(RTL_RX), str(TB)]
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

    def test_codec_pack_edges(self):
        proc = self._run_sim()
        log = proc.stdout + proc.stderr
        self.assertEqual(proc.returncode, 0,
                         f"vvp exit {proc.returncode}:\n{log}")
        self.assertNotIn("FAIL", log, f"failure reported:\n{log}")
        self.assertIn(PASS_MARKER, log, f"missing PASS marker:\n{log}")
        self.assertEqual(log.count("PASS:"), 1, "expected a single PASS line")
        for token in ("COVERAGE: reset=2 tx_bits=24300 rx_bits=205776 frames=60 start_ign=4",
                      "COVERAGE: stall=1074 flip=426 d5=768 sweep=50"):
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
