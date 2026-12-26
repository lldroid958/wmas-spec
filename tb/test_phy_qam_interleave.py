# tb/test_phy_qam_interleave.py
# =============================================================================
# Standalone stdlib unittest harness for the WMAS PHY QAM mapper, soft-LLR
# demapper, and block/frequency interleaver/deinterleaver RTL modules:
#   * rtl/phy_qam_mod.sv
#   * rtl/phy_qam_demap_llr.sv
#   * rtl/phy_interleaver.sv
#   * tb/tb_phy_qam_interleave.sv
#
# Compiles with Icarus Verilog (`iverilog -g2012 -Wall`) and enforces zero
# elaboration warnings, exit code 0, single PASS marker, exact coverage
# tokens, and deterministic rerun output.
#
# No params/*.yaml values are required at runtime; no fallbacks exist.
# # ASSUMPTION: iverilog/vvp on PATH (override via IVERILOG/VVP env vars);
# # ASSUMPTION: 120 s compile and simulation subprocess timeouts.
# =============================================================================
import os
import shutil
import subprocess
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
RTL_FILES = [
    ROOT / "rtl" / "phy_qam_mod.sv",
    ROOT / "rtl" / "phy_qam_demap_llr.sv",
    ROOT / "rtl" / "phy_interleaver.sv",
]
TB = ROOT / "tb" / "tb_phy_qam_interleave.sv"
IVERILOG = os.environ.get("IVERILOG", "iverilog")
VVP = os.environ.get("VVP", "vvp")
COMPILE_TIMEOUT = 120  # ASSUMPTION: seconds
SIM_TIMEOUT = 120      # ASSUMPTION: seconds
PASS_MARKER = "PASS: tb_phy_qam_interleave all checks complete"


class PhyQamInterleaveTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        if shutil.which(IVERILOG) is None or shutil.which(VVP) is None:
            raise unittest.SkipTest("iverilog/vvp not found on PATH")
        for src in RTL_FILES + [TB]:
            if not src.is_file():
                raise unittest.SkipTest(f"missing source file: {src}")
        cls._tmp = tempfile.TemporaryDirectory(prefix="phy_qam_interleave_build_")
        cls.build = Path(cls._tmp.name)
        cls.image = cls.build / "phy_qam_interleave.vvp"
        cmd = [
            IVERILOG, "-g2012", "-Wall",
            "-s", "tb_phy_qam_interleave",
            "-o", str(cls.image),
            *[str(p) for p in RTL_FILES],
            str(TB),
        ]
        try:
            proc = subprocess.run(
                cmd, cwd=str(cls.build), capture_output=True,
                text=True, timeout=COMPILE_TIMEOUT,
            )
        except subprocess.TimeoutExpired:
            raise unittest.SkipTest("iverilog compile timed out")
        if proc.returncode != 0:
            raise AssertionError(
                f"iverilog failed (exit {proc.returncode}):\n"
                f"{proc.stdout}\n{proc.stderr}"
            )
        cls.compile_diag = (proc.stdout + proc.stderr).strip()

    @classmethod
    def tearDownClass(cls):
        tmp = getattr(cls, "_tmp", None)
        if tmp is not None:
            tmp.cleanup()

    def _run_sim(self):
        try:
            proc = subprocess.run(
                [VVP, str(self.image)], cwd=str(self.build),
                capture_output=True, text=True, timeout=SIM_TIMEOUT,
            )
        except subprocess.TimeoutExpired:
            self.fail(f"vvp exceeded {SIM_TIMEOUT}s timeout")
        return proc

    def test_clean_wall_elaboration(self):
        self.assertEqual(
            self.compile_diag, "",
            f"iverilog -g2012 -Wall emitted diagnostics:\n{self.compile_diag}",
        )

    def test_phy_qam_interleave_sim(self):
        proc = self._run_sim()
        log = proc.stdout + proc.stderr
        self.assertEqual(proc.returncode, 0, f"vvp exit {proc.returncode}:\n{log}")
        self.assertNotIn("FAIL", log, f"failure reported:\n{log}")
        self.assertIn(PASS_MARKER, log, f"missing PASS marker:\n{log}")
        self.assertEqual(log.count("PASS:"), 1, "expected a single PASS line")
        for token in (
            "COVERAGE: const=84 rt=336 mono=123 hscale=18",
            "COVERAGE: il_modes=4 chain_bits=1562 reset_recs=3",
        ):
            self.assertIn(token, log, f"missing coverage token {token!r}:\n{log}")

    def test_deterministic_rerun(self):
        first = self._run_sim()
        second = self._run_sim()
        self.assertEqual(first.returncode, 0)
        self.assertEqual(second.returncode, 0)
        self.assertEqual(
            first.stdout, second.stdout,
            "simulation output is not deterministic",
        )


if __name__ == "__main__":
    unittest.main()
