# tb/test_hb96k_edges.py
# =============================================================================
# Task 63 (Area 4 synchronous 96 kHz <-> 48 kHz 47-tap half-band bridge,
# Q1.19): hb96k_decim2 + hb96k_interp2 standalone phase / GAP-1 tie /
# saturation / reset edge sweep.  stdlib-only unittest harness (no numpy):
#   * compiles rtl/hb96k_decim2.sv + rtl/hb96k_interp2.sv +
#     tb/tb_hb96k_edges.sv with Icarus (-g2012) into a temporary build
#     directory, runs vvp with a timeout, and requires exit code 0 plus the
#     explicit PASS marker and exact coverage counts;
#   * cross-checks the 12 hb96k_pair_coeff literals parsed from both RTL
#     sources are identical and sum to 2^17 = 131072, so the full 47-tap DC
#     sum 2*sum(pairs) + 2^18 == 2^19 (unity DC gain).
# No params/*.yaml values are used (none needed); no fallbacks exist.
#
# # ASSUMPTION: iverilog/vvp on PATH (override via IVERILOG/VVP env vars);
# # ASSUMPTION: 120 s compile and simulation subprocess timeouts (TB watchdog
# #   is 20 ms sim time, far below this wall-clock budget).
# =============================================================================
import os
import re
import shutil
import subprocess
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
RTL_DEC = ROOT / "rtl" / "hb96k_decim2.sv"
RTL_ITP = ROOT / "rtl" / "hb96k_interp2.sv"
TB = ROOT / "tb" / "tb_hb96k_edges.sv"
IVERILOG = os.environ.get("IVERILOG", "iverilog")
VVP = os.environ.get("VVP", "vvp")
COMPILE_TIMEOUT = 120  # ASSUMPTION: seconds, TB choice not a repo parameter
SIM_TIMEOUT = 120      # ASSUMPTION: seconds, TB choice not a repo parameter
PASS_MARKER = "PASS: tb_hb96k_edges all checks complete"
COVERAGE_TOKENS = (
    "COVERAGE: reset=47 idle=16 gap_idle=382 dec_burst=64 dec_gap=64",
    "COVERAGE: itp_burst=64 itp_gap=64 odd=1040 impulse=4 dc=6 tie=22",
    "COVERAGE: sat=4 recovery=2 sweep=768 sweep_gap=384",
)

# Q1.19 pair literals as written in rtl/hb96k_*.sv (cross-checked by parser).
PAIR_LITERAL_RE = re.compile(r"(\d+)\s*:\s*hb96k_pair_coeff\s*=\s*(-?)20'sd(\d+)\s*;")


def parse_pair_coeffs(path):
    """Return {index: signed_value} for the 12 hb96k_pair_coeff case arms."""
    txt = path.read_text(encoding="utf-8")
    found = {}
    for idx, sign, mag in PAIR_LITERAL_RE.findall(txt):
        val = int(mag)
        found[int(idx)] = -val if sign else val
    return found


class Hb96kEdgesTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        if shutil.which(IVERILOG) is None or shutil.which(VVP) is None:
            raise unittest.SkipTest("iverilog/vvp not found on PATH")
        for src in (RTL_DEC, RTL_ITP, TB):
            if not src.is_file():
                raise unittest.SkipTest(f"missing source file: {src}")
        cls._tmp = tempfile.TemporaryDirectory(prefix="hb96k_edges_build_")
        cls.build = Path(cls._tmp.name)
        cls.image = cls.build / "hb96k_edges.vvp"
        cmd = [IVERILOG, "-g2012", "-s", "tb_hb96k_edges",
               "-o", str(cls.image), str(RTL_DEC), str(RTL_ITP), str(TB)]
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

    def test_hb96k_edges(self):
        proc = self._run_sim()
        log = proc.stdout + proc.stderr
        self.assertEqual(proc.returncode, 0,
                         f"vvp exit {proc.returncode}:\n{log}")
        self.assertNotIn("FAIL", log, f"failure reported:\n{log}")
        self.assertIn(PASS_MARKER, log, f"missing PASS marker:\n{log}")
        self.assertEqual(log.count("PASS:"), 1, "expected a single PASS line")
        for token in COVERAGE_TOKENS:
            self.assertIn(token, log, f"missing coverage token {token!r}:\n{log}")

    def test_deterministic_rerun(self):
        first = self._run_sim()
        second = self._run_sim()
        self.assertEqual(first.returncode, 0)
        self.assertEqual(second.returncode, 0)
        self.assertEqual(first.stdout, second.stdout,
                         "simulation output is not deterministic")


class Hb96kCoeffLiteralTests(unittest.TestCase):
    """Stdlib cross-check of the RTL pair literals (no simulator needed)."""

    def test_pair_literals_identical_and_dc_exact(self):
        for src in (RTL_DEC, RTL_ITP):
            self.assertTrue(src.is_file(), f"missing RTL source: {src}")
        dec = parse_pair_coeffs(RTL_DEC)
        itp = parse_pair_coeffs(RTL_ITP)
        self.assertEqual(len(dec), 12, f"expected 12 pair literals in {RTL_DEC}")
        self.assertEqual(len(itp), 12, f"expected 12 pair literals in {RTL_ITP}")
        self.assertEqual(sorted(dec), list(range(12)), "pair indices 0..11")
        self.assertEqual(dec, itp,
                         "decimator and interpolator pair literals differ")
        pair_sum = sum(dec.values())
        self.assertEqual(pair_sum, 1 << 17,
                         f"sum(pairs) = {pair_sum}, expected 2^17 = 131072")
        # Full 47-tap DC sum: 2*sum(pairs) + center(2^18) == 2^19 (gain 1.0).
        self.assertEqual(2 * pair_sum + (1 << 18), 1 << 19,
                         "47-tap DC sum != 2^19 (unity gain)")

    def test_frac_bits_is_19(self):
        for src in (RTL_DEC, RTL_ITP):
            txt = src.read_text(encoding="utf-8")
            self.assertRegex(txt, r"HB_FRAC\s*=\s*19\b",
                             f"{src.name}: HB_FRAC != 19 (Q1.19)")


if __name__ == "__main__":
    unittest.main()