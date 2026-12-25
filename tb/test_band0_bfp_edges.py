# tb/test_band0_bfp_edges.py
# =============================================================================
# Task 61 (M2 Band 0 stateless BFP codec, C §5.1 / C §8, M2-COD-2):
# band0_bfp_enc + band0_bfp_dec boundary, stall, reset and round-trip sweep.
# stdlib unittest harness: compiles rtl/tpdf_prng.sv + rtl/band0_bfp_enc.sv +
# rtl/band0_bfp_dec.sv + tb/tb_band0_bfp_edges.sv with Icarus (-g2012) into a
# temporary build directory, runs vvp with a timeout, and requires exit code 0
# plus the explicit PASS marker and exact coverage counts.
#
# The reference cross-check replays every CAP record emitted by the TB against
# reference/wmas_ref/band0_bfp.py (encode/decode/select_exponent/_round) and
# reference/wmas_ref/tpdf_prng.py (TpdfPrng), both stdlib-only.  Dithered CAP
# frames (cfg m = stream_id 0 Mid, cfg s = stream_id 4 Side) consume the
# free-running PRNG in order; an "EVT reinit" line reseeds the matching model
# exactly where the RTL re-inits after a mid-frame reset abort.  The PCM_BITS=14
# path (cfg p) uses the same normative rounding rule with the RTL's 14-bit
# PMAX=8191 / PMIN_MAG=8192 (band0_bfp.encode is 16-bit only).
#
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
import sys
import tempfile
import unittest
from fractions import Fraction
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
RTL_PRNG = ROOT / "rtl" / "tpdf_prng.sv"
RTL_ENC = ROOT / "rtl" / "band0_bfp_enc.sv"
RTL_DEC = ROOT / "rtl" / "band0_bfp_dec.sv"
TB = ROOT / "tb" / "tb_band0_bfp_edges.sv"
IVERILOG = os.environ.get("IVERILOG", "iverilog")
VVP = os.environ.get("VVP", "vvp")
COMPILE_TIMEOUT = 120  # ASSUMPTION: seconds, TB choice not a repo parameter
SIM_TIMEOUT = 120      # ASSUMPTION: seconds, TB choice not a repo parameter
PASS_MARKER = "PASS: tb_band0_bfp_edges all checks complete"
COVERAGE_FIXED = ("COVERAGE: reset=3 gate=6 thr=64 gap4=2 idle=21 ignore=27 "
                  "lat=147 period=3 dec=80 hold=160 stream=16 rt=28 dith=42 "
                  "p14=8 abort=2 reseed=4 cap=147")
CAP_PER_CFG = {"z": 97, "m": 21, "s": 21, "p": 8}  # exact deterministic totals
STREAM_ID = {"m": 0, "s": 4}

sys.path.insert(0, str(ROOT / "reference"))
from wmas_ref import band0_bfp            # noqa: E402  (stdlib-only module)
from wmas_ref.tpdf_prng import TpdfPrng   # noqa: E402  (stdlib-only module)


def select_exp(peak, pmax):
    """Normative exponent rule with a parameterized PMAX (band0_bfp is 16-bit).

    Mirrors band0_bfp.select_exponent: largest e in 0..15 with
    (peak << e) <= (pmax << 9); else 0.
    """
    p = abs(int(peak))
    best = 0
    for e in range(16):
        if (p << e) <= (pmax << 9):
            best = e
    return best


def encode_cfg(cfg, x, prngs):
    """Return (e, q, dither, pmax, pmin) for a CAP cfg using the reference."""
    if cfg == "z":
        e, q = band0_bfp.encode(x)
        return e, q, [Fraction(0)] * 6, 32767, -32768
    if cfg == "p":
        # PCM_BITS=14: same normative rounding, 14-bit clamp rails.
        pmax, pmin = 8191, -8192
        e = select_exp(max(abs(v) for v in x), pmax)
        dither = [Fraction(0)] * 6
        q = []
        for v in x:
            scaled = Fraction(v) * Fraction(2) ** (e - 9)
            r = band0_bfp._round(scaled)
            q.append(max(pmin, min(pmax, r)))
        return e, q, dither, pmax, pmin
    # Dithered Mid/Side: free-running TPDF PRNG, two draws per sample.
    prng = prngs[cfg]
    dither = [prng.tpdf_fraction() for _ in range(6)]
    e, q = band0_bfp.encode(x, dither)
    return e, q, dither, 32767, -32768


def parse_int_list(s):
    return [int(t) for t in s.split(",")]


class Band0BfpEdgesTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        if shutil.which(IVERILOG) is None or shutil.which(VVP) is None:
            raise unittest.SkipTest("iverilog/vvp not found on PATH")
        for src in (RTL_PRNG, RTL_ENC, RTL_DEC, TB):
            if not src.is_file():
                raise unittest.SkipTest(f"missing source file: {src}")
        cls._tmp = tempfile.TemporaryDirectory(prefix="band0_bfp_edges_build_")
        cls.build = Path(cls._tmp.name)
        cls.image = cls.build / "band0_bfp_edges.vvp"
        cmd = [IVERILOG, "-g2012", "-s", "tb_band0_bfp_edges",
               "-o", str(cls.image), str(RTL_PRNG), str(RTL_ENC),
               str(RTL_DEC), str(TB)]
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

    def test_band0_bfp_edges(self):
        proc = self._run_sim()
        log = proc.stdout + proc.stderr
        self.assertEqual(proc.returncode, 0,
                         f"vvp exit {proc.returncode}:\n{log}")
        self.assertNotIn("FAIL", log, f"failure reported:\n{log}")
        self.assertNotIn("FATAL", log, f"fatal reported:\n{log}")
        self.assertIn(PASS_MARKER, log, f"missing PASS marker:\n{log}")
        self.assertEqual(log.count("PASS:"), 1, "expected a single PASS line")
        self.assertIn(COVERAGE_FIXED, log,
                      f"missing fixed coverage token {COVERAGE_FIXED!r}:\n{log}")

    def test_reference_crosscheck(self):
        proc = self._run_sim()
        self.assertEqual(proc.returncode, 0,
                         f"vvp exit {proc.returncode}:\n{proc.stdout}\n{proc.stderr}")
        prngs = {}
        seen = {c: 0 for c in CAP_PER_CFG}
        rt_checked = 0
        dither_frames = {"m": 0, "s": 0}
        cap_re = re.compile(
            r"^CAP\s+(\w+)\s+(\d+)\s+e=(\d+)\s+x=(\S+)\s+q=(\S+)\s+rt=(\d)"
            r"(?:\s+xh=(\S+))?\s*$")
        for line in proc.stdout.splitlines():
            line = line.strip()
            if line.startswith("EVT reinit "):
                cfg = line.split()[2]
                self.assertIn(cfg, STREAM_ID, f"unknown reinit cfg {cfg}")
                prngs[cfg] = TpdfPrng(stream_id=STREAM_ID[cfg])
                continue
            m = cap_re.match(line)
            if not m:
                continue
            cfg, seq, e, xs, qs, rt, xhs = m.groups()
            self.assertIn(cfg, CAP_PER_CFG, f"unknown CAP cfg {cfg}")
            seq, e, rt = int(seq), int(e), int(rt)
            self.assertEqual(seq, seen[cfg],
                             f"CAP {cfg} out of order: seq {seq} != {seen[cfg]}")
            seen[cfg] += 1
            x = parse_int_list(xs)
            q = parse_int_list(qs)
            self.assertEqual(len(x), 6)
            self.assertEqual(len(q), 6)
            if cfg in STREAM_ID:
                self.assertIn(cfg, prngs,
                              f"CAP {cfg} before any EVT reinit")
            e_exp, q_exp, dither, pmax, pmin = encode_cfg(cfg, x, prngs)
            self.assertEqual(e, e_exp, f"CAP {cfg} {seq}: e_b {e} != ref {e_exp}")
            self.assertEqual(q, q_exp, f"CAP {cfg} {seq}: q {q} != ref {q_exp}")
            if cfg in dither_frames:
                dither_frames[cfg] += 1
            if rt:
                self.assertIsNotNone(xhs, f"CAP {cfg} {seq}: rt=1 without xh")
                xh = parse_int_list(xhs)
                self.assertEqual(len(xh), 6)
                xhat = band0_bfp.decode(e, q)
                for n in range(6):
                    raw = xhat[n] * 64
                    self.assertEqual(raw.denominator, 1,
                                     f"CAP {cfg} {seq}: x_hat not Q25.6-exact")
                    self.assertEqual(int(raw), xh[n],
                                     f"CAP {cfg} {seq}[{n}]: raw {int(raw)} != {xh[n]}")
                    # Round-trip error bound in exact rational units.
                    scaled = Fraction(x[n]) * Fraction(2) ** (e - 9) + dither[n]
                    r_pre = band0_bfp._round(scaled)
                    clamped = (r_pre != q[n])
                    err = abs(Fraction(x[n]) - xhat[n])
                    if cfg in ("z", "p") and not clamped:
                        bound = Fraction(1, 2) * Fraction(2) ** (9 - e)
                    else:
                        bound = Fraction(1) * Fraction(2) ** (9 - e)
                    self.assertLessEqual(err, bound,
                                         f"CAP {cfg} {seq}[{n}]: err {err} > {bound}")
                rt_checked += 1
        self.assertEqual(seen, CAP_PER_CFG,
                         f"CAP per-cfg totals {seen} != {CAP_PER_CFG}")
        total = sum(seen.values())
        self.assertGreaterEqual(total, 60, "fewer than 60 CAP frames")
        self.assertEqual(dither_frames, {"m": 21, "s": 21},
                         "expected 21 dithered frames per stream id")
        self.assertEqual(rt_checked, 28, "expected 28 round-trip CAP frames")
        # Both dither stream ids must have been initialized (Mid=0, Side=4).
        self.assertEqual(set(prngs), {"m", "s"})

    def test_deterministic_rerun(self):
        first = self._run_sim()
        second = self._run_sim()
        self.assertEqual(first.returncode, 0)
        self.assertEqual(second.returncode, 0)
        self.assertEqual(first.stdout, second.stdout,
                         "simulation output is not deterministic")


if __name__ == "__main__":
    unittest.main()
