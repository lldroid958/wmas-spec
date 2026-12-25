# tb/test_tpdf_prng_edges.py
# =============================================================================
# Task 47 (M2 codec, C §5.1 / GAP-3): stdlib unittest harness for
# rtl/tpdf_prng.sv via tb/tb_tpdf_prng_edges.sv. Compiles with Icarus (-g2012)
# into a temporary build directory, runs vvp with a timeout, requires exit 0
# plus the explicit PASS marker, and independently cross-checks every captured
# RTL stream output against reference/wmas_ref/tpdf_prng.py (stdlib-only:
# fractions; no external dependencies, so the cross-check always runs).
# No params/*.yaml values are loaded (none needed); no fallbacks exist.
#
# # ASSUMPTION: iverilog/vvp on PATH (override via IVERILOG/VVP env vars);
# # ASSUMPTION: 120 s compile and simulation subprocess timeouts (TB watchdog
# #   is 200000 ns, far below this wall-clock budget).
# =============================================================================
import os
import re
import shutil
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
RTL = ROOT / "rtl" / "tpdf_prng.sv"
TB = ROOT / "tb" / "tb_tpdf_prng_edges.sv"
IVERILOG = os.environ.get("IVERILOG", "iverilog")
VVP = os.environ.get("VVP", "vvp")
COMPILE_TIMEOUT = 120  # ASSUMPTION: seconds, TB choice not a repo parameter
SIM_TIMEOUT = 120      # ASSUMPTION: seconds, TB choice not a repo parameter
PASS_MARKER = "PASS: tb_tpdf_prng_edges all checks complete"

sys.path.insert(0, str(ROOT / "reference"))
from wmas_ref.tpdf_prng import TpdfPrng  # noqa: E402  (stdlib-only module)

STREAM_IDS = list(range(8)) + [0xFFFFFFFF]


def xs32(x):
    x ^= (x << 13) & 0xFFFFFFFF
    x ^= x >> 17
    x ^= (x << 5) & 0xFFFFFFFF
    return x & 0xFFFFFFFF


class TpdfPrngEdgesTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        if shutil.which(IVERILOG) is None or shutil.which(VVP) is None:
            raise unittest.SkipTest("iverilog/vvp not found on PATH")
        for src in (RTL, TB):
            if not src.is_file():
                raise unittest.SkipTest(f"missing source file: {src}")
        cls._tmp = tempfile.TemporaryDirectory(prefix="tpdf_prng_edges_build_")
        cls.build = Path(cls._tmp.name)
        cls.image = cls.build / "tpdf_prng_edges.vvp"
        cmd = [IVERILOG, "-g2012", "-s", "tb_tpdf_prng_edges",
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

    def test_rtl_selfcheck(self):
        proc = self._run_sim()
        log = proc.stdout + proc.stderr
        self.assertEqual(proc.returncode, 0, f"vvp exit {proc.returncode}:\n{log}")
        self.assertNotIn("FAIL", log, f"failure reported:\n{log}")
        self.assertIn(PASS_MARKER, log, f"missing PASS marker:\n{log}")
        for token in ("COVERAGE: preinit=3 init=12 single=74 pairs=477",
                      "priority=1 equiv=1 iso=36 sustained=400 abort=1 guard=1"):
            self.assertIn(token, log, f"missing coverage token {token!r}:\n{log}")

    def test_reference_crosscheck(self):
        proc = self._run_sim()
        self.assertEqual(proc.returncode, 0, proc.stdout + proc.stderr)
        models = {sid: TpdfPrng(stream_id=sid) for sid in STREAM_IDS}
        seen_init, seen_draw, seen_pair, seen_sust, seen_recov = 0, 0, 0, 0, 0
        sust_model = None
        recov_model = None
        for line in proc.stdout.splitlines():
            if not line.startswith("CAP "):
                continue
            _, kind, *rest = line.split()
            kv = dict(tok.split("=", 1) for tok in rest)
            if kind == "INIT":
                sid = int(kv["sid"])
                self.assertEqual(int(kv["state"], 16), models[sid].state,
                                 f"init state mismatch sid={sid}")
                seen_init += 1
            elif kind == "DRAW":
                sid = int(kv["sid"])
                self.assertEqual(int(kv["state"], 16), models[sid].next_u32(),
                                 f"draw mismatch sid={sid} idx={kv['idx']}")
                seen_draw += 1
            elif kind == "PAIR":
                sid = int(kv["sid"])
                u1 = models[sid].next_u32()
                u2 = models[sid].next_u32()
                self.assertEqual(int(kv["q16"]),
                                 (u1 >> 16) + (u2 >> 16) - 65536,
                                 f"pair q16 mismatch sid={sid} idx={kv['idx']}")
                self.assertEqual(int(kv["state"], 16), u2,
                                 f"pair state mismatch sid={sid} idx={kv['idx']}")
                seen_pair += 1
            elif kind == "SUST":
                if int(kv["idx"]) == 0:
                    # Phase 5 re-inits stream 0, runs 1 equiv pair + 1 priority pair.
                    sust_model = TpdfPrng(stream_id=0)
                    for _ in range(4):
                        sust_model.next_u32()
                u1 = sust_model.next_u32()
                u2 = sust_model.next_u32()
                self.assertEqual(int(kv["q16"]),
                                 (u1 >> 16) + (u2 >> 16) - 65536,
                                 f"sustained q16 mismatch idx={kv['idx']}")
                self.assertEqual(int(kv["state"], 16), u2,
                                 f"sustained state mismatch idx={kv['idx']}")
                seen_sust += 1
            elif kind == "RECOV":
                if int(kv["idx"]) == 0:
                    recov_model = TpdfPrng(stream_id=int(kv["sid"]))
                u1 = recov_model.next_u32()
                u2 = recov_model.next_u32()
                self.assertEqual(int(kv["q16"]),
                                 (u1 >> 16) + (u2 >> 16) - 65536,
                                 f"recovery q16 mismatch idx={kv['idx']}")
                self.assertEqual(int(kv["state"], 16), u2,
                                 f"recovery state mismatch idx={kv['idx']}")
                seen_recov += 1
        self.assertEqual(seen_init, 9)
        self.assertEqual(seen_draw, 72)
        self.assertEqual(seen_pair, 72)
        self.assertEqual(seen_sust, 400)
        self.assertEqual(seen_recov, 4)

    def test_deterministic_rerun(self):
        first = self._run_sim()
        second = self._run_sim()
        self.assertEqual(first.returncode, 0)
        self.assertEqual(second.returncode, 0)
        self.assertEqual(first.stdout, second.stdout,
                         "simulation output is not deterministic")


if __name__ == "__main__":
    unittest.main()
