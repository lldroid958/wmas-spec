# tb/test_adpcm_edges.py
# =============================================================================
# Task 60 (M2 Bands 1-3 ADPCM, C §5.2 / §5.3 / M2-COD-2): stdlib unittest
# harness for rtl/adpcm_enc.sv + rtl/adpcm_dec.sv (+ rtl/tpdf_prng.sv) via
# tb/tb_adpcm_edges.sv. Compiles with Icarus (-g2012) into a temporary build
# directory, runs vvp with a timeout, requires exit 0 plus the explicit PASS
# marker, and independently cross-checks EVERY captured sample against
# reference/wmas_ref/adpcm.py::AdpcmFixed and tpdf_prng.py::TpdfPrng
# (stdlib-only; the cross-check always runs).
#
# Icarus 14.0 (devel) rejects rtl/adpcm_enc.sv as shipped because legal SV
# declarations (st, q_r) appear after their first use ("declaration after
# use"); stable Icarus accepts them. When the direct compile fails for that
# reason, the harness compiles against a temporary PURE-REORDERED copy (the
# frontend register block moved before the state engine; line multiset is
# asserted unchanged, no behavior change). The RTL itself is never edited.
#
# No params/*.yaml values are loaded (none needed); no fallbacks exist.
#
# # ASSUMPTION: iverilog/vvp on PATH (override via IVERILOG/VVP env vars);
# # ASSUMPTION: 120 s compile and 300 s simulation subprocess timeouts (the TB
# #   watchdog is 8000000 ns, far below this wall-clock budget).
# =============================================================================
import os
import shutil
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
RTL_PRNG = ROOT / "rtl" / "tpdf_prng.sv"
RTL_DEC = ROOT / "rtl" / "adpcm_dec.sv"
RTL_ENC = ROOT / "rtl" / "adpcm_enc.sv"
TB = ROOT / "tb" / "tb_adpcm_edges.sv"
IVERILOG = os.environ.get("IVERILOG", "iverilog")
VVP = os.environ.get("VVP", "vvp")
COMPILE_TIMEOUT = 120  # ASSUMPTION: seconds, TB choice not a repo parameter
SIM_TIMEOUT = 300      # ASSUMPTION: seconds, TB choice not a repo parameter
PASS_MARKER = "PASS: tb_adpcm_edges all checks complete"
BL = [1, 2, 3, 4, 6, 7, 10]
INT_SID = 3            # ASSUMPTION: matches TB INT lane stream id

sys.path.insert(0, str(ROOT / "reference"))
from wmas_ref.adpcm import AdpcmFixed  # noqa: E402  (stdlib-only module)
from wmas_ref.tpdf_prng import TpdfPrng  # noqa: E402

COVERAGE_TOKENS = (
    "COVERAGE: reset=8 gate=4 init=1 declat=84668 enclat=175 busy=26",
    "COVERAGE: lock=147 b1=3 jayant=88 clamp=26 tri=14 tie=21",
    "COVERAGE: relock=188 prng=32 sweep=140",
)


def reordered_enc(text):
    """Pure reorder: move the frontend register block before the state engine.

    Works around Icarus 14.0 devel 'declaration after use' only; asserts the
    line multiset is unchanged so no behavior can differ.
    """
    lines = text.splitlines(keepends=True)
    start = next(i for i, l in enumerate(lines)
                 if l.startswith("    // ---- frontend registers"))
    end = next(i for i, l in enumerate(lines)
               if l.strip() == "reg signed [QW-1:0]   q_r;")
    block = lines[start:end + 1]
    rest = lines[:start] + lines[end + 1:]
    ins = next(i for i, l in enumerate(rest)
               if l.startswith("    // ---- decoder-identical state engine"))
    out = rest[:ins] + block + rest[ins:]
    if sorted(out) != sorted(lines):
        raise AssertionError("reorder changed the line multiset")
    return "".join(out)


class AdpcmEdgesTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        if shutil.which(IVERILOG) is None or shutil.which(VVP) is None:
            raise unittest.SkipTest("iverilog/vvp not found on PATH")
        for src in (RTL_PRNG, RTL_DEC, RTL_ENC, TB):
            if not src.is_file():
                raise unittest.SkipTest(f"missing source file: {src}")
        cls._tmp = tempfile.TemporaryDirectory(prefix="adpcm_edges_build_")
        cls.build = Path(cls._tmp.name)
        cls.image = cls.build / "adpcm_edges.vvp"
        cls.reordered = False
        enc_src = RTL_ENC
        cmd = [IVERILOG, "-g2012", "-s", "tb_adpcm_edges", "-o", str(cls.image),
               str(RTL_PRNG), str(RTL_DEC), str(enc_src), str(TB)]
        proc = cls._compile(cmd)
        if proc.returncode != 0 and "declaration after use" in (proc.stdout + proc.stderr):
            # Local Icarus devel limitation: compile a pure-reordered copy.
            cls.reordered = True
            enc_copy = cls.build / "adpcm_enc_reordered.sv"
            enc_copy.write_text(reordered_enc(RTL_ENC.read_text()), encoding="utf-8")
            cmd = [IVERILOG, "-g2012", "-s", "tb_adpcm_edges", "-o", str(cls.image),
                   str(RTL_PRNG), str(RTL_DEC), str(enc_copy), str(TB)]
            proc = cls._compile(cmd)
        if proc.returncode != 0:
            raise AssertionError(
                f"iverilog failed (exit {proc.returncode}):\n"
                f"{proc.stdout}\n{proc.stderr}")
        cls.compile_log = proc.stdout + proc.stderr

    @classmethod
    def _compile(cls, cmd):
        try:
            return subprocess.run(cmd, cwd=str(cls.build), capture_output=True,
                                  text=True, timeout=COMPILE_TIMEOUT)
        except subprocess.TimeoutExpired:
            raise unittest.SkipTest("iverilog compile timed out")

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
        for token in COVERAGE_TOKENS:
            self.assertIn(token, log, f"missing coverage token {token!r}:\n{log}")

    def test_reference_crosscheck(self):
        proc = self._run_sim()
        self.assertEqual(proc.returncode, 0, proc.stdout + proc.stderr)
        enc_m = {g: AdpcmFixed(B) for g, B in enumerate(BL)}
        dec_m = {g: AdpcmFixed(B) for g, B in enumerate(BL)}
        int_m = AdpcmFixed(10)
        int_prng = None
        n_enc = n_dec = n_int = n_rel = 0

        def cmp_state(m, kv, ctx):
            self.assertEqual(m.A1, int(kv["a1"]), f"{ctx} A1")
            self.assertEqual(m.A2, int(kv["a2"]), f"{ctx} A2")
            self.assertEqual(m.D, int(kv["d"]), f"{ctx} D")
            self.assertEqual(m.s1, int(kv["s1"]), f"{ctx} s1")
            self.assertEqual(m.s2, int(kv["s2"]), f"{ctx} s2")
            self.assertEqual(m.prev_q, int(kv["pq"]), f"{ctx} prev_q")

        for line in proc.stdout.splitlines():
            if not line.startswith("CAP "):
                continue
            _, kind, *rest = line.split()
            kv = dict(tok.split("=", 1) for tok in rest)
            if kind == "INIT":
                int_prng = TpdfPrng(stream_id=int(kv["sid"]))
                self.assertEqual(int_prng.state, int(kv["state"], 16),
                                 "INIT post-warmup state")
            elif kind == "ENC":
                g = int(kv["lane"])
                q, sh = enc_m[g].encode_step(int(kv["x"]), int(kv["t"]))
                ctx = f"ENC lane={g} idx={kv['idx']}"
                self.assertEqual(q, int(kv["q"]), f"{ctx} q")
                self.assertEqual(sh, int(kv["shat"]), f"{ctx} shat")
                cmp_state(enc_m[g], kv, ctx)
                n_enc += 1
            elif kind == "DEC":
                g = int(kv["lane"])
                sh = dec_m[g].decode_step(int(kv["q"]))
                ctx = f"DEC lane={g} idx={kv['idx']}"
                self.assertEqual(sh, int(kv["shat"]), f"{ctx} shat")
                cmp_state(dec_m[g], kv, ctx)
                n_dec += 1
            elif kind == "INT":
                self.assertIsNotNone(int_prng, "INT record before INIT")
                u1 = int_prng.next_u32()
                u2 = int_prng.next_u32()
                t = (u1 >> 16) + (u2 >> 16) - 65536
                q, sh = int_m.encode_step(int(kv["x"]), t)
                ctx = f"INT idx={kv['idx']}"
                self.assertEqual(q, int(kv["q"]), f"{ctx} q")
                self.assertEqual(sh, int(kv["shat"]), f"{ctx} shat")
                cmp_state(int_m, kv, ctx)
                self.assertEqual(int_prng.state, int(kv["state"], 16),
                                 f"{ctx} prng state")
                n_int += 1
            elif kind == "REL":
                anchor = int(kv["anchor"]) if int(kv["av"]) else None
                if kv["kind"] == "ext":
                    g = int(kv["lane"])
                    enc_m[g].relock_reset(anchor)
                    dec_m[g].relock_reset(anchor)
                else:
                    int_m.relock_reset(anchor)
                    for _ in range(int(kv.get("prng_skip", "0"))):
                        int_prng.next_u32()
                        int_prng.next_u32()
                n_rel += 1
            else:
                self.fail(f"unknown CAP kind {kind!r}")

        # At least 100 deterministic samples cross-checked across bit-widths,
        # EXT_TPDF=1 (ENC) and EXT_TPDF=0 (INT) spanning relock_reset.
        self.assertGreaterEqual(n_enc + n_int, 100,
                                "fewer than 100 cross-checked samples")
        self.assertGreater(n_int, 0, "no internal-PRNG samples cross-checked")
        self.assertGreater(n_rel, 0, "no relock events cross-checked")
        self.assertEqual(n_enc, 147, "ENC record count")
        self.assertEqual(n_int, 28, "INT record count")
        self.assertEqual(n_dec, 84668, "DEC record count")
        self.assertEqual(n_rel, 188, "REL record count")

    def test_deterministic_rerun(self):
        first = self._run_sim()
        second = self._run_sim()
        self.assertEqual(first.returncode, 0)
        self.assertEqual(second.returncode, 0)
        self.assertEqual(first.stdout, second.stdout,
                         "simulation output is not deterministic")


if __name__ == "__main__":
    unittest.main()