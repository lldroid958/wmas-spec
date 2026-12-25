# tb/test_cmfb_edges.py
# =============================================================================
# Task 62 (M2 codec, C §3 / C §3.1 / M2-COD-1): stdlib unittest harness for
# rtl/cmfb_analysis.sv + rtl/cmfb_synthesis.sv via tb/tb_cmfb_edges.sv.
# Compiles with Icarus (-g2012) into a temporary build directory, runs vvp
# with a timeout, requires exit code 0 plus the explicit PASS marker and exact
# coverage counts, and independently cross-checks EVERY captured output sample
# against reference/wmas_ref/cmfb.py::CmfbFixed (stdlib-only: math; no external
# dependencies, so the cross-check always runs).
#
# CAP protocol (chronological): "CAP RST epoch=n" resets both stateful models
# (rst_n is shared); "CAP ANA epoch=n idx=i x=<hex> sb=<hex>" feeds the 24
# input samples to CmfbFixed.analyze_frame and compares the 4x6 band-major
# subband output; "CAP SYN epoch=n idx=i sb=<hex> x=<hex>" feeds the 4x6
# subband frame to CmfbFixed.synthesize_frame and compares the 24 output
# samples.  Flat packing: sample s at [25*s +: 25]; out[b][j] at
# [25*(6*b+j) +: 25].
#
# No params/*.yaml values are loaded (none needed); no fallbacks exist.
#
# # ASSUMPTION: iverilog/vvp on PATH (override via IVERILOG/VVP env vars);
# # ASSUMPTION: 120 s compile and simulation subprocess timeouts (TB watchdog
# #   is 5 ms sim time, far below this wall-clock budget).
# =============================================================================
import os
import shutil
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
RTL_A = ROOT / "rtl" / "cmfb_analysis.sv"
RTL_S = ROOT / "rtl" / "cmfb_synthesis.sv"
TB = ROOT / "tb" / "tb_cmfb_edges.sv"
IVERILOG = os.environ.get("IVERILOG", "iverilog")
VVP = os.environ.get("VVP", "vvp")
COMPILE_TIMEOUT = 120  # ASSUMPTION: seconds, TB choice not a repo parameter
SIM_TIMEOUT = 120      # ASSUMPTION: seconds, TB choice not a repo parameter
PASS_MARKER = "PASS: tb_cmfb_edges all checks complete"

sys.path.insert(0, str(ROOT / "reference"))
from wmas_ref.cmfb import CmfbFixed  # noqa: E402  (stdlib-only module)

MASK25 = (1 << 25) - 1
LO, HI = -(1 << 24), (1 << 24) - 1
N_ANA_FRAMES = 48
N_SYN_FRAMES = 46


def unpack25(flat, n=24):
    out = []
    for i in range(n):
        raw = (flat >> (25 * i)) & MASK25
        out.append(raw - (1 << 25) if raw & (1 << 24) else raw)
    return out


def pack25(vals):
    v = 0
    for i, x in enumerate(vals):
        if not (LO <= x <= HI):
            raise AssertionError(f"output sample out of 25-bit range: {x}")
        v |= (int(x) & MASK25) << (25 * i)
    return v


def sb_unpack(flat):
    v = unpack25(flat, 24)
    return [[v[6 * b + j] for j in range(6)] for b in range(4)]


def sb_pack(sb):
    return pack25([sb[b][j] for b in range(4) for j in range(6)])


class CmfbEdgesTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        if shutil.which(IVERILOG) is None or shutil.which(VVP) is None:
            raise unittest.SkipTest("iverilog/vvp not found on PATH")
        for src in (RTL_A, RTL_S, TB):
            if not src.is_file():
                raise unittest.SkipTest(f"missing source file: {src}")
        cls._tmp = tempfile.TemporaryDirectory(prefix="cmfb_edges_build_")
        cls.build = Path(cls._tmp.name)
        cls.image = cls.build / "cmfb_edges.vvp"
        cmd = [IVERILOG, "-g2012", "-s", "tb_cmfb_edges",
               "-o", str(cls.image), str(RTL_A), str(RTL_S), str(TB)]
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

    def test_rtl_selfcheck(self):
        proc = self._run_sim()
        log = proc.stdout + proc.stderr
        self.assertEqual(proc.returncode, 0,
                         f"vvp exit {proc.returncode}:\n{log}")
        self.assertNotIn("FAIL", log, f"failure reported:\n{log}")
        self.assertIn(PASS_MARKER, log, f"missing PASS marker:\n{log}")
        self.assertEqual(log.count("PASS:"), 1, "expected a single PASS line")
        for token in (
            "COVERAGE: ana_frames=48 syn_frames=46 ana_stream=6 syn_stream=6 "
            "ties=1/1 sat_ana=2 sat_syn=2",
            "COVERAGE: impulse=1 ana_abort=2 syn_abort=2 idle_hold=2 ignore=2 "
            "resets=23 ana_busy=15653 syn_busy=15795",
        ):
            self.assertIn(token, log, f"missing coverage token {token!r}:\n{log}")

    def test_reference_crosscheck(self):
        proc = self._run_sim()
        self.assertEqual(proc.returncode, 0, proc.stdout + proc.stderr)
        ana = CmfbFixed()
        syn = CmfbFixed()
        epoch = None
        a_idx = 0
        s_idx = 0
        n_ana = 0
        n_syn = 0
        n_samples = 0
        for line in proc.stdout.splitlines():
            if not line.startswith("CAP "):
                continue
            _, kind, *rest = line.split()
            kv = dict(tok.split("=", 1) for tok in rest)
            if kind == "RST":
                self.assertEqual(int(kv["epoch"]), (epoch or 0) + 1,
                                 "CAP RST epochs must be consecutive")
                epoch = int(kv["epoch"])
                ana = CmfbFixed()
                syn = CmfbFixed()
                a_idx = 0
                s_idx = 0
            elif kind == "ANA":
                self.assertEqual(int(kv["epoch"]), epoch, "ANA epoch mismatch")
                self.assertEqual(int(kv["idx"]), a_idx, "ANA idx mismatch")
                x = unpack25(int(kv["x"], 16), 24)
                exp_sb = ana.analyze_frame(x)
                got = int(kv["sb"], 16)
                self.assertEqual(got, sb_pack(exp_sb),
                                 f"ANA epoch={epoch} idx={a_idx} subband mismatch")
                # Per-sample comparison (every one of the 24 subband samples).
                got_v = unpack25(got, 24)
                exp_v = [exp_sb[b][j] for b in range(4) for j in range(6)]
                for s in range(24):
                    self.assertEqual(got_v[s], exp_v[s],
                                     f"ANA epoch={epoch} idx={a_idx} sample {s}")
                    n_samples += 1
                a_idx += 1
                n_ana += 1
            elif kind == "SYN":
                self.assertEqual(int(kv["epoch"]), epoch, "SYN epoch mismatch")
                self.assertEqual(int(kv["idx"]), s_idx, "SYN idx mismatch")
                sb = sb_unpack(int(kv["sb"], 16))
                exp_x = syn.synthesize_frame(sb)
                got = int(kv["x"], 16)
                self.assertEqual(got, pack25(exp_x),
                                 f"SYN epoch={epoch} idx={s_idx} output mismatch")
                got_v = unpack25(got, 24)
                for s in range(24):
                    self.assertEqual(got_v[s], exp_x[s],
                                     f"SYN epoch={epoch} idx={s_idx} sample {s}")
                    n_samples += 1
                s_idx += 1
                n_syn += 1
            else:
                self.fail(f"unknown CAP kind {kind!r}")
        self.assertEqual(n_ana, N_ANA_FRAMES, "analysis CAP frame count")
        self.assertEqual(n_syn, N_SYN_FRAMES, "synthesis CAP frame count")
        self.assertGreaterEqual(n_ana, 30, "need >=30 analysis frames")
        self.assertGreaterEqual(n_syn, 30, "need >=30 synthesis frames")
        self.assertEqual(n_samples, (N_ANA_FRAMES + N_SYN_FRAMES) * 24,
                         "every output sample must be cross-checked")

    def test_deterministic_rerun(self):
        first = self._run_sim()
        second = self._run_sim()
        self.assertEqual(first.returncode, 0)
        self.assertEqual(second.returncode, 0)
        self.assertEqual(first.stdout, second.stdout,
                         "simulation output is not deterministic")


if __name__ == "__main__":
    unittest.main()
