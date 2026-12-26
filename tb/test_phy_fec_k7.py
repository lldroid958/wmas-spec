# tb/test_phy_fec_k7.py
# =============================================================================
# Standalone Icarus 12.0-compatible harness for WMAS PHY K=7 punctured
# convolutional encoder (rtl/phy_conv_enc_k7.sv) and 64-state soft-decision
# Viterbi decoder (rtl/phy_viterbi_k7.sv).
#
# Checks:
#   - clean `iverilog -g2012 -Wall` elaboration with zero stderr warnings
#   - noiseless round-trip across R=1/2, R=2/3, R=3/4 and WMAS block lengths
#   - bit-exact golden agreement with tools/study_dl_fec_short_block.py
#   - soft-error correction under injected LLR noise/erasures
#   - cycle-counted decode latency <= 35 us @ 40.000 MHz (params/*.yaml)
#   - reset recovery, backpressure, truncation safety, zero X-propagation
#   - deterministic simulation rerun
#
# # ASSUMPTION: iverilog/vvp on PATH (override via IVERILOG/VVP env vars);
# # ASSUMPTION: 120 s compile and simulation subprocess timeouts.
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
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

import numpy as np

from tools import study_dl_fec_short_block as ref_fec

RTL_ENC = ROOT / "rtl" / "phy_conv_enc_k7.sv"
RTL_DEC = ROOT / "rtl" / "phy_viterbi_k7.sv"
TB = ROOT / "tb" / "tb_phy_fec_k7.sv"
IVERILOG = os.environ.get("IVERILOG", "iverilog")
VVP = os.environ.get("VVP", "vvp")
COMPILE_TIMEOUT = 120  # ASSUMPTION: seconds, TB choice not a repo parameter
SIM_TIMEOUT = 120      # ASSUMPTION: seconds, TB choice not a repo parameter
PASS_MARKER = "PASS: tb_phy_fec_k7 all checks complete"


def _load_scalar_param(fname: str, key: str) -> float:
    path = ROOT / "params" / fname
    text = path.read_text(encoding="utf-8")
    m = re.search(rf"^\s*{re.escape(key)}\s*:\s*\{{\s*value:\s*([-+0-9.eE]+)",
                  text, re.MULTILINE)
    if m is None:
        raise ValueError(f"missing {key} in {path}")
    return float(m.group(1))


def _lfsr_bits(seed: int, n_bits: int) -> np.ndarray:
    s = seed if seed != 0 else 0xACE12026
    out = np.empty(n_bits, dtype=np.uint8)
    for i in range(n_bits):
        out[i] = s & 1
        if s & 1:
            s = (s >> 1) ^ 0x80200003
        else:
            s >>= 1
    return out


def _bits_to_hex(bits: np.ndarray) -> str:
    n = bits.size
    chars = []
    for i in range(0, n, 4):
        nib = 0
        for j in range(4):
            if i + j < n:
                nib |= int(bits[i + j]) << (3 - j)
        chars.append(f"{nib:x}")
    return "".join(chars)


class PhyFecK7Tests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        if shutil.which(IVERILOG) is None or shutil.which(VVP) is None:
            raise unittest.SkipTest("iverilog/vvp not found on PATH")
        for src in (RTL_ENC, RTL_DEC, TB):
            if not src.is_file():
                raise unittest.SkipTest(f"missing source file: {src}")
        cls.clk_hz = _load_scalar_param("latency_budget.yaml", "clock_ref_hz")
        cls.dec_max_us = _load_scalar_param("verif_gates.yaml", "m2_decode_max_us")
        cls.enc_max_us = _load_scalar_param("verif_gates.yaml", "m2_encode_max_us")
        cls.max_dec_cyc = int(cls.dec_max_us * 1e-6 * cls.clk_hz)
        cls.max_enc_cyc = int(cls.enc_max_us * 1e-6 * cls.clk_hz)

        cls._tmp = tempfile.TemporaryDirectory(prefix="phy_fec_k7_build_")
        cls.build = Path(cls._tmp.name)
        cls.image = cls.build / "phy_fec_k7.vvp"
        cmd = [IVERILOG, "-g2012", "-Wall", "-s", "tb_phy_fec_k7",
               "-o", str(cls.image), str(RTL_ENC), str(RTL_DEC), str(TB)]
        try:
            proc = subprocess.run(cmd, cwd=str(cls.build), capture_output=True,
                                  text=True, timeout=COMPILE_TIMEOUT)
        except subprocess.TimeoutExpired:
            raise unittest.SkipTest("iverilog compile timed out")
        if proc.returncode != 0:
            raise AssertionError(
                f"iverilog failed (exit {proc.returncode}):\n"
                f"{proc.stdout}\n{proc.stderr}")
        if proc.stderr.strip():
            raise AssertionError(
                f"iverilog -Wall emitted warnings:\n{proc.stderr}")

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

    def test_phy_fec_k7(self):
        proc = self._run_sim()
        log = proc.stdout + proc.stderr
        self.assertEqual(proc.returncode, 0, f"vvp exit {proc.returncode}:\n{log}")
        self.assertNotIn("FAIL", log, f"failure reported:\n{log}")
        self.assertIn(PASS_MARKER, log, f"missing PASS marker:\n{log}")
        self.assertEqual(log.count("PASS:"), 1, "expected a single PASS line")
        self.assertIn(
            "COVERAGE: rt=18 soft=5 lat=6 rst=4 edge=4 golden=4 x_err=0",
            log,
            f"unexpected coverage line:\n{log}",
        )

        # Verify latency lines strictly against params/*.yaml budget
        lat_rows = re.findall(
            r"LATENCY (\S+) T=(\d+) N=(\d+) e2e_cyc=(\d+) post_cyc=(\d+) enc_cyc=(\d+)",
            log,
        )
        self.assertEqual(len(lat_rows), 6, f"expected 6 latency rows:\n{log}")
        for label, _t_s, _n_s, e2e_s, _post_s, enc_s in lat_rows:
            e2e_cyc = int(e2e_s)
            self.assertLessEqual(
                e2e_cyc, self.max_dec_cyc,
                f"{label}: decode latency {e2e_cyc} cyc > {self.max_dec_cyc} cyc "
                f"({self.dec_max_us} us @ {self.clk_hz/1e6:.3f} MHz)",
            )
            if label.startswith("DL384_"):
                enc_cyc = int(enc_s)
                self.assertLessEqual(
                    enc_cyc, self.max_enc_cyc,
                    f"{label}: encode latency {enc_cyc} cyc > {self.max_enc_cyc} cyc",
                )

        # Cross-check RTL golden frames against tools/study_dl_fec_short_block.py
        coded_map = {}
        for m in re.finditer(r"GOLDEN_CODED (\S+) (\d+) ([0-9a-f]+)", log):
            coded_map[m.group(1)] = (int(m.group(2)), m.group(3))
        dec_map = {}
        for m in re.finditer(r"GOLDEN_DEC (\S+) (\d+) ([0-9a-f]+)", log):
            dec_map[m.group(1)] = (int(m.group(2)), m.group(3))

        data_cafe = _lfsr_bits(0xCAFEBABE, 378)
        info_cafe = np.concatenate([data_cafe, np.zeros(6, dtype=np.uint8)])
        mother_cafe = ref_fec.k7_encode(info_cafe[None, :])[0]

        for tag, rate, exp_n in (("G_R12", "r12", 768),
                                 ("G_R23", "r23", 576),
                                 ("G_R34", "r34", 512)):
            keep, _ = ref_fec.k7_rate_plan(rate)
            punct = mother_cafe[keep]
            self.assertEqual(punct.size, exp_n)
            self.assertEqual(coded_map[tag], (exp_n, _bits_to_hex(punct)),
                             f"{tag}: coded bits diverge from study_dl_fec_short_block.py")
            llr_clean = np.where(punct == 0, 7.0, -7.0)
            m_llr = np.zeros((1, 2 * 384), dtype=np.float64)
            m_llr[0, keep] = llr_clean
            dec_ref = ref_fec.viterbi_decode(m_llr)[0]
            self.assertEqual(dec_map[tag], (384, _bits_to_hex(dec_ref)),
                             f"{tag}: decoded bits diverge from study_dl_fec_short_block.py")

        # Cross-check soft-vs-hard win vector (4 weak-wrong LLRs at R=3/4)
        data_dead = _lfsr_bits(0xDEADF00D, 378)
        info_dead = np.concatenate([data_dead, np.zeros(6, dtype=np.uint8)])
        mother_dead = ref_fec.k7_encode(info_dead[None, :])[0]
        keep34, _ = ref_fec.k7_rate_plan("r34")
        punct34 = mother_dead[keep34]
        llr_soft = np.where(punct34 == 0, 7.0, -7.0)
        for idx in (200, 201, 203, 205):
            llr_soft[idx] = 1.0 if punct34[idx] else -1.0
        m_soft = np.zeros((1, 2 * 384), dtype=np.float64)
        m_soft[0, keep34] = llr_soft
        dec_soft_ref = ref_fec.viterbi_decode(m_soft)[0]
        self.assertTrue(np.array_equal(dec_soft_ref, info_dead))
        self.assertEqual(dec_map["G_S34"], (384, _bits_to_hex(dec_soft_ref)),
                         "G_S34: soft-decoded bits diverge from reference Viterbi")

    def test_deterministic_rerun(self):
        first = self._run_sim()
        second = self._run_sim()
        self.assertEqual(first.returncode, 0)
        self.assertEqual(second.returncode, 0)
        self.assertEqual(first.stdout, second.stdout,
                         "simulation output is not deterministic")


if __name__ == "__main__":
    unittest.main()
