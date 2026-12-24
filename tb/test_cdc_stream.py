#!/usr/bin/env python3
"""Task 36 (eco/BACKLOG.adoc Area 7): unittest wrapper for the ready/valid
stream adapter around the dual-clock FIFO.

Compiles rtl/cdc_fifo.sv + rtl/cdc_stream.sv + tb/tb_cdc_stream.sv with
Icarus Verilog in a temporary directory, runs vvp, and requires exit code 0
AND the success marker line ``CDC_STREAM_TEST_PASS`` in stdout.  The bench
itself is self-checking (ordered scoreboard, full/empty stalls with poison
words, wraparound, simultaneous traffic, backpressure head-hold, queued
flush and queued local reset with staggered restart and no phantom
transfers, always-on reset/flush handshake-suppression assertions); this
wrapper adds unrelated-clock sweeps in both speed orders and checks that
DATA_W / DEPTH are exposed through the adapter (legal combinations run
clean; illegal ones are rejected by the inherited cdc_fifo $fatal guards).

Usage (from repository root):
    python -m py_compile tb/test_cdc_stream.py
    python -m unittest discover -s tb -p test_cdc_stream.py -v
    # equivalent manual flow:
    iverilog -g2012 -s tb_cdc_stream -o cdc_stream.vvp \
        rtl/cdc_fifo.sv rtl/cdc_stream.sv tb/tb_cdc_stream.sv
    vvp cdc_stream.vvp

Requires ``iverilog`` and ``vvp`` on PATH (Icarus Verilog, -g2012).  If they
are absent the simulation tests SKIP with an explicit message (never a
silent pass).  stdlib only; no vendor libraries; no params/*.yaml is loaded
(no YAML is needed for this task, so there are no parameter fallbacks at
all).

# ASSUMPTION: clock sweeps rd_period in {7, 10, 17} ns against the bench's
    10 ns write clock cover read-faster / equal / read-slower (both speed
    orders, non-integer ratios); the repo fixes no CDC bench clock ratio.
# ASSUMPTION: rd_phase = 3 ns exercises a mesochronous offset; 0, 5 and 9 ns
    are also run for additional edge alignments.
# ASSUMPTION: 120 s subprocess timeout is a host-speed guard, not a design
    limit; the bench has its own 5 ms sim-time watchdog.
# ASSUMPTION: parameter-exposure wrappers use legal (8,2), (32,8), (1,4) and
    illegal (24,12) non-power-of-two, (24,1) below-minimum, (0,16) zero
    width; rejection is observed as nonzero vvp exit + "illegal" in the
    output (cdc_fifo.sv $fatal at time 0, propagated through cdc_stream).

Limitations: zero-delay functional simulation only (no metastability or
bus-skew injection — Area 7 physical signoff covers that); simulation and
mocks do not establish hardware timing or CDC signoff.  The wrapper does
not modify any repo file and writes only inside temporary directories.
"""
from __future__ import annotations

import os
import shutil
import subprocess
import tempfile
import unittest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
RTL_FIFO = os.path.join(ROOT, "rtl", "cdc_fifo.sv")
RTL_STREAM = os.path.join(ROOT, "rtl", "cdc_stream.sv")
BENCH = os.path.join(ROOT, "tb", "tb_cdc_stream.sv")
MARKER = "CDC_STREAM_TEST_PASS"
TIMEOUT_S = 120

# ASSUMPTION: (rd_period_ns, rd_phase_ns, seed) sweep matrix; see docstring.
CONFIGS = (
    (7, 3, 36),     # read faster than write (unrelated ratio 10/7)
    (17, 3, 36),    # read slower than write (unrelated ratio 17/10)
    (10, 0, 36),    # equal rate, aligned edges
    (10, 3, 36),    # equal rate, mesochronous offset
    (10, 5, 36),    # equal rate, different offset
    (7, 5, 99),     # read faster, different seed/offset
    (17, 9, 99),    # read slower, different seed/offset
)


def _tools_available():
    return shutil.which("iverilog") is not None and shutil.which("vvp") is not None


def _run(cmd, cwd):
    proc = subprocess.run(cmd, cwd=cwd, stdout=subprocess.PIPE,
                          stderr=subprocess.STDOUT, timeout=TIMEOUT_S)
    out = proc.stdout.decode("utf-8", errors="replace")
    return proc.returncode, out


class TestCdcStream(unittest.TestCase):
    """Compile-and-run wrapper; all artifacts live in temporary directories."""

    @classmethod
    def setUpClass(cls):
        for path in (RTL_FIFO, RTL_STREAM, BENCH):
            if not os.path.isfile(path):
                raise FileNotFoundError(f"missing deliverable: {path}")
        if not _tools_available():
            raise unittest.SkipTest(
                "iverilog/vvp not found on PATH; install Icarus Verilog to "
                "run the CDC stream bench (skipped, NOT passed)")

    def _compile_main(self, work):
        vvp = os.path.join(work, "cdc_stream.vvp")
        rc, out = _run(["iverilog", "-g2012", "-s", "tb_cdc_stream",
                        "-o", vvp, RTL_FIFO, RTL_STREAM, BENCH], work)
        self.assertEqual(rc, 0, f"iverilog compile failed:\n{out}")
        return vvp

    def _run_config(self, rd_period, rd_phase, seed):
        with tempfile.TemporaryDirectory(prefix="cdc_stream_") as work:
            vvp = self._compile_main(work)
            rc, out = _run(["vvp", vvp,
                            f"+rd_period={rd_period}",
                            f"+rd_phase={rd_phase}",
                            f"+seed={seed}"], work)
            self.assertEqual(rc, 0,
                             f"vvp failed (rd_period={rd_period}, "
                             f"rd_phase={rd_phase}, seed={seed}):\n{out}")
            self.assertIn(MARKER, out,
                          f"success marker missing (rd_period={rd_period}, "
                          f"rd_phase={rd_phase}):\n{out}")
            self.assertNotIn("FATAL", out.upper().replace(MARKER, ""),
                             f"unexpected fatal in output:\n{out}")

    def test_main_bench_clock_sweep(self):
        """Both speed orders, offsets, seeds; stalls, wraps, flush, reset."""
        for rd_period, rd_phase, seed in CONFIGS:
            with self.subTest(rd_period=rd_period, rd_phase=rd_phase, seed=seed):
                self._run_config(rd_period, rd_phase, seed)

    def _run_wrapper(self, data_w, depth, expect_reject):
        """Compile a minimal top around cdc_stream and run it to time 0+.

        expect_reject=True requires nonzero exit and 'illegal' in the output
        (the inherited cdc_fifo $fatal dimension guard, proving DATA_W and
        DEPTH propagate through the adapter); False requires a clean run.
        """
        with tempfile.TemporaryDirectory(prefix="cdc_stream_dim_") as work:
            top = os.path.join(work, "dim_top.sv")
            s_data = f"{{{data_w}{{1'b0}}}}" if data_w > 0 else "1'b0"
            with open(top, "w", encoding="utf-8") as f:
                f.write(
                    "`timescale 1ns/1ps\n"
                    "module dim_top;\n"
                    f"  cdc_stream #(.DATA_W({data_w}), .DEPTH({depth})) "
                    "u_dut (\n"
                    "      .w_clk(1'b0), .w_rst_n(1'b1), .w_flush(1'b0),\n"
                    f"      .s_valid(1'b0), .s_ready(), .s_data({s_data}),\n"
                    "      .r_clk(1'b0), .r_rst_n(1'b1), .r_flush(1'b0),\n"
                    "      .m_valid(), .m_ready(1'b0), .m_data());\n"
                    "  initial begin #1; $display(\"DIM_TOP_DONE\"); "
                    "$finish; end\n"
                    "endmodule\n")
            vvp = os.path.join(work, "dim_top.vvp")
            rc, out = _run(["iverilog", "-g2012", "-s", "dim_top",
                            "-o", vvp, RTL_FIFO, RTL_STREAM, top], work)
            self.assertEqual(rc, 0, f"dimension wrapper compile failed:\n{out}")
            rc, out = _run(["vvp", vvp], work)
            if expect_reject:
                self.assertNotEqual(rc, 0,
                                    f"illegal DATA_W={data_w} DEPTH={depth} "
                                    f"was NOT rejected:\n{out}")
                self.assertIn("illegal", out.lower(),
                              f"rejection message missing 'illegal':\n{out}")
            else:
                self.assertEqual(rc, 0,
                                 f"legal DATA_W={data_w} DEPTH={depth} "
                                 f"failed:\n{out}")
                self.assertIn("DIM_TOP_DONE", out)

    def test_legal_parameter_exposure(self):
        """DATA_W / DEPTH reach the FIFO: legal combinations run clean."""
        for data_w, depth in ((8, 2), (32, 8), (1, 4)):
            with self.subTest(data_w=data_w, depth=depth):
                self._run_wrapper(data_w, depth, expect_reject=False)

    def test_illegal_dimensions_rejected(self):
        """Non-power-of-two, below-minimum depth and zero width must $fatal."""
        for data_w, depth in ((24, 12), (24, 1), (0, 16)):
            with self.subTest(data_w=data_w, depth=depth):
                self._run_wrapper(data_w, depth, expect_reject=True)


if __name__ == "__main__":
    unittest.main(verbosity=2)
