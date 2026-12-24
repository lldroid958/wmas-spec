#!/usr/bin/env python3
"""Task 33 (eco/BACKLOG.adoc Area 7): unittest wrapper for the dual-clock FIFO.

Compiles rtl/cdc_fifo.sv + tb/tb_cdc_fifo.sv with Icarus Verilog in a
temporary directory, runs vvp, and requires exit code 0 AND the success
marker line ``CDC_FIFO_TEST_PASS`` in stdout.  The bench itself is
self-checking (scoreboard order, wraparound, simultaneous traffic, full and
empty protection, backpressure head-hold, mid-transfer flush with staggered
restart and no phantom transfers); this wrapper adds clock-ratio sweeps and
illegal-dimension rejection checks.

Usage (from repository root):
    python -m py_compile tb/test_cdc_fifo.py
    python -m unittest discover -s tb -p test_cdc_fifo.py -v
    # equivalent manual flow:
    iverilog -g2012 -s tb_cdc_fifo -o cdc_fifo.vvp rtl/cdc_fifo.sv tb/tb_cdc_fifo.sv
    vvp cdc_fifo.vvp

Requires ``iverilog`` and ``vvp`` on PATH (Icarus Verilog, -g2012).  If they
are absent the simulation tests SKIP with an explicit message (never a
silent pass).  stdlib only; no vendor libraries; no params/*.yaml is loaded
(no YAML is needed for this task, so there are no parameter fallbacks at
all).

# ASSUMPTION: clock sweeps rd_period in {7, 10, 17} ns against the bench's
    10 ns write clock cover faster / equal / slower destinations; the repo
    fixes no CDC bench clock ratio.
# ASSUMPTION: rd_phase = 3 ns exercises a mesochronous offset; 0 and 5 ns are
    also run for the equal-rate case.
# ASSUMPTION: 120 s subprocess timeout is a host-speed guard, not a design
    limit; the bench has its own 5 ms sim-time watchdog.
# ASSUMPTION: illegal-dimension wrappers use DEPTH 12 (non-power-of-two),
    DEPTH 1 (below minimum), DATA_W 0; the legal boundary DEPTH 2 must run
    cleanly.  Rejection is observed as nonzero vvp exit + "illegal" in the
    output (cdc_fifo.sv $fatal at time 0).

Limitations: zero-delay functional simulation only (no metastability or
bus-skew injection — Area 7 physical signoff covers that); the wrapper does
not modify any repo file and writes only inside temporary directories.
"""
from __future__ import annotations

import os
import shutil
import subprocess
import tempfile
import unittest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
RTL = os.path.join(ROOT, "rtl", "cdc_fifo.sv")
BENCH = os.path.join(ROOT, "tb", "tb_cdc_fifo.sv")
MARKER = "CDC_FIFO_TEST_PASS"
TIMEOUT_S = 120

# ASSUMPTION: (rd_period_ns, rd_phase_ns, seed) sweep matrix; see module docstring.
CONFIGS = (
    (7, 3, 33),     # faster destination
    (17, 3, 33),    # slower destination
    (10, 0, 33),    # equal rate, aligned edges
    (10, 3, 33),    # equal rate, mesochronous offset
    (10, 5, 33),    # equal rate, different offset
    (17, 9, 99),    # slower destination, different seed/offset
)


def _tools_available():
    return shutil.which("iverilog") is not None and shutil.which("vvp") is not None


def _run(cmd, cwd):
    proc = subprocess.run(cmd, cwd=cwd, stdout=subprocess.PIPE,
                          stderr=subprocess.STDOUT, timeout=TIMEOUT_S)
    out = proc.stdout.decode("utf-8", errors="replace")
    return proc.returncode, out


class TestCdcFifo(unittest.TestCase):
    """Compile-and-run wrapper; all artifacts live in temporary directories."""

    @classmethod
    def setUpClass(cls):
        if not os.path.isfile(RTL):
            raise FileNotFoundError(f"missing deliverable: {RTL}")
        if not os.path.isfile(BENCH):
            raise FileNotFoundError(f"missing deliverable: {BENCH}")
        if not _tools_available():
            raise unittest.SkipTest(
                "iverilog/vvp not found on PATH; install Icarus Verilog to "
                "run the CDC FIFO bench (skipped, NOT passed)")

    def _compile_main(self, work):
        vvp = os.path.join(work, "cdc_fifo.vvp")
        rc, out = _run(["iverilog", "-g2012", "-s", "tb_cdc_fifo",
                        "-o", vvp, RTL, BENCH], work)
        self.assertEqual(rc, 0, f"iverilog compile failed:\n{out}")
        return vvp

    def _run_config(self, rd_period, rd_phase, seed):
        with tempfile.TemporaryDirectory(prefix="cdc_fifo_") as work:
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
        """Faster/equal/slower destinations, offsets, sustained + idle traffic."""
        for rd_period, rd_phase, seed in CONFIGS:
            with self.subTest(rd_period=rd_period, rd_phase=rd_phase, seed=seed):
                self._run_config(rd_period, rd_phase, seed)

    def _run_wrapper(self, data_w, depth, expect_reject):
        """Compile a minimal top around cdc_fifo and run it to time 0+.

        expect_reject=True requires nonzero exit and 'illegal' in the output
        (the module's $fatal dimension guard); False requires a clean run.
        """
        with tempfile.TemporaryDirectory(prefix="cdc_fifo_dim_") as work:
            top = os.path.join(work, "dim_top.sv")
            with open(top, "w", encoding="utf-8") as f:
                f.write(
                    "`timescale 1ns/1ps\n"
                    "module dim_top;\n"
                    f"  cdc_fifo #(.DATA_W({data_w}), .DEPTH({depth})) u_dut (\n"
                    "      .w_clk(1'b0), .w_rst_n(1'b1), .w_flush(1'b0),\n"
                    "      .w_en(1'b0), .w_data({DATA_W{1'b0}}), .w_full(),\n"
                    "      .r_clk(1'b0), .r_rst_n(1'b1), .r_flush(1'b0),\n"
                    "      .r_en(1'b0), .r_data(), .r_empty());\n"
                    "  initial begin #1; $display(\"DIM_TOP_DONE\"); $finish; end\n"
                    "endmodule\n".replace("{DATA_W{1'b0}}",
                                         f"{{{data_w}{{1'b0}}}}")
                    if data_w > 0 else
                    "`timescale 1ns/1ps\n"
                    "module dim_top;\n"
                    f"  cdc_fifo #(.DATA_W({data_w}), .DEPTH({depth})) u_dut (\n"
                    "      .w_clk(1'b0), .w_rst_n(1'b1), .w_flush(1'b0),\n"
                    "      .w_en(1'b0), .w_data(1'b0), .w_full(),\n"
                    "      .r_clk(1'b0), .r_rst_n(1'b1), .r_flush(1'b0),\n"
                    "      .r_en(1'b0), .r_data(), .r_empty());\n"
                    "  initial begin #1; $display(\"DIM_TOP_DONE\"); $finish; end\n"
                    "endmodule\n")
            vvp = os.path.join(work, "dim_top.vvp")
            rc, out = _run(["iverilog", "-g2012", "-s", "dim_top",
                            "-o", vvp, RTL, top], work)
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

    def test_illegal_dimensions_rejected(self):
        """Non-power-of-two, below-minimum depth and zero width must $fatal."""
        for data_w, depth in ((24, 12), (24, 1), (0, 16)):
            with self.subTest(data_w=data_w, depth=depth):
                self._run_wrapper(data_w, depth, expect_reject=True)

    def test_legal_minimal_depth(self):
        """DEPTH=2 (smallest legal power of two) elaborates and runs clean."""
        self._run_wrapper(24, 2, expect_reject=False)


if __name__ == "__main__":
    unittest.main(verbosity=2)
