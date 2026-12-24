#!/usr/bin/env python3
"""Task 40 (eco/BACKLOG.adoc Area 7): unittest wrapper for stream
backpressure through clock pauses (rtl/cdc_stream around rtl/cdc_fifo).

Compiles rtl/cdc_fifo.sv + rtl/cdc_stream.sv + tb/tb_stream_stall.sv with
Icarus Verilog in a temporary directory, runs vvp, and requires exit code 0
AND the success marker line ``STREAM_STALL_TEST_PASS`` in stdout.  The bench
is self-checking: tagged-sample ordered scoreboard, sustained sink-stall
fill with source hold and poison, head stability every stalled read cycle,
reader-clock pause/resume (under stall and during flowing traffic),
writer-clock pause/resume during flowing traffic with drain-to-empty and no
phantom transfers, frozen-output checks across pause windows, bounded
resumed throughput, wraparound, and queued flush / local reset with both
clocks running and staggered write-first release.  This wrapper adds
unrelated-clock sweeps in both speed orders.

Usage (from repository root):
    python -m py_compile tb/test_stream_stall.py
    python -m unittest discover -s tb -p test_stream_stall.py -v
    # equivalent manual flow:
    iverilog -g2012 -s tb_stream_stall -o stream_stall.vvp \
        rtl/cdc_fifo.sv rtl/cdc_stream.sv tb/tb_stream_stall.sv
    vvp stream_stall.vvp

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
    limit; the bench has its own 10 ms sim-time watchdog.

Unverified items (stated explicitly): zero-delay functional simulation only
— no metastability or bus-skew injection, no real clock-gating cell
behavior, no pause/resume timing closure, no reset-bridge verification, and
no illegal-dimension rejection check here (covered by tb/test_cdc_stream.py
for the same RTL).  Simulation and mocks do not establish hardware timing
or CDC signoff.  The wrapper does not modify any repo file and writes only
inside temporary directories.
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
BENCH = os.path.join(ROOT, "tb", "tb_stream_stall.sv")
MARKER = "STREAM_STALL_TEST_PASS"
TIMEOUT_S = 120

# ASSUMPTION: (rd_period_ns, rd_phase_ns, seed) sweep matrix; see docstring.
CONFIGS = (
    (7, 3, 40),     # read faster than write (unrelated ratio 10/7)
    (17, 3, 40),    # read slower than write (unrelated ratio 17/10)
    (10, 0, 40),    # equal rate, aligned edges
    (10, 3, 40),    # equal rate, mesochronous offset
    (10, 5, 40),    # equal rate, different offset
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


class TestStreamStall(unittest.TestCase):
    """Compile-and-run wrapper; all artifacts live in temporary directories."""

    @classmethod
    def setUpClass(cls):
        for path in (RTL_FIFO, RTL_STREAM, BENCH):
            if not os.path.isfile(path):
                raise FileNotFoundError(f"missing deliverable: {path}")
        if not _tools_available():
            raise unittest.SkipTest(
                "iverilog/vvp not found on PATH; install Icarus Verilog to "
                "run the stream stall bench (skipped, NOT passed)")

    def _compile_main(self, work):
        vvp = os.path.join(work, "stream_stall.vvp")
        rc, out = _run(["iverilog", "-g2012", "-s", "tb_stream_stall",
                        "-o", vvp, RTL_FIFO, RTL_STREAM, BENCH], work)
        self.assertEqual(rc, 0, f"iverilog compile failed:\n{out}")
        return vvp

    def _run_config(self, rd_period, rd_phase, seed):
        with tempfile.TemporaryDirectory(prefix="stream_stall_") as work:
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
        """Both speed orders, offsets, seeds; stalls, pauses, flush, reset."""
        for rd_period, rd_phase, seed in CONFIGS:
            with self.subTest(rd_period=rd_period, rd_phase=rd_phase, seed=seed):
                self._run_config(rd_period, rd_phase, seed)

    def test_default_plusargs(self):
        """Manual integrator flow: vvp with no plusargs must also pass."""
        with tempfile.TemporaryDirectory(prefix="stream_stall_default_") as work:
            vvp = self._compile_main(work)
            rc, out = _run(["vvp", vvp], work)
            self.assertEqual(rc, 0, f"vvp (default plusargs) failed:\n{out}")
            self.assertIn(MARKER, out,
                          f"success marker missing (default plusargs):\n{out}")


if __name__ == "__main__":
    unittest.main(verbosity=2)
