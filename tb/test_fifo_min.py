#!/usr/bin/env python3
"""Task 41 (eco/BACKLOG.adoc Area 7): unittest wrapper for the minimum-depth
FIFO boundary sweep (tb/tb_fifo_min.sv).

Compiles rtl/cdc_fifo.sv + tb/tb_fifo_min.sv with Icarus Verilog in a
temporary directory, runs vvp, and requires exit code 0 AND the success
marker line ``FIFO_MIN_TEST_PASS`` in stdout.  The bench itself is
self-checking against independent per-instance scoreboards: DEPTH=2 with
DATA_W=1 plus a tagged wider DATA_W=24 instance, repeated full/empty
transitions, rejected writes-while-full / reads-while-empty, pointer wraps
(>= 4 x DEPTH accepted words per instance per clock ratio), backpressure
head-hold, coordinated flush at each occupancy {0,1,2} with staggered
write-first release, no-phantom idle windows and fresh-restart traffic,
across read-clock ratios 6/10/16 ns vs the 10 ns write clock.

Usage (from repository root):
    python -m py_compile tb/test_fifo_min.py
    python -m unittest discover -s tb -p test_fifo_min.py -v
    # equivalent manual flow:
    iverilog -g2012 -s tb_fifo_min -o fifo_min.vvp rtl/cdc_fifo.sv tb/tb_fifo_min.sv
    vvp fifo_min.vvp

Requires ``iverilog`` and ``vvp`` on PATH (Icarus Verilog, -g2012).  If they
are absent the tests SKIP with an explicit message (never a silent pass).
stdlib only; no vendor libraries; no params/*.yaml is loaded — this task
needs no parameters, so there are zero parameter fallbacks (fallback_count
== 0 trivially: no YAML reader exists in this file at all).

# ASSUMPTION: 120 s subprocess timeout is a host-speed guard, not a design
    limit; the bench has its own 2 ms sim-time watchdog.
# ASSUMPTION: the marker's coverage fields (rejw/rejr/flushes) must be
    positive; flushes >= 6 corresponds to occupancy {0,1,2} x 2 instances
    at >= 1 clock ratio (the bench actually runs 3 ratios -> 18).
# ASSUMPTION: a second vvp run must produce an identical marker line; the
    bench uses no randomness, so determinism is a checkable property.

Unverified items (stated, not implied passes):
    * Zero-delay functional simulation only: no metastability, bus-skew or
      set_max_delay/set_bus_skew effects; Area 7 physical signoff in
      rtl/cdc_fifo.sv covers those.  Simulation cannot establish hardware
      signoff.
    * Illegal-dimension $fatal guards (DATA_W<1, DEPTH<2, non-power-of-two)
      are exercised by tb/test_cdc_fifo.py, not re-tested here.
    * Flush with a stopped clock is outside the documented contract and is
      not exercised by this wrapper.
    * This wrapper was delivered read-only; the commands above were NOT
      executed as part of delivery.  Integrator verification is required.

The wrapper does not modify any repo file and writes only inside temporary
directories.
"""
from __future__ import annotations

import os
import re
import shutil
import subprocess
import tempfile
import unittest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
RTL = os.path.join(ROOT, "rtl", "cdc_fifo.sv")
BENCH = os.path.join(ROOT, "tb", "tb_fifo_min.sv")
MARKER = "FIFO_MIN_TEST_PASS"
TIMEOUT_S = 120  # ASSUMPTION: host-speed guard, see module docstring.

_MARKER_RE = re.compile(
    r"FIFO_MIN_TEST_PASS writes=(\d+) reads=(\d+) discarded=(\d+) "
    r"rejw=(\d+) rejr=(\d+) flushes=(\d+)")


def _tools_available():
    return shutil.which("iverilog") is not None and shutil.which("vvp") is not None


def _run(cmd, cwd):
    proc = subprocess.run(cmd, cwd=cwd, stdout=subprocess.PIPE,
                          stderr=subprocess.STDOUT, timeout=TIMEOUT_S)
    out = proc.stdout.decode("utf-8", errors="replace")
    return proc.returncode, out


class TestFifoMin(unittest.TestCase):
    """Compile-and-run wrapper; all artifacts live in temporary directories."""

    @classmethod
    def setUpClass(cls):
        if not os.path.isfile(RTL):
            raise FileNotFoundError(f"missing repo source: {RTL}")
        if not os.path.isfile(BENCH):
            raise FileNotFoundError(f"missing deliverable: {BENCH}")
        if not _tools_available():
            raise unittest.SkipTest(
                "iverilog/vvp not found on PATH; install Icarus Verilog to "
                "run the minimum-depth FIFO bench (skipped, NOT passed)")

    def _compile(self, work):
        vvp = os.path.join(work, "fifo_min.vvp")
        rc, out = _run(["iverilog", "-g2012", "-s", "tb_fifo_min",
                        "-o", vvp, RTL, BENCH], work)
        self.assertEqual(rc, 0, f"iverilog compile failed:\n{out}")
        return vvp

    def _run_vvp(self, vvp, work):
        rc, out = _run(["vvp", vvp], work)
        self.assertEqual(rc, 0, f"vvp failed:\n{out}")
        self.assertIn(MARKER, out, f"success marker missing:\n{out}")
        self.assertNotIn("FATAL", out.upper().replace(MARKER, ""),
                         f"unexpected fatal in output:\n{out}")
        m = _MARKER_RE.search(out)
        self.assertIsNotNone(m, f"marker line malformed:\n{out}")
        return m

    def test_boundary_sweep(self):
        """DEPTH=2 narrow + tagged wider instance: full sweep, all ratios."""
        with tempfile.TemporaryDirectory(prefix="fifo_min_") as work:
            vvp = self._compile(work)
            m = self._run_vvp(vvp, work)
            writes, reads, discarded, rejw, rejr, flushes = map(int, m.groups())
            self.assertEqual(writes, reads + discarded,
                             "accepted-write accounting mismatch in marker")
            # ASSUMPTION: coverage floors, see module docstring.
            self.assertGreater(rejw, 0, "no rejected writes exercised")
            self.assertGreater(rejr, 0, "no rejected reads exercised")
            self.assertGreaterEqual(flushes, 6,
                                    "flush-at-each-occupancy coverage missing")
            self.assertGreaterEqual(writes, 2 * 4 * 2 * 3,
                                    "insufficient accepted writes for wrap "
                                    "coverage (2 instances x 4xDEPTH x 3 ratios)")

    def test_deterministic_rerun(self):
        """No randomness: a second run must print an identical marker line."""
        with tempfile.TemporaryDirectory(prefix="fifo_min_det_") as work:
            vvp = self._compile(work)
            m1 = self._run_vvp(vvp, work)
            m2 = self._run_vvp(vvp, work)
            self.assertEqual(m1.group(0), m2.group(0),
                             "non-deterministic bench output across runs")


if __name__ == "__main__":
    unittest.main(verbosity=2)
