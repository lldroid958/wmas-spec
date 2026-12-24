# =============================================================================
# tb/test_event_pause.py — unittest wrapper for the standalone cdc_event
#   clock-pause bench (Area 7 single-event CDC toggle bridge, Task 39).
#
# Mirrors tb/test_cdc_event.py: compiles rtl/cdc_event.sv together with
# tb/tb_event_pause.sv using iverilog in a temporary build directory, runs
# vvp, and checks exit status plus the bench success marker. Stdlib only;
# no vendor libraries.
#
# Run (from repo root):
#   python -m py_compile tb/test_event_pause.py
#   python -m unittest discover -s tb -p test_event_pause.py -v
# Requires iverilog and vvp on PATH (test is skipped if absent). No
# params/*.yaml are loaded (the bridge is event-only and parameterized solely
# by SYNC_STAGES), so there is no parameter fallback path
# (fallback_count == 0 by construction).
#
# ASSUMPTION: iverilog/vvp subprocess timeouts (300 s compile, 120 s run) are
#   TB choices, not repo values.
# ASSUMPTION: per-config coverage expectations (24 paused-cycle observations
#   per scenario, 2 clock restarts) mirror tb/tb_event_pause.sv.
#
# Unverified items: this flow is simulation-only. It cannot establish
#   hardware signoff: metastability behavior, ASYNC_REG placement, real
#   clock-gating cell behavior, and silicon timing are not verified here.
#   The bench models pauses as ideal glitch-free clock freezes; physical
#   clock gating must be implemented by the integrator.
# =============================================================================
import os
import shutil
import subprocess
import tempfile
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
RTL = ROOT / "rtl" / "cdc_event.sv"
TB = ROOT / "tb" / "tb_event_pause.sv"
MARKER = "EVENT_PAUSE_TB_PASS"
# ASSUMPTION: subprocess timeouts are TB choices, not repo values.
COMPILE_TIMEOUT_S = 300
RUN_TIMEOUT_S = 120
# ASSUMPTION: coverage expectations mirror tb/tb_event_pause.sv (TB choices).
PAUSE_OBS = 24
RESTARTS = 2


class TestEventPause(unittest.TestCase):
    def setUp(self):
        self.iverilog = shutil.which("iverilog")
        self.vvp = shutil.which("vvp")
        if not self.iverilog or not self.vvp:
            self.skipTest("iverilog/vvp not found on PATH")
        self.assertTrue(RTL.is_file(), f"missing {RTL}")
        self.assertTrue(TB.is_file(), f"missing {TB}")

    def test_event_pause_bench(self):
        with tempfile.TemporaryDirectory() as td:
            vvp_file = os.path.join(td, "event_pause.vvp")
            comp = subprocess.run(
                [self.iverilog, "-g2012", "-s", "tb_event_pause",
                 "-o", vvp_file, str(RTL), str(TB)],
                cwd=td, capture_output=True, text=True,
                timeout=COMPILE_TIMEOUT_S,
            )
            self.assertEqual(
                comp.returncode, 0,
                f"iverilog failed:\n{comp.stdout}\n{comp.stderr}",
            )
            run = subprocess.run(
                [self.vvp, vvp_file],
                cwd=td, capture_output=True, text=True,
                timeout=RUN_TIMEOUT_S,
            )
            self.assertEqual(
                run.returncode, 0,
                f"vvp failed:\n{run.stdout}\n{run.stderr}",
            )
            self.assertIn(
                MARKER, run.stdout,
                f"success marker {MARKER!r} missing:\n{run.stdout}\n{run.stderr}",
            )
            # ASSUMPTION: per-config coverage lines mirror the bench stimulus.
            for c in (0, 1):
                self.assertIn(
                    f"CFG{c} PASS (faster_dst={1 if c == 0 else 0}) "
                    f"cov: pause_dst_obs={PAUSE_OBS} "
                    f"pause_src_obs={PAUSE_OBS} restarts={RESTARTS}",
                    run.stdout,
                    f"cfg{c} coverage line missing:\n{run.stdout}\n{run.stderr}",
                )


if __name__ == "__main__":
    unittest.main()
