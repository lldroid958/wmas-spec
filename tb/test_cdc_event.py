# =============================================================================
# tb/test_cdc_event.py — unittest wrapper for the standalone cdc_event bench
#   (Area 7 single-event CDC toggle bridge, Task 32).
#
# Unlike the repo's cocotb-based tb/test_*_rtl.py files, the Task 32 brief
# mandates a standalone SystemVerilog bench compiled with iverilog and run
# with vvp; this wrapper performs that flow in a temporary directory and
# checks the bench success marker. No vendor libraries; stdlib only.
#
# Run (from repo root):
#   python -m py_compile tb/test_cdc_event.py
#   python -m unittest discover -s tb -p test_cdc_event.py -v
# Requires iverilog and vvp on PATH. No params/*.yaml are loaded (the bridge
# is event-only and parameterized solely by SYNC_STAGES), so there is no
# parameter fallback path (fallback_count == 0 by construction).
#
# ASSUMPTION: iverilog/vvp subprocess timeouts (300 s compile, 120 s run) are
#   TB choices, not repo values.
# ASSUMPTION: expected per-config accept totals (1 + 40 + 10 + 1 = 52) mirror
#   the stimulus counts in tb/tb_cdc_event.sv.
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
TB = ROOT / "tb" / "tb_cdc_event.sv"
MARKER = "CDC_EVENT_TB_PASS"
# ASSUMPTION: subprocess timeouts are TB choices, not repo values.
COMPILE_TIMEOUT_S = 300
RUN_TIMEOUT_S = 120


class TestCdcEvent(unittest.TestCase):
    def setUp(self):
        self.iverilog = shutil.which("iverilog")
        self.vvp = shutil.which("vvp")
        if not self.iverilog or not self.vvp:
            self.skipTest("iverilog/vvp not found on PATH")
        self.assertTrue(RTL.is_file(), f"missing {RTL}")
        self.assertTrue(TB.is_file(), f"missing {TB}")

    def test_cdc_event_bench(self):
        with tempfile.TemporaryDirectory() as td:
            vvp_file = os.path.join(td, "cdc_event.vvp")
            comp = subprocess.run(
                [self.iverilog, "-g2012", "-s", "tb_cdc_event",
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
            # ASSUMPTION: per-config totals mirror tb/tb_cdc_event.sv stimulus.
            for c in (0, 1):
                self.assertIn(f"CFG{c} PASS", run.stdout)


if __name__ == "__main__":
    unittest.main()
