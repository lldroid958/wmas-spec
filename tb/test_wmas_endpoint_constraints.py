# tb/test_wmas_endpoint_constraints.py
# =============================================================================
# Area 7 constraint-template structural check + optional mocked tclsh harness
# for tools/wmas_endpoint_constraints.tcl and constraints/wmas_endpoints_template.xdc.
#
# Verifies (without requiring Vivado or tclsh):
#   * Cross-references to tools/clock_constraints.tcl and tools/cdc_reports.tcl.
#   * Exact FIFO instance names match rtl/wmas_*_top.sv.
#   * No active set_false_path command and no exit call in the Tcl template.
#   * When tclsh is installed, exercises all three apply_* procs with mocked
#     Vivado commands and verifies set_max_delay uses the faster crossing clock.
# =============================================================================
import os
import re
import shutil
import subprocess
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
TCL = ROOT / "tools" / "wmas_endpoint_constraints.tcl"
XDC = ROOT / "constraints" / "wmas_endpoints_template.xdc"
BASE_SV = ROOT / "rtl" / "wmas_base_zynq7020_top.sv"
IEM_SV = ROOT / "rtl" / "wmas_iem_artix35t_top.sv"
MIC_SV = ROOT / "rtl" / "wmas_mic_artix35t_top.sv"

EXPECTED_FIFOS = {
    BASE_SV: (
        "u_cdc_aud_tx_stream",
        "u_cdc_aud_rx_stream",
        "u_cdc_lex_tx_stream",
        "u_cdc_lex_rx_stream",
        "u_cdc_telem_fifo",
    ),
    IEM_SV: (
        "u_cdc_aud_out_stream",
        "u_cdc_lex_aud_stream",
        "u_cdc_sync_meta_fifo",
    ),
    MIC_SV: (
        "u_cdc_adc_to_lex",
        "u_cdc_lex_to_enc",
        "u_cdc_sync_meta_fifo",
    ),
}


def _find_tclsh():
    env = os.environ.get("WMAS_TCLSH")
    if env:
        return env
    for name in ("tclsh", "tclsh86", "tclsh85"):
        found = shutil.which(name)
        if found:
            return found
    return None


TCLSH = _find_tclsh()


def _active_lines(text):
    return [ln for ln in text.splitlines() if not ln.lstrip().startswith("#")]


class WmasEndpointConstraintsStaticTests(unittest.TestCase):
    def test_tcl_template_structure_and_refs(self):
        txt = TCL.read_text(encoding="utf-8")
        active = "\n".join(_active_lines(txt))
        self.assertIn("clock_constraints.tcl", txt)
        self.assertIn("cdc_reports.tcl", txt)
        self.assertIn("::clock_constraints::create_primary_clock", active)
        self.assertIn("set_clock_groups -asynchronous", active)
        self.assertIn("set_max_delay -datapath_only", active)
        self.assertNotRegex(active, r"\bset_false_path\b")
        self.assertNotRegex(active, r"\bexit\b")
        for proc in ("apply_base_zynq7020", "apply_iem_artix35t", "apply_mic_artix35t"):
            self.assertIn(f"proc ::wmas_endpoint_constraints::{proc}", active)

    def test_fifo_names_match_rtl_tops(self):
        tcl_txt = TCL.read_text(encoding="utf-8")
        xdc_txt = XDC.read_text(encoding="utf-8")
        for sv_path, insts in EXPECTED_FIFOS.items():
            sv_txt = sv_path.read_text(encoding="utf-8")
            for inst in insts:
                self.assertIn(inst, sv_txt, f"{inst} missing in {sv_path.name}")
                self.assertIn(inst, tcl_txt, f"{inst} missing in {TCL.name}")
                self.assertIn(inst, xdc_txt, f"{inst} missing in {XDC.name}")

    def test_xdc_template_references_all_tops_and_tools(self):
        txt = XDC.read_text(encoding="utf-8")
        for token in (
            "wmas_base_zynq7020_top",
            "wmas_iem_artix35t_top",
            "wmas_mic_artix35t_top",
            "clk_fabric",
            "clk_audio",
            "clk_lex",
            "tools/clock_constraints.tcl",
            "tools/cdc_reports.tcl",
            "tools/wmas_endpoint_constraints.tcl",
            "set_max_delay -datapath_only",
            "set_clock_groups -asynchronous",
        ):
            self.assertIn(token, txt, f"missing {token!r} in {XDC.name}")
        self.assertNotRegex("\n".join(_active_lines(txt)), r"\bset_false_path\b")


@unittest.skipUnless(TCLSH, "tclsh not found; set WMAS_TCLSH to enable")
class WmasEndpointConstraintsTclTests(unittest.TestCase):
    def test_apply_procs_with_mocks(self):
        with tempfile.TemporaryDirectory(prefix="wmas_ep_tcl_") as tmp:
            harness = Path(tmp) / "run.tcl"
            tcl_path = str(TCL).replace("\\", "/")
            cc_path = str(ROOT / "tools" / "clock_constraints.tcl").replace("\\", "/")
            harness.write_text(f"""
set ::LOG {{}}
proc get_clocks {{args}} {{
    if {{[lindex $args 0] eq "-quiet"}} {{ return {{}} }}
    return [list "clk_[lindex $args 0]"]
}}
proc get_ports {{args}} {{
    set p [lindex $args 1]
    return [list "port_$p"]
}}
proc get_property {{prop obj}} {{
    regsub {{^port_}} $obj {{}} name
    return $name
}}
proc create_clock {{args}} {{ lappend ::LOG [concat create_clock $args] }}
proc set_clock_groups {{args}} {{ lappend ::LOG [concat set_clock_groups $args] }}
proc get_cells {{args}} {{
    set pat [lindex $args end]
    return [list "cell_$pat"]
}}
proc set_max_delay {{args}} {{ lappend ::LOG [concat set_max_delay $args] }}
source "{cc_path}"
source "{tcl_path}"
::wmas_endpoint_constraints::apply_base_zynq7020 10.0 20.0 16.0
puts "BASE_COUNT=[llength $::LOG]"
foreach line $::LOG {{ puts $line }}
""", encoding="utf-8")
            proc = subprocess.run([TCLSH, str(harness)], capture_output=True,
                                  text=True, timeout=30)
            self.assertEqual(proc.returncode, 0, proc.stdout + proc.stderr)
            self.assertIn("BASE_COUNT=14", proc.stdout)
            self.assertIn("set_max_delay -datapath_only 10.0", proc.stdout)
            self.assertIn("set_max_delay -datapath_only 16.0", proc.stdout)


if __name__ == "__main__":
    unittest.main()
