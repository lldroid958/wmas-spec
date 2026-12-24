#!/usr/bin/env python3
"""tb/test_cdc_reports.py -- unittest harness for tools/cdc_reports.tcl (Area 7).

Backlog: eco/BACKLOG.adoc Area 7 (batch Vivado report_cdc /
report_clock_interaction collection gate).  Baseline: main @ 52e17b3.

Runs the real Tcl script under plain tclsh with MOCKED Vivado commands
(open_checkpoint / get_clocks / report_cdc / report_clock_interaction) and
exercises success plus every failure path: wrong argc, missing/non-file
checkpoint, unusable output directory, missing Vivado commands, command
errors (errorInfo preserved), no clocks, missing/empty report outputs, and
stale pre-existing reports (refused, never overwritten).  A tclsh-free text
scan asserts the script never issues timing-exception commands.

Usage (from the repository root):
    python -m py_compile tb/test_cdc_reports.py
    python -m unittest discover -s tb -p test_cdc_reports.py -v
    python tb/test_cdc_reports.py -v

Real (non-mocked) invocation of the script itself, with licensed Vivado and an
existing synthesized checkpoint:
    vivado -mode batch -source tools/cdc_reports.tcl -tclargs design.dcp reports
The resulting report_cdc.rpt / report_clock_interaction.rpt require MANUAL
review of critical/unsafe crossings; exit 0 is collection, never signoff.

Limitations:
    - Mocks validate the script's control flow and file handling only; they do
      not validate real Vivado report content, severity, or option compatibility.
    - tclsh-dependent tests are SKIPPED when no tclsh is found (set WMAS_TCLSH
      to an explicit interpreter path to enable them).
    - Loads no params/*.yaml; no numeric repo parameters are needed, so there
      are no YAML fallbacks (fallback_count == 0 by construction).
    - Read-only with respect to the repo: all scratch files live in per-test
      temporary directories.
"""
import os
import shutil
import subprocess
import tempfile
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, ".."))
SCRIPT = os.path.join(ROOT, "tools", "cdc_reports.tcl")

CDC_NAME = "report_cdc.rpt"
CLK_NAME = "report_clock_interaction.rpt"


def _find_tclsh():
    # ASSUMPTION: WMAS_TCLSH env override and tclsh86/tclsh85 candidate names
    # ASSUMPTION: are harness conventions, not repo-defined values.
    env = os.environ.get("WMAS_TCLSH")
    if env:
        return env
    for name in ("tclsh", "tclsh86", "tclsh85"):
        found = shutil.which(name)
        if found:
            return found
    return None


TCLSH = _find_tclsh()


def _tclpath(path):
    return os.path.abspath(path).replace("\\", "/")


def _mock_report_proc(name, marker, behavior):
    """Mock report_cdc / report_clock_interaction honoring -file <path>."""
    if behavior == "error":
        body = f'error "{marker}-FAIL"'
    elif behavior == "missing":
        body = 'return ""'
    else:
        write = f'puts $fh "{marker}"' if behavior == "write" else ""
        body = (
            "set i [lsearch -exact $args -file]\n"
            '    if {$i < 0} { error "MOCK: -file option missing" }\n'
            "    set p [lindex $args [expr {$i + 1}]]\n"
            "    set fh [open $p w]\n"
            f"    {write}\n"
            "    close $fh\n"
            '    return ""'
        )
    return f"proc {name} {{args}} {{\n    {body}\n}}\n"


def _mocks(open_body='puts "MOCK-OPEN $args"',
           clocks_body="return {clk_fabric clk_lvds}",
           cdc="write", clk="write"):
    return (
        f"proc open_checkpoint {{args}} {{ {open_body} }}\n"
        f"proc get_clocks {{args}} {{ {clocks_body} }}\n"
        + _mock_report_proc("report_cdc", "MOCK-CDC-REPORT", cdc)
        + _mock_report_proc("report_clock_interaction",
                            "MOCK-CLK-INTERACTION-REPORT", clk)
    )


@unittest.skipUnless(TCLSH, "tclsh not found; set WMAS_TCLSH to enable")
class CdcReportsTclTest(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory(prefix="wmas_cdc_")
        self.addCleanup(tmp.cleanup)
        self.work = tmp.name
        self.dcp = os.path.join(self.work, "design.dcp")
        with open(self.dcp, "w", encoding="utf-8") as fh:
            fh.write("MOCK CHECKPOINT PLACEHOLDER\n")
        self.outdir = os.path.join(self.work, "reports")
        self.cdc_path = os.path.join(self.outdir, CDC_NAME)
        self.clk_path = os.path.join(self.outdir, CLK_NAME)

    def run_tcl(self, argv=None, preamble=None):
        if argv is None:
            argv = [self.dcp, self.outdir]
        if preamble is None:
            preamble = _mocks()
        harness = os.path.join(self.work, "harness.tcl")
        # ASSUMPTION: temp-dir paths contain no Tcl brace characters, so
        # ASSUMPTION: brace quoting of argv elements is safe on all platforms.
        argv_tcl = " ".join("{" + _tclpath(a) + "}" for a in argv)
        with open(harness, "w", encoding="utf-8") as fh:
            fh.write(preamble)
            fh.write(f"set ::argv [list {argv_tcl}]\n")
            fh.write("source {" + _tclpath(SCRIPT) + "}\n")
        # ASSUMPTION: 60 s per-run timeout is generous for a mocked tclsh run.
        return subprocess.run([TCLSH, harness], capture_output=True,
                              text=True, timeout=60)

    def assert_failed(self, proc, *stderr_fragments):
        self.assertNotEqual(proc.returncode, 0,
                            f"expected failure\nstdout:\n{proc.stdout}\n"
                            f"stderr:\n{proc.stderr}")
        for frag in stderr_fragments:
            self.assertIn(frag, proc.stderr)

    # ---- success -----------------------------------------------------------
    def test_success_fresh_reports_and_no_signoff_claim(self):
        proc = self.run_tcl()
        self.assertEqual(proc.returncode, 0, proc.stderr)
        with open(self.cdc_path, encoding="utf-8") as fh:
            self.assertIn("MOCK-CDC-REPORT", fh.read())
        with open(self.clk_path, encoding="utf-8") as fh:
            self.assertIn("MOCK-CLK-INTERACTION-REPORT", fh.read())
        self.assertIn("2 clock(s)", proc.stdout)
        self.assertIn("NOT CDC/RDC signoff", proc.stdout)
        self.assertIn("Manually review", proc.stdout)

    # ---- invalid inputs ----------------------------------------------------
    def test_wrong_argc(self):
        for argv in ([], [self.dcp], [self.dcp, self.outdir, "extra"]):
            proc = self.run_tcl(argv=argv)
            self.assert_failed(proc, "expected exactly 2 arguments", "usage:")

    def test_missing_checkpoint(self):
        proc = self.run_tcl(argv=[os.path.join(self.work, "nope.dcp"),
                                  self.outdir])
        self.assert_failed(proc, "checkpoint not found")

    def test_checkpoint_is_directory(self):
        proc = self.run_tcl(argv=[self.work, self.outdir])
        self.assert_failed(proc, "not a regular file")

    def test_outdir_is_existing_file(self):
        with open(self.outdir, "w", encoding="utf-8") as fh:
            fh.write("not a directory\n")
        proc = self.run_tcl()
        self.assert_failed(proc, "not a directory")

    def test_outdir_mkdir_fails(self):
        # Parent of the output directory is a regular file -> file mkdir errors.
        proc = self.run_tcl(argv=[self.dcp,
                                  os.path.join(self.dcp, "reports")])
        self.assert_failed(proc, "create output directory", "while executing")

    def test_missing_vivado_commands(self):
        proc = self.run_tcl(preamble="")
        self.assert_failed(proc, "Vivado", "open_checkpoint")

    # ---- command errors (diagnostics preserved) -----------------------------
    def test_open_checkpoint_error_preserves_errorinfo(self):
        proc = self.run_tcl(preamble=_mocks(
            open_body='error "MOCK-OPEN-FAIL corrupt dcp"'))
        self.assert_failed(proc, "open_checkpoint", "MOCK-OPEN-FAIL",
                           "while executing")
        self.assertFalse(os.path.exists(self.cdc_path))
        self.assertFalse(os.path.exists(self.clk_path))

    def test_no_clocks_defined(self):
        proc = self.run_tcl(preamble=_mocks(clocks_body="return {}"))
        self.assert_failed(proc, "no clocks defined")
        self.assertFalse(os.path.exists(self.cdc_path))

    def test_get_clocks_error(self):
        proc = self.run_tcl(preamble=_mocks(
            clocks_body='error "MOCK-GETCLK-FAIL"'))
        self.assert_failed(proc, "get_clocks", "MOCK-GETCLK-FAIL",
                           "while executing")

    def test_report_cdc_error_aborts_before_interaction(self):
        proc = self.run_tcl(preamble=_mocks(cdc="error"))
        self.assert_failed(proc, "report_cdc", "MOCK-CDC-REPORT-FAIL",
                           "while executing")
        self.assertFalse(os.path.exists(self.clk_path))

    def test_report_clock_interaction_error(self):
        proc = self.run_tcl(preamble=_mocks(clk="error"))
        self.assert_failed(proc, "report_clock_interaction",
                           "MOCK-CLK-INTERACTION-REPORT-FAIL",
                           "while executing")
        self.assertTrue(os.path.isfile(self.cdc_path))

    # ---- missing / empty outputs despite command success ---------------------
    def test_report_cdc_missing_output(self):
        proc = self.run_tcl(preamble=_mocks(cdc="missing"))
        self.assert_failed(proc, "produced no file")

    def test_report_cdc_empty_output_kept_for_inspection(self):
        proc = self.run_tcl(preamble=_mocks(cdc="empty"))
        self.assert_failed(proc, "empty")
        self.assertTrue(os.path.isfile(self.cdc_path))
        self.assertEqual(os.path.getsize(self.cdc_path), 0)

    def test_report_clock_interaction_missing_output(self):
        proc = self.run_tcl(preamble=_mocks(clk="missing"))
        self.assert_failed(proc, "produced no file")

    def test_report_clock_interaction_empty_output(self):
        proc = self.run_tcl(preamble=_mocks(clk="empty"))
        self.assert_failed(proc, "empty")
        self.assertEqual(os.path.getsize(self.clk_path), 0)

    # ---- stale reports: refused before the checkpoint is even opened ---------
    def test_stale_cdc_report_refused_and_preserved(self):
        os.makedirs(self.outdir)
        with open(self.cdc_path, "w", encoding="utf-8") as fh:
            fh.write("STALE-CDC-CONTENT\n")
        proc = self.run_tcl()
        self.assert_failed(proc, "stale report already exists")
        with open(self.cdc_path, encoding="utf-8") as fh:
            self.assertEqual(fh.read(), "STALE-CDC-CONTENT\n")
        self.assertNotIn("MOCK-OPEN", proc.stdout)
        self.assertFalse(os.path.exists(self.clk_path))

    def test_stale_clock_interaction_report_refused(self):
        os.makedirs(self.outdir)
        with open(self.clk_path, "w", encoding="utf-8") as fh:
            fh.write("STALE-CLK-CONTENT\n")
        proc = self.run_tcl()
        self.assert_failed(proc, "stale report already exists")
        with open(self.clk_path, encoding="utf-8") as fh:
            self.assertEqual(fh.read(), "STALE-CLK-CONTENT\n")
        self.assertNotIn("MOCK-OPEN", proc.stdout)
        self.assertFalse(os.path.exists(self.cdc_path))


class CdcReportsScriptScanTest(unittest.TestCase):
    """tclsh-free guard: the collector must never issue timing exceptions."""

    def test_no_timing_exception_commands(self):
        with open(SCRIPT, encoding="utf-8") as fh:
            lines = fh.readlines()
        # ASSUMPTION: '#' appears in this script only in comments (true for
        # ASSUMPTION: the delivered file), so splitting on '#' isolates code.
        code = "\n".join(line.split("#", 1)[0] for line in lines)
        for cmd in ("set_false_path", "set_clock_groups", "set_max_delay",
                    "set_min_delay", "set_multicycle_path"):
            self.assertNotIn(cmd, code,
                             f"collector must not issue timing exception {cmd}")


if __name__ == "__main__":
    unittest.main()
