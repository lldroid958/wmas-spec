#!/usr/bin/env python3
"""tb/test_clock_constraints.py -- unittest harness for tools/clock_constraints.tcl.

Backlog: eco/BACKLOG.adoc Area 7 (create_clock / create_generated_clock
constraint authoring helper).  Baseline: main @ e8eb106.

Runs the real Tcl script under plain tclsh with MOCKED Vivado commands
(get_ports / get_pins / get_clocks / get_property / create_clock /
create_generated_clock) and exercises success plus every failure path:
source-only guarantee (sourcing defines procs, issues no calls), precise
argument lists and call order, invalid names / periods / multipliers /
dividers, duplicate clock names, missing and ambiguous matches, wildcard
expansion rejection, escaped literal bus-pin names, missing Vivado commands,
and tool-error propagation (message and errorInfo preserved, nothing applied
after a failed lookup).  A tclsh-free text scan asserts the helper never
issues timing exceptions, never groups clocks and never calls exit.

Usage (from the repository root):
    python -m py_compile tb/test_clock_constraints.py
    python -m unittest discover -s tb -p test_clock_constraints.py -v
    python tb/test_clock_constraints.py -v

Real (non-mocked) usage, inside a licensed Vivado session with a loaded design:
    source tools/clock_constraints.tcl
    ::clock_constraints::create_primary_clock <name> <port> <period_ns>
Constraint creation is never timing/CDC/RDC signoff (Area 7 review remains).

Limitations:
    - Mocks validate the helper's control flow and argument passing only; they
      do not validate real Vivado option compatibility or object semantics.
    - tclsh-dependent tests are SKIPPED when no tclsh is found (set WMAS_TCLSH
      to an explicit interpreter path to enable them).
    - Loads no params/*.yaml; all numbers are caller-supplied test values, so
      there are no YAML fallbacks (fallback_count == 0 by construction).
    - Read-only with respect to the repo: all scratch files live in per-test
      temporary directories.
"""
import os
import re
import shutil
import subprocess
import tempfile
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, ".."))
SCRIPT = os.path.join(ROOT, "tools", "clock_constraints.tcl")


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


def _tcl_dict(mapping):
    return " ".join("{" + k + "} {" + v + "}" for k, v in mapping.items())


# ASSUMPTION: all mock design object names below (sys_clk_p, u_mmcm/CLKIN1,
# ASSUMPTION: data0, ...) are invented test fixtures, not repo design names.
DEFAULT_PORTS = {
    "sys_clk_p": "port_sys_clk_p",
    "sys_clk_n": "port_sys_clk_n",
    "data0": "port_data0",
    "data[0]": "port_data_bus0",
}
DEFAULT_PINS = {
    "u_mmcm/CLKIN1": "pin_clkin1",
    "u_mmcm/CLKOUT0": "pin_clkout0",
    "u_mmcm/CLKOUT1": "pin_clkout1",
}
DEFAULT_CLOCKS = {
    "existing_clk": "clock_existing_clk",
}


def _lookup_body(command, var):
    """Mock get_ports/get_pins/get_clocks: record call, glob-match database."""
    return (
        f"_record {command} {{*}}$args\n"
        '    if {[llength $args] != 2 || [lindex $args 0] ne "-quiet"} {\n'
        f'        error "MOCK: {command} expected exactly -quiet <pattern>"\n'
        "    }\n"
        "    set hits {}\n"
        f"    foreach {{name token}} ${var} {{\n"
        '        if {[string match [lindex $args 1] $name]} {\n'
        "            lappend hits $token\n"
        "        }\n"
        "    }\n"
        "    return $hits"
    )


def _mocks(ports=None, pins=None, clocks=None, bodies=None, omit=()):
    ports = DEFAULT_PORTS if ports is None else ports
    pins = DEFAULT_PINS if pins is None else pins
    clocks = DEFAULT_CLOCKS if clocks is None else clocks
    names = {}
    for mapping in (ports, pins, clocks):
        for name, token in mapping.items():
            names[token] = name
    default_bodies = {
        "get_ports": _lookup_body("get_ports", "::MOCK_PORTS"),
        "get_pins": _lookup_body("get_pins", "::MOCK_PINS"),
        "get_clocks": _lookup_body("get_clocks", "::MOCK_CLOCKS"),
        "get_property": (
            "_record get_property {*}$args\n"
            '    if {[lindex $args 0] ne "NAME"} {\n'
            '        error "MOCK: only NAME property is supported"\n'
            "    }\n"
            "    set obj [lindex $args 1]\n"
            "    if {![dict exists $::MOCK_NAMES $obj]} {\n"
            '        error "MOCK: unknown object $obj"\n'
            "    }\n"
            "    return [dict get $::MOCK_NAMES $obj]"
        ),
        "create_clock": (
            "_record create_clock {*}$args\n"
            "    return CREATED_CLOCK"
        ),
        "create_generated_clock": (
            "_record create_generated_clock {*}$args\n"
            "    return CREATED_GENERATED_CLOCK"
        ),
    }
    if bodies:
        default_bodies.update(bodies)
    parts = [
        "set ::CALLS {}\n",
        "proc _record {args} { lappend ::CALLS $args }\n",
        "set ::MOCK_PORTS {" + _tcl_dict(ports) + "}\n",
        "set ::MOCK_PINS {" + _tcl_dict(pins) + "}\n",
        "set ::MOCK_CLOCKS {" + _tcl_dict(clocks) + "}\n",
        "set ::MOCK_NAMES {" + _tcl_dict(names) + "}\n",
    ]
    for cmd, body in default_bodies.items():
        if cmd in omit:
            continue
        parts.append(f"proc {cmd} {{args}} {{\n    {body}\n}}\n")
    return "".join(parts)


@unittest.skipUnless(TCLSH, "tclsh not found; set WMAS_TCLSH to enable")
class ClockConstraintsTclTest(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory(prefix="wmas_clkcon_")
        self.addCleanup(tmp.cleanup)
        self.work = tmp.name
        self.calls_path = os.path.join(self.work, "calls.log")

    def run_tcl(self, call=None, preamble=None):
        """Source the real script, then run `call` (Tcl text) under catch.

        call=None only sources the script (source-only guarantee check).
        The recorded mock call log is dumped on success AND failure.
        """
        if preamble is None:
            preamble = _mocks()
        harness = os.path.join(self.work, "harness.tcl")
        # ASSUMPTION: temp-dir paths contain no Tcl brace characters, so
        # ASSUMPTION: brace quoting of paths is safe on all platforms.
        dump = (
            "proc _dump_calls {} {\n"
            "    set fh [open {" + _tclpath(self.calls_path) + "} w]\n"
            "    foreach c $::CALLS { puts $fh $c }\n"
            "    close $fh\n"
            "}\n"
        )
        with open(harness, "w", encoding="utf-8") as fh:
            fh.write(preamble)
            fh.write(dump)
            fh.write("source {" + _tclpath(SCRIPT) + "}\n")
            if call is None:
                fh.write("_dump_calls\n")
                fh.write('puts "SOURCED-OK"\n')
            else:
                fh.write("if {[catch {" + call + "} msg opts]} {\n")
                fh.write("    _dump_calls\n")
                fh.write("    puts stderr $msg\n")
                fh.write("    if {[dict exists $opts -errorinfo]} {\n")
                fh.write("        puts stderr [dict get $opts -errorinfo]\n")
                fh.write("    }\n")
                fh.write("    exit 1\n")
                fh.write("}\n")
                fh.write("_dump_calls\n")
                fh.write('puts "CALL-OK"\n')
        # ASSUMPTION: 60 s per-run timeout is generous for a mocked tclsh run.
        return subprocess.run([TCLSH, harness], capture_output=True,
                              text=True, timeout=60)

    def calls(self):
        if not os.path.exists(self.calls_path):
            return []
        with open(self.calls_path, encoding="utf-8") as fh:
            return [line.rstrip("\n") for line in fh if line.strip()]

    def assert_ok(self, proc):
        self.assertEqual(proc.returncode, 0,
                         f"expected success\nstdout:\n{proc.stdout}\n"
                         f"stderr:\n{proc.stderr}")
        self.assertIn("CALL-OK", proc.stdout)

    def assert_failed(self, proc, *stderr_fragments):
        self.assertNotEqual(proc.returncode, 0,
                            f"expected failure\nstdout:\n{proc.stdout}\n"
                            f"stderr:\n{proc.stderr}")
        for frag in stderr_fragments:
            self.assertIn(frag, proc.stderr)

    def assert_no_constraint_applied(self):
        for line in self.calls():
            self.assertFalse(line.startswith("create_clock"), line)
            self.assertFalse(line.startswith("create_generated_clock"), line)

    # ---- source-only guarantee ----------------------------------------------
    def test_source_only_no_calls_no_exit(self):
        proc = self.run_tcl(call=None)
        self.assertEqual(proc.returncode, 0, proc.stderr)
        self.assertIn("SOURCED-OK", proc.stdout)
        self.assertEqual(self.calls(), [])

    # ---- success: precise calls and order ------------------------------------
    def test_primary_success_precise_calls(self):
        proc = self.run_tcl(
            "::clock_constraints::create_primary_clock clk_main sys_clk_p 25.0")
        self.assert_ok(proc)
        self.assertEqual(self.calls(), [
            "get_clocks -quiet clk_main",
            "get_ports -quiet sys_clk_p",
            "get_property NAME port_sys_clk_p",
            "create_clock -name clk_main -period 25.0 port_sys_clk_p",
        ])

    def test_generated_success_precise_calls(self):
        proc = self.run_tcl(
            "::clock_constraints::create_generated_clock clk_audio "
            "u_mmcm/CLKIN1 u_mmcm/CLKOUT0 1 2")
        self.assert_ok(proc)
        self.assertEqual(self.calls(), [
            "get_clocks -quiet clk_audio",
            "get_pins -quiet u_mmcm/CLKIN1",
            "get_property NAME pin_clkin1",
            "get_pins -quiet u_mmcm/CLKOUT0",
            "get_property NAME pin_clkout0",
            "create_generated_clock -name clk_audio -source pin_clkin1 "
            "-multiply_by 1 -divide_by 2 pin_clkout0",
        ])

    def test_generated_multiply_only_ratio_explicit(self):
        proc = self.run_tcl(
            "::clock_constraints::create_generated_clock clk_x2 "
            "u_mmcm/CLKIN1 u_mmcm/CLKOUT1 3 1")
        self.assert_ok(proc)
        self.assertEqual(self.calls()[-1],
                         "create_generated_clock -name clk_x2 "
                         "-source pin_clkin1 -multiply_by 3 -divide_by 1 "
                         "pin_clkout1")

    def test_primary_escaped_bus_pin_literal_match(self):
        proc = self.run_tcl(
            "::clock_constraints::create_primary_clock clk_bus {data\\[0\\]} 8.0")
        self.assert_ok(proc)
        self.assertEqual(self.calls()[-1],
                         "create_clock -name clk_bus -period 8.0 port_data_bus0")

    # ---- invalid inputs: nothing applied -------------------------------------
    def test_invalid_clock_names(self):
        for name in ("{}", "{bad name}", "{-clk}", "{clk*}", "{clk?}", "{clk[1]}"):
            proc = self.run_tcl(
                "::clock_constraints::create_primary_clock "
                + name + " sys_clk_p 25.0")
            self.assert_failed(proc, "CLOCK-CONSTRAINTS ERROR", "clock name")
            self.assert_no_constraint_applied()

    def test_invalid_port_names(self):
        for port in ("{}", "{sys clk}", "{-sys_clk_p}", "{sys*}", "{sys_clk_?}"):
            proc = self.run_tcl(
                "::clock_constraints::create_primary_clock clk_main "
                + port + " 25.0")
            self.assert_failed(proc, "CLOCK-CONSTRAINTS ERROR", "port name")
            self.assert_no_constraint_applied()

    def test_invalid_periods(self):
        for period in ("0", "-10.0", "abc", "1e", "{10 20}", "Inf", "-Inf",
                       "NaN", "{}"):
            proc = self.run_tcl(
                "::clock_constraints::create_primary_clock clk_main "
                "sys_clk_p " + period)
            self.assert_failed(proc, "CLOCK-CONSTRAINTS ERROR", "period_ns")
            self.assert_no_constraint_applied()

    def test_invalid_multiply_divide(self):
        for bad in ("0", "-1", "2.5", "abc", "01", "{1 2}", "+2", "{}"):
            for pos in ("multiply", "divide"):
                m, d = (bad, "2") if pos == "multiply" else ("1", bad)
                proc = self.run_tcl(
                    "::clock_constraints::create_generated_clock clk_gen "
                    f"u_mmcm/CLKIN1 u_mmcm/CLKOUT0 {m} {d}")
                self.assert_failed(proc, "CLOCK-CONSTRAINTS ERROR", pos)
                self.assert_no_constraint_applied()

    def test_wrong_argc(self):
        for call in (
            "::clock_constraints::create_primary_clock clk_main sys_clk_p",
            "::clock_constraints::create_primary_clock a b 1.0 extra",
            "::clock_constraints::create_generated_clock a b c 1",
            "::clock_constraints::create_generated_clock a b c 1 2 extra",
        ):
            proc = self.run_tcl(call)
            self.assert_failed(proc, "wrong # args")
            self.assert_no_constraint_applied()

    # ---- duplicate clock names ------------------------------------------------
    def test_duplicate_clock_name_primary(self):
        proc = self.run_tcl(
            "::clock_constraints::create_primary_clock existing_clk "
            "sys_clk_p 25.0")
        self.assert_failed(proc, "already exists", "duplicate")
        self.assert_no_constraint_applied()
        self.assertNotIn("get_ports -quiet sys_clk_p", self.calls())

    def test_duplicate_clock_name_generated(self):
        proc = self.run_tcl(
            "::clock_constraints::create_generated_clock existing_clk "
            "u_mmcm/CLKIN1 u_mmcm/CLKOUT0 1 2")
        self.assert_failed(proc, "already exists", "duplicate")
        self.assert_no_constraint_applied()

    # ---- missing / ambiguous / expanded matches -------------------------------
    def test_missing_port(self):
        proc = self.run_tcl(
            "::clock_constraints::create_primary_clock clk_main no_such_port 25.0")
        self.assert_failed(proc, "no port matches", "no_such_port")
        self.assert_no_constraint_applied()

    def test_missing_source_pin(self):
        proc = self.run_tcl(
            "::clock_constraints::create_generated_clock clk_gen "
            "u_mmcm/NOPE u_mmcm/CLKOUT0 1 2")
        self.assert_failed(proc, "no source pin matches")
        self.assert_no_constraint_applied()

    def test_missing_target_pin_aborts_before_create(self):
        proc = self.run_tcl(
            "::clock_constraints::create_generated_clock clk_gen "
            "u_mmcm/CLKIN1 u_mmcm/NOPE 1 2")
        self.assert_failed(proc, "no target pin matches")
        self.assert_no_constraint_applied()
        self.assertIn("get_pins -quiet u_mmcm/CLKIN1", self.calls())

    def test_ambiguous_pin_match(self):
        pins = dict(DEFAULT_PINS)
        pins["u_mmcm/CLKOUT0_DUP"] = "pin_clkout0_dup"
        proc = self.run_tcl(
            "::clock_constraints::create_generated_clock clk_gen "
            "{u_mmcm/CLKOUT0*} u_mmcm/CLKOUT0 1 2",
            preamble=_mocks(pins=pins))
        # '*' is rejected as a name before any lookup happens.
        self.assert_failed(proc, "wildcards")
        self.assert_no_constraint_applied()

    def test_ambiguous_match_via_bracket_class(self):
        # bus[01] is a legal-looking name but a glob class matching two pins.
        pins = {"bus0": "pin_b0", "bus1": "pin_b1",
                "u_mmcm/CLKIN1": "pin_clkin1"}
        proc = self.run_tcl(
            "::clock_constraints::create_generated_clock clk_gen "
            "{bus[01]} u_mmcm/CLKIN1 1 2",
            preamble=_mocks(pins=pins))
        self.assert_failed(proc, "ambiguous", "2 objects")
        self.assert_no_constraint_applied()

    def test_wildcard_expansion_rejected_by_name_check(self):
        # Unescaped data[0] globs to port data0; NAME mismatch must reject it.
        proc = self.run_tcl(
            "::clock_constraints::create_primary_clock clk_bus {data[0]} 8.0")
        self.assert_failed(proc, "expanded to", "wildcard expansion")
        self.assert_no_constraint_applied()

    # ---- missing Vivado commands ----------------------------------------------
    def test_missing_create_clock_command(self):
        proc = self.run_tcl(
            "::clock_constraints::create_primary_clock clk_main sys_clk_p 25.0",
            preamble=_mocks(omit=("create_clock",)))
        self.assert_failed(proc, "Vivado command 'create_clock' is not available")
        self.assert_no_constraint_applied()

    def test_missing_create_generated_clock_command(self):
        proc = self.run_tcl(
            "::clock_constraints::create_generated_clock clk_gen "
            "u_mmcm/CLKIN1 u_mmcm/CLKOUT0 1 2",
            preamble=_mocks(omit=("create_generated_clock",)))
        self.assert_failed(proc, "create_generated_clock", "not available")
        self.assertEqual(self.calls(), [])

    def test_missing_get_pins_command(self):
        proc = self.run_tcl(
            "::clock_constraints::create_generated_clock clk_gen "
            "u_mmcm/CLKIN1 u_mmcm/CLKOUT0 1 2",
            preamble=_mocks(omit=("get_pins",)))
        self.assert_failed(proc, "Vivado command 'get_pins' is not available")
        self.assert_no_constraint_applied()

    # ---- tool errors propagate (message + errorInfo preserved) -----------------
    def test_get_ports_error_propagates(self):
        proc = self.run_tcl(
            "::clock_constraints::create_primary_clock clk_main sys_clk_p 25.0",
            preamble=_mocks(bodies={
                "get_ports": '_record get_ports {*}$args\n'
                             '    error "MOCK-GETPORTS-FAIL"'}))
        self.assert_failed(proc, "MOCK-GETPORTS-FAIL", "while executing")
        self.assert_no_constraint_applied()

    def test_get_clocks_error_propagates(self):
        proc = self.run_tcl(
            "::clock_constraints::create_primary_clock clk_main sys_clk_p 25.0",
            preamble=_mocks(bodies={
                "get_clocks": '_record get_clocks {*}$args\n'
                              '    error "MOCK-GETCLKS-FAIL"'}))
        self.assert_failed(proc, "MOCK-GETCLKS-FAIL", "while executing")
        self.assert_no_constraint_applied()

    def test_create_clock_error_propagates(self):
        proc = self.run_tcl(
            "::clock_constraints::create_primary_clock clk_main sys_clk_p 25.0",
            preamble=_mocks(bodies={
                "create_clock": '_record create_clock {*}$args\n'
                                '    error "MOCK-CREATECLK-FAIL bad period"'}))
        self.assert_failed(proc, "MOCK-CREATECLK-FAIL", "while executing",
                           "create_clock")

    def test_create_generated_clock_error_propagates(self):
        proc = self.run_tcl(
            "::clock_constraints::create_generated_clock clk_gen "
            "u_mmcm/CLKIN1 u_mmcm/CLKOUT0 1 2",
            preamble=_mocks(bodies={
                "create_generated_clock":
                    '_record create_generated_clock {*}$args\n'
                    '    error "MOCK-CREATEGEN-FAIL no master clock"'}))
        self.assert_failed(proc, "MOCK-CREATEGEN-FAIL", "while executing",
                           "create_generated_clock")


class ClockConstraintsScriptScanTest(unittest.TestCase):
    """tclsh-free guards: no timing exceptions, no grouping, no auto-run."""

    def setUp(self):
        with open(SCRIPT, encoding="utf-8") as fh:
            lines = fh.readlines()
        # ASSUMPTION: '#' appears in this script only in comments (true for
        # ASSUMPTION: the delivered file), so splitting on '#' isolates code.
        self.code = "\n".join(line.split("#", 1)[0] for line in lines)

    def test_no_timing_exception_or_grouping_commands(self):
        for cmd in ("set_false_path", "set_clock_groups", "set_max_delay",
                    "set_min_delay", "set_multicycle_path"):
            self.assertNotIn(cmd, self.code,
                             f"helper must not issue {cmd}")

    def test_no_exit_and_no_toplevel_autorun(self):
        self.assertIsNone(re.search(r"\bexit\b", self.code),
                          "source-only helper must never call exit")
        for line in self.code.splitlines():
            stripped = line.strip()
            if not stripped:
                continue
            self.assertTrue(
                stripped.startswith(("namespace ", "proc ", "}", "#"))
                or line.startswith((" ", "\t")),
                f"unexpected top-level statement: {line!r}")

    def test_only_expected_constraint_commands(self):
        self.assertIn("create_clock -name", self.code)
        self.assertIn("create_generated_clock -name", self.code)


if __name__ == "__main__":
    unittest.main()
