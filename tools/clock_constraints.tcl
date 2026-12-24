# =============================================================================
# tools/clock_constraints.tcl -- Vivado primary/generated clock constraint helper
# Backlog: eco/BACKLOG.adoc Area 7 (FPGA Top-Level CDC/RDC Analysis & Timing
# Constraints Gate, Post-M2 / Pre-Bitstream).  Baseline: main @ e8eb106.
#
# SOURCE-ONLY helper: sourcing this file defines procs in ::clock_constraints
# and performs NO actions (no clocks created, no exit, no side effects), so it
# is safe to source under plain tclsh or inside an interactive/batch Vivado
# session.  The caller then invokes the procs with EXACT design names.
#
# API (all values caller-supplied; there are no board defaults):
#
#   ::clock_constraints::create_primary_clock clock_name port_name period_ns
#       -> create_clock -name $clock_name -period $period_ns <resolved port>
#
#   ::clock_constraints::create_generated_clock clock_name source_pin \
#                                               target_pin multiply divide
#       -> create_generated_clock -name $clock_name -source <resolved pin> \
#              -multiply_by $multiply -divide_by $divide <resolved pin>
#
# Validation performed BEFORE any constraint is applied:
#   - Names must be non-empty, contain no whitespace, not start with '-', and
#     contain no '*' or '?' wildcards. Clock names exclude brackets and
#     backslashes. For ports and pins, pass bracket characters as escaped
#     literals (e.g. data\[0\]); the resolved object's NAME property must equal
#     the caller's literal name, so unintended glob expansion is rejected.
#   - period_ns must be a positive finite number (ns).  multiply and divide
#     must be positive integers in canonical decimal form (no sign, no leading
#     zeros); both are always passed explicitly to create_generated_clock.
#   - The clock name must not already exist (get_clocks).
#   - Port/pin patterns must match exactly one object (get_ports / get_pins
#     -quiet); missing and ambiguous matches are rejected.
#   - Required Vivado commands must exist (checked per call, not at source).
#
# Error behavior: validation failures raise Tcl errors prefixed
# "CLOCK-CONSTRAINTS ERROR:".  Vivado tool errors are NOT caught: the original
# message and full errorInfo propagate to the caller unchanged.  This file
# never calls exit and never issues timing exceptions or clock grouping
# (no set_false_path / set_clock_groups / set_max_delay / set_min_delay /
# set_multicycle_path); those are separate Area 7 authoring decisions.
#
# Limitations:
#   - Constraint creation only.  Success is NOT timing, CDC or RDC signoff;
#     Area 7 report_cdc / report_clock_interaction review is still required.
#   - Master-clock selection for generated clocks is left to Vivado's source
#     pin inference; if several master clocks reach the source pin, Vivado's
#     error propagates and the caller must disambiguate the design or extend
#     the constraint explicitly.  No -master_clock default is guessed here.
#   - Loads no params/*.yaml (all numbers are caller-supplied), so there are
#     no YAML fallbacks (fallback_count == 0 by construction).
#   - Testable under plain tclsh: tb/test_clock_constraints.py sources this
#     file with mocked get_ports / get_pins / get_clocks / get_property /
#     create_clock / create_generated_clock.
#
# ASSUMPTION: proc names, argument order and the ::clock_constraints namespace
# ASSUMPTION: are a design choice for this task; Area 7 fixes the Vivado
# ASSUMPTION: commands, not a Tcl API.
# ASSUMPTION: rejecting '*' and '?' outright (even escaped) and rejecting
# ASSUMPTION: whitespace / leading '-' in names is a conservative input policy,
# ASSUMPTION: not a Vivado requirement.
# ASSUMPTION: canonical-decimal positive integers (^[1-9][0-9]*$) avoid Tcl
# ASSUMPTION: octal/leading-zero ambiguity; '1' must be passed explicitly when
# ASSUMPTION: no multiplication or division is wanted.
# ASSUMPTION: passing both -multiply_by and -divide_by to create_generated_clock
# ASSUMPTION: (effective ratio multiply/divide) is supported by the target
# ASSUMPTION: Vivado; not verified against a specific installed version here.
# ASSUMPTION: get_property NAME is available on port/pin/clock objects in the
# ASSUMPTION: target Vivado and returns the object's literal hierarchical name.
#
# Commented example (illustrative only; nothing here runs at source time):
#   source tools/clock_constraints.tcl
#   # ASSUMPTION: all names and numbers below are illustrative example values,
#   # ASSUMPTION: not repo parameters and not board defaults.
#   ::clock_constraints::create_primary_clock clk_main sys_clk_p 25.0
#   ::clock_constraints::create_generated_clock clk_audio \
#       u_mmcm/CLKIN1 u_mmcm/CLKOUT0 1 2
#   # Bus-index pins must escape brackets so the match stays literal:
#   ::clock_constraints::create_primary_clock clk_bus {data\[0\]} 8.0
# =============================================================================

namespace eval ::clock_constraints {}

# Strip backslash escapes so an escaped literal pattern (data\[0\]) can be
# compared against the object's actual NAME property (data[0]).
proc ::clock_constraints::_literal_name {name} {
    regsub -all {\\(.)} $name {\1} literal
    return $literal
}

proc ::clock_constraints::_check_name {what name} {
    if {$name eq ""} {
        error "CLOCK-CONSTRAINTS ERROR: $what must be a non-empty string"
    }
    if {[regexp {\s} $name]} {
        error "CLOCK-CONSTRAINTS ERROR: $what must not contain whitespace: '$name'"
    }
    if {[string index $name 0] eq "-"} {
        error "CLOCK-CONSTRAINTS ERROR: $what must not start with '-': '$name'"
    }
    if {$what eq "clock name" && [regexp {[\[\]\\]} $name]} {
        error "CLOCK-CONSTRAINTS ERROR: clock name cannot include brackets or backslashes"
    }
    if {[regexp {[*?]} $name]} {
        error "CLOCK-CONSTRAINTS ERROR: $what must not contain '*' or '?' wildcards: '$name'"
    }
}

proc ::clock_constraints::_check_period {period} {
    if {![string is double -strict $period]} {
        error "CLOCK-CONSTRAINTS ERROR: period_ns must be a number in ns, got '$period'"
    }
    # string is double may admit Inf/NaN spellings on some Tcl builds; the
    # numeric range check below rejects them regardless.
    if {!($period > 0.0) || !($period < Inf)} {
        error "CLOCK-CONSTRAINTS ERROR: period_ns must be positive and finite, got '$period'"
    }
}

proc ::clock_constraints::_check_pos_int {what value} {
    if {![regexp {^[1-9][0-9]*$} $value]} {
        error "CLOCK-CONSTRAINTS ERROR: $what must be a positive integer (canonical decimal, no sign or leading zeros), got '$value'"
    }
}

proc ::clock_constraints::_require_commands {args} {
    foreach cmd $args {
        if {[info commands ::$cmd] eq ""} {
            error "CLOCK-CONSTRAINTS ERROR: Vivado command '$cmd' is not available; source and call this file inside Vivado"
        }
    }
}

# Reject a clock name that already exists.  Only exact literal-name matches
# count as duplicates; glob-expanded near matches do not rename anything.
proc ::clock_constraints::_require_new_clock_name {name} {
    set want [_literal_name $name]
    foreach clk [get_clocks -quiet $name] {
        if {[get_property NAME $clk] eq $want} {
            error "CLOCK-CONSTRAINTS ERROR: clock name '$name' already exists; duplicate clock names are rejected"
        }
    }
}

# Resolve a pattern to exactly one object whose NAME equals the literal input.
# Tool errors from $getter / get_property are deliberately NOT caught.
proc ::clock_constraints::_resolve_unique {getter kind pattern} {
    set objs [$getter -quiet $pattern]
    if {[llength $objs] == 0} {
        error "CLOCK-CONSTRAINTS ERROR: no $kind matches '$pattern'"
    }
    if {[llength $objs] > 1} {
        error "CLOCK-CONSTRAINTS ERROR: ambiguous $kind pattern '$pattern' matched [llength $objs] objects: [join $objs {, }]"
    }
    set obj [lindex $objs 0]
    set actual [get_property NAME $obj]
    if {$actual ne [_literal_name $pattern]} {
        error "CLOCK-CONSTRAINTS ERROR: $kind pattern '$pattern' expanded to '$actual'; wildcard expansion is not allowed"
    }
    return $obj
}

proc ::clock_constraints::create_primary_clock {clock_name port_name period_ns} {
    _check_name "clock name" $clock_name
    _check_name "port name" $port_name
    _check_period $period_ns
    _require_commands get_clocks get_ports get_property create_clock
    _require_new_clock_name $clock_name
    set port [_resolve_unique get_ports port $port_name]
    return [create_clock -name $clock_name -period $period_ns $port]
}

proc ::clock_constraints::create_generated_clock {clock_name source_pin target_pin multiply divide} {
    _check_name "clock name" $clock_name
    _check_name "source pin name" $source_pin
    _check_name "target pin name" $target_pin
    _check_pos_int multiply $multiply
    _check_pos_int divide $divide
    _require_commands get_clocks get_pins get_property create_generated_clock
    _require_new_clock_name $clock_name
    set src [_resolve_unique get_pins "source pin" $source_pin]
    set tgt [_resolve_unique get_pins "target pin" $target_pin]
    return [::create_generated_clock -name $clock_name -source $src \
                -multiply_by $multiply -divide_by $divide $tgt]
}
