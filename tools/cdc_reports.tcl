# =============================================================================
# tools/cdc_reports.tcl -- Vivado batch CDC report collector
# Backlog: eco/BACKLOG.adoc Area 7 (FPGA Top-Level CDC/RDC Analysis & Timing
# Constraints Gate, Post-M2 / Pre-Bitstream).  Baseline: main @ 52e17b3.
#
# Usage (real invocation, from the repository root, with a licensed Vivado and
# an existing SYNTHESIZED design checkpoint):
#
#   vivado -mode batch -source tools/cdc_reports.tcl -tclargs design.dcp reports
#
#   argv(0) = path to an existing synthesized checkpoint (.dcp)
#   argv(1) = output directory (created if absent; must be a directory if present)
#
# Behavior:
#   - Opens the checkpoint, verifies at least one clock exists (get_clocks).
#   - Writes report_cdc -details and report_clock_interaction into two separate
#     FRESH files in the output directory.
#   - Fails (exit 1, diagnostics on stderr) on: wrong argument count, missing /
#     non-file / unreadable checkpoint, unusable output directory, pre-existing
#     (stale) report files, missing Vivado commands, any Tcl command error
#     (errorInfo preserved), and missing or empty report outputs.
#   - Exit 0 means COLLECTION ONLY.  It is NOT CDC/RDC signoff.  A human must
#     manually review the reports and resolve all critical/unsafe crossings
#     (Area 7) before bitstream generation or PCB bring-up firmware.
#
# Limitations:
#   - Batch only: the script calls exit and will terminate an interactive
#     Vivado session if sourced there.
#   - Read-only with respect to the design: it never adds timing exceptions
#     (no set_false_path / set_clock_groups / set_max_delay / set_multicycle_path)
#     and never creates or modifies clocks or constraints.  Authoring the .xdc
#     clock constraints is separate Area 7 work.
#   - It does not parse or grade report severity; command success is never
#     treated as signoff.  Commercial static CDC/RDC lint is out of scope.
#   - Loads no params/*.yaml (no repo numeric parameters are needed), so there
#     are no YAML fallbacks (fallback_count == 0 by construction).
#   - Testable under plain tclsh: tb/test_cdc_reports.py sources this file with
#     mocked open_checkpoint / get_clocks / report_cdc / report_clock_interaction.
#
# ASSUMPTION: report file names report_cdc.rpt / report_clock_interaction.rpt
# ASSUMPTION: are a design choice; Area 7 fixes the commands, not the file names.
# ASSUMPTION: stale-report policy is refuse-to-overwrite (fail if either output
# ASSUMPTION: file already exists) rather than delete-and-regenerate, so an old
# ASSUMPTION: report can never be silently mistaken for a fresh one.
# ASSUMPTION: report_clock_interaction -delay_type min_max is chosen so both
# ASSUMPTION: min and max delay interaction paths are visible for manual review;
# ASSUMPTION: Area 7 does not fix a delay_type.
# ASSUMPTION: report_cdc -details and report_clock_interaction -delay_type are
# ASSUMPTION: supported by the target Vivado (2019.1-era and later); not verified
# ASSUMPTION: against a specific installed version in this task.
# ASSUMPTION: exit code convention is 0 = collected, 1 = any failure; Vivado
# ASSUMPTION: batch propagates the Tcl exit code.
# =============================================================================

namespace eval ::cdc_reports {
    variable USAGE "vivado -mode batch -source tools/cdc_reports.tcl -tclargs <design.dcp> <reports_dir>"
    variable CDC_NAME "report_cdc.rpt"
    variable CLK_NAME "report_clock_interaction.rpt"
    variable REVIEW_NOTICE [join [list \
        "CDC-REPORTS NOTICE: collection succeeded. This is NOT CDC/RDC signoff." \
        "Manually review the CDC report for critical/unsafe crossings and the" \
        "clock-interaction report for unsafe/asynchronous clock pairs, and resolve" \
        "all findings before bitstream generation (eco/BACKLOG.adoc Area 7)." \
        "No timing exceptions were added by this script."] "\n"]
}

proc ::cdc_reports::fail {msg} {
    puts stderr "CDC-REPORTS ERROR: $msg"
    exit 1
}

# Run one stage; on error preserve the message AND the full Tcl errorInfo.
proc ::cdc_reports::run_stage {stage body} {
    if {[catch {uplevel 1 $body} msg opts]} {
        puts stderr "CDC-REPORTS ERROR: stage '$stage' failed: $msg"
        if {[dict exists $opts -errorinfo]} {
            puts stderr "CDC-REPORTS DIAGNOSTIC: [dict get $opts -errorinfo]"
        }
        exit 1
    }
    return $msg
}

# A report command returning success is not enough: the file must exist and be
# non-empty.  Empty/partial files are kept on disk for inspection.
proc ::cdc_reports::verify_fresh_output {path} {
    if {![file exists $path]} {
        fail "report command returned success but produced no file: $path"
    }
    if {[file size $path] == 0} {
        fail "report file is empty: $path (kept for inspection)"
    }
}

proc ::cdc_reports::main {argv} {
    if {[llength $argv] != 2} {
        puts stderr "CDC-REPORTS ERROR: expected exactly 2 arguments, got [llength $argv]"
        puts stderr "usage: $::cdc_reports::USAGE"
        exit 1
    }
    lassign $argv dcp outdir

    if {![file exists $dcp]} { fail "checkpoint not found: $dcp" }
    if {![file isfile $dcp]} { fail "checkpoint is not a regular file: $dcp" }
    if {![file readable $dcp]} { fail "checkpoint is not readable: $dcp" }

    if {[file exists $outdir]} {
        if {![file isdirectory $outdir]} {
            fail "output path exists and is not a directory: $outdir"
        }
    } else {
        run_stage "create output directory" [list file mkdir $outdir]
    }

    set cdc_path [file join $outdir $::cdc_reports::CDC_NAME]
    set clk_path [file join $outdir $::cdc_reports::CLK_NAME]
    foreach p [list $cdc_path $clk_path] {
        if {[file exists $p]} {
            fail "stale report already exists: $p (use a fresh output directory; existing reports are never overwritten)"
        }
    }

    foreach cmd {open_checkpoint get_clocks report_cdc report_clock_interaction} {
        if {[info commands $cmd] eq ""} {
            fail "Vivado command '$cmd' is not available; run under Vivado: $::cdc_reports::USAGE"
        }
    }

    run_stage "open_checkpoint" [list open_checkpoint $dcp]

    set clocks [run_stage "get_clocks" [list get_clocks -quiet *]]
    if {[llength $clocks] == 0} {
        fail "no clocks defined in $dcp; create_clock/create_generated_clock constraints are required before CDC analysis (Area 7)"
    }

    run_stage "report_cdc" [list report_cdc -details -file $cdc_path]
    verify_fresh_output $cdc_path

    run_stage "report_clock_interaction" \
        [list report_clock_interaction -delay_type min_max -file $clk_path]
    verify_fresh_output $clk_path

    puts "CDC-REPORTS: opened $dcp ([llength $clocks] clock(s): [join $clocks {, }])"
    puts "CDC-REPORTS: wrote $cdc_path"
    puts "CDC-REPORTS: wrote $clk_path"
    puts $::cdc_reports::REVIEW_NOTICE
    exit 0
}

# Auto-run when sourced by Vivado batch (-tclargs populates ::argv) or by the
# tclsh test harness (which sets ::argv before sourcing).
::cdc_reports::main $::argv
