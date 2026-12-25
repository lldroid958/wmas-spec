# =============================================================================
# tools/wmas_endpoint_constraints.tcl -- Area 7 pre-bitstream Vivado Tcl
# constraint template for the three WMAS unified FPGA endpoint tops:
#   * wmas_base_zynq7020_top  (1U Base Station, Zynq-7020)
#   * wmas_iem_artix35t_top   (IEM RX Beltpack, Artix-7 35T)
#   * wmas_mic_artix35t_top   (Handheld Mic TX, Artix-7 35T)
#
# SOURCE-ONLY template: sourcing defines procs in ::wmas_endpoint_constraints
# and executes NO actions (safe under plain tclsh or Vivado).
#
# Dependencies (reused, not duplicated):
#   * tools/clock_constraints.tcl -- primary clock validation/creation
#   * tools/cdc_reports.tcl       -- post-synth batch CDC/clock-interaction dump
#
# Batch report collection example (after synthesis with these constraints):
#   vivado -mode batch -source tools/cdc_reports.tcl -tclargs base_zynq7020.dcp reports/base
#   vivado -mode batch -source tools/cdc_reports.tcl -tclargs iem_artix35t.dcp  reports/iem
#   vivado -mode batch -source tools/cdc_reports.tcl -tclargs mic_artix35t.dcp  reports/mic
#
# ASSUMPTION: nominal periods are caller-supplied; no board/PLL defaults are
# ASSUMPTION: hardcoded here.  For reference only: a 40.000 MHz ref clock is
# ASSUMPTION: 25.000 ns, a folded 96.0 MHz fabric clock is 10.417 ns, and
# ASSUMPTION: clk_audio / clk_lex depend on the finalized M3-CLK-1 / LEX PHY.
# ASSUMPTION: set_clock_groups -asynchronous is placed here (top-level Area 7
# ASSUMPTION: authoring) while tools/clock_constraints.tcl stays exception-free.
# ASSUMPTION: Gray-pointer crossings inside cdc_fifo use
# ASSUMPTION: set_max_delay -datapath_only equal to ONE period of the faster
# ASSUMPTION: crossing clock (per rtl/cdc_fifo.sv header), NEVER blanket
# ASSUMPTION: set_false_path.
#
# Limitations:
#   - Template only; NOT CDC/RDC/timing signoff.  Manual review of
#     report_cdc.rpt and report_clock_interaction.rpt remains required before
#     bitstream generation (eco/BACKLOG.adoc Area 7).
#   - Does not assign FPGA package pins (LOC / IOSTANDARD) — pinouts remain
#     gated by Artix-7 35T / Zynq-7020 I/O bank review (Area 6).
#   - Loads no params/*.yaml (all numeric periods are caller-supplied).
# =============================================================================

namespace eval ::wmas_endpoint_constraints {
    variable BASE_FIFOS {
        {u_cdc_aud_tx_stream/u_fifo clk_audio  clk_fabric}
        {u_cdc_aud_rx_stream/u_fifo clk_fabric clk_audio}
        {u_cdc_lex_tx_stream/u_fifo clk_audio  clk_lex}
        {u_cdc_lex_rx_stream/u_fifo clk_lex    clk_audio}
        {u_cdc_telem_fifo           clk_fabric clk_lex}
    }
    variable IEM_FIFOS {
        {u_cdc_aud_out_stream/u_fifo clk_fabric clk_audio}
        {u_cdc_lex_aud_stream/u_fifo clk_audio  clk_lex}
        {u_cdc_sync_meta_fifo        clk_fabric clk_lex}
    }
    variable MIC_FIFOS {
        {u_cdc_adc_to_lex/u_fifo clk_audio  clk_lex}
        {u_cdc_lex_to_enc/u_fifo clk_lex    clk_fabric}
        {u_cdc_sync_meta_fifo    clk_fabric clk_lex}
    }
}

proc ::wmas_endpoint_constraints::_require_commands {args} {
    foreach cmd $args {
        if {[info commands ::$cmd] eq ""} {
            error "WMAS-CONSTRAINTS ERROR: Vivado command '$cmd' is not available"
        }
    }
}

proc ::wmas_endpoint_constraints::_min_period {a b} {
    return [expr {($a < $b) ? $a : $b}]
}

proc ::wmas_endpoint_constraints::_constrain_gray_fifo {fifo_path w_period r_period} {
    set fast_ns [_min_period $w_period $r_period]
    set suffix {(\[[0-9]+\])?$}
    set w_gray [get_cells -quiet -hier -regexp "^${fifo_path}/w_gray_reg${suffix}"]
    set rq1    [get_cells -quiet -hier -regexp "^${fifo_path}/rq1_wgray_reg${suffix}"]
    set r_gray [get_cells -quiet -hier -regexp "^${fifo_path}/r_gray_reg${suffix}"]
    set wq1    [get_cells -quiet -hier -regexp "^${fifo_path}/wq1_rgray_reg${suffix}"]
    if {[llength $w_gray] == 0 || [llength $rq1] == 0} {
        error "WMAS-CONSTRAINTS ERROR: missing w_gray/rq1_wgray cells under '$fifo_path'"
    }
    if {[llength $r_gray] == 0 || [llength $wq1] == 0} {
        error "WMAS-CONSTRAINTS ERROR: missing r_gray/wq1_rgray cells under '$fifo_path'"
    }
    # Gray pointers change at most one bit per increment: bound datapath skew
    # to one period of the faster clock (do NOT use set_false_path here).
    set_max_delay -datapath_only $fast_ns -from $w_gray -to $rq1
    set_max_delay -datapath_only $fast_ns -from $r_gray -to $wq1
}

proc ::wmas_endpoint_constraints::_apply_endpoint {label fifo_spec fab_ns aud_ns lex_ns} {
    if {[info commands ::clock_constraints::create_primary_clock] eq ""} {
        set script_dir [file dirname [info script]]
        source [file join $script_dir clock_constraints.tcl]
    }
    _require_commands set_clock_groups set_max_delay get_cells get_clocks

    ::clock_constraints::create_primary_clock clk_fabric clk_fabric $fab_ns
    ::clock_constraints::create_primary_clock clk_audio  clk_audio  $aud_ns
    ::clock_constraints::create_primary_clock clk_lex    clk_lex    $lex_ns

    set_clock_groups -asynchronous \
        -group [get_clocks clk_fabric] \
        -group [get_clocks clk_audio] \
        -group [get_clocks clk_lex]

    array set periods [list clk_fabric $fab_ns clk_audio $aud_ns clk_lex $lex_ns]
    foreach entry $fifo_spec {
        lassign $entry fifo_path w_clk r_clk
        _constrain_gray_fifo $fifo_path $periods($w_clk) $periods($r_clk)
    }

    puts "WMAS-CONSTRAINTS: applied template constraints for $label."
    puts "WMAS-CONSTRAINTS: run tools/cdc_reports.tcl on the synthesized .dcp and review reports manually."
}

proc ::wmas_endpoint_constraints::apply_base_zynq7020 {fab_period_ns aud_period_ns lex_period_ns} {
    _apply_endpoint wmas_base_zynq7020_top \
        $::wmas_endpoint_constraints::BASE_FIFOS \
        $fab_period_ns $aud_period_ns $lex_period_ns
}

proc ::wmas_endpoint_constraints::apply_iem_artix35t {fab_period_ns aud_period_ns lex_period_ns} {
    _apply_endpoint wmas_iem_artix35t_top \
        $::wmas_endpoint_constraints::IEM_FIFOS \
        $fab_period_ns $aud_period_ns $lex_period_ns
}

proc ::wmas_endpoint_constraints::apply_mic_artix35t {fab_period_ns aud_period_ns lex_period_ns} {
    _apply_endpoint wmas_mic_artix35t_top \
        $::wmas_endpoint_constraints::MIC_FIFOS \
        $fab_period_ns $aud_period_ns $lex_period_ns
}
