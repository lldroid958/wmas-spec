# =============================================================================
# constraints/wmas_endpoints_template.xdc -- Area 7 pre-bitstream XDC template
# for all three WMAS unified FPGA top-level integration wrappers:
#   * rtl/wmas_base_zynq7020_top.sv  (1U Base Station, Zynq-7020)
#   * rtl/wmas_iem_artix35t_top.sv   (IEM RX Beltpack, Artix-7 35T)
#   * rtl/wmas_mic_artix35t_top.sv   (Handheld Mic TX, Artix-7 35T)
#
# TEMPLATE ONLY — NOT bound to PCB package pins and NOT CDC/RDC signoff.
# Prefer invoking tools/wmas_endpoint_constraints.tcl (which reuses
# tools/clock_constraints.tcl) inside Vivado, replacing the illustrative
# periods below with finalized M3-CLK-1 / audio / LEX PHY values:
#
#   source tools/clock_constraints.tcl
#   source tools/wmas_endpoint_constraints.tcl
#   # ASSUMPTION: illustrative example periods in ns (not board defaults):
#   #   40.000 MHz ref = 25.000 ns; folded 96.0 MHz fabric = 10.417 ns
#   ::wmas_endpoint_constraints::apply_base_zynq7020 10.417 20.000 16.000
#   ::wmas_endpoint_constraints::apply_iem_artix35t  10.417 20.000 16.000
#   ::wmas_endpoint_constraints::apply_mic_artix35t  10.417 20.000 16.000
#
# Post-synthesis CDC/clock-interaction report collection (batch Vivado):
#   vivado -mode batch -source tools/cdc_reports.tcl -tclargs base_zynq7020.dcp reports/base
#   vivado -mode batch -source tools/cdc_reports.tcl -tclargs iem_artix35t.dcp  reports/iem
#   vivado -mode batch -source tools/cdc_reports.tcl -tclargs mic_artix35t.dcp  reports/mic
# =============================================================================

# --- Primary clocks (shared port names across all three endpoint tops) -------
# ASSUMPTION: illustrative nominal periods only; override for target PLL/board.
# create_clock -name clk_fabric -period 10.417 [get_ports clk_fabric]
# create_clock -name clk_audio  -period 20.000 [get_ports clk_audio]
# create_clock -name clk_lex    -period 16.000 [get_ports clk_lex]

# --- Asynchronous clock-domain grouping (all three domains independent) ------
# set_clock_groups -asynchronous \
#     -group [get_clocks clk_fabric] \
#     -group [get_clocks clk_audio] \
#     -group [get_clocks clk_lex]

# --- Gray-pointer CDC FIFO datapath bound (per rtl/cdc_fifo.sv contract) -----
# Bound each Gray bus with set_max_delay -datapath_only to ONE period of the
# faster crossing clock. Do NOT apply blanket false paths to Gray buses.
# (Automated per endpoint by tools/wmas_endpoint_constraints.tcl.)
# Example (wmas_base_zynq7020_top):
#   u_cdc_aud_tx_stream/u_fifo  (clk_audio  -> clk_fabric)
#   u_cdc_aud_rx_stream/u_fifo  (clk_fabric -> clk_audio)
#   u_cdc_lex_tx_stream/u_fifo  (clk_audio  -> clk_lex)
#   u_cdc_lex_rx_stream/u_fifo  (clk_lex    -> clk_audio)
#   u_cdc_telem_fifo            (clk_fabric -> clk_lex)
# Example (wmas_iem_artix35t_top):
#   u_cdc_aud_out_stream/u_fifo (clk_fabric -> clk_audio)
#   u_cdc_lex_aud_stream/u_fifo (clk_audio  -> clk_lex)
#   u_cdc_sync_meta_fifo        (clk_fabric -> clk_lex)
# Example (wmas_mic_artix35t_top):
#   u_cdc_adc_to_lex/u_fifo     (clk_audio  -> clk_lex)
#   u_cdc_lex_to_enc/u_fifo     (clk_lex    -> clk_fabric)
#   u_cdc_sync_meta_fifo        (clk_fabric -> clk_lex)

# --- Async-assert reset_bridge & ASYNC_REG placement notes -------------------
# rtl/reset_bridge.sv, cdc_event.sv, cdc_level.sv, and cdc_fifo.sv mark their
# synchronizer chains (* ASYNC_REG = "TRUE" *). Review arst -> CLR paths on:
#   u_rst_fabric, u_rst_audio, u_rst_lex
# and verify clean, deglitched external por_n / pll_locked_* sources.

# --- Package pin / IOSTANDARD placeholders (Area 6 bank review OPEN) ---------
# set_property -dict {PACKAGE_PIN <TBD> IOSTANDARD <TBD>} [get_ports clk_fabric]
# set_property -dict {PACKAGE_PIN <TBD> IOSTANDARD <TBD>} [get_ports clk_audio]
# set_property -dict {PACKAGE_PIN <TBD> IOSTANDARD <TBD>} [get_ports clk_lex]
# set_property -dict {PACKAGE_PIN <TBD> IOSTANDARD <TBD>} [get_ports por_n]
# IEM 5V aux-power safety interlock (keep combinational path local):
# set_property -dict {PACKAGE_PIN <TBD> IOSTANDARD <TBD>} [get_ports aux_5v_fault]
# set_property -dict {PACKAGE_PIN <TBD> IOSTANDARD <TBD>} [get_ports aux_5v_enable]
# Mic DETECT/aux-power safety interlock (keep combinational path local):
# set_property -dict {PACKAGE_PIN <TBD> IOSTANDARD <TBD>} [get_ports accessory_detect]
# set_property -dict {PACKAGE_PIN <TBD> IOSTANDARD <TBD>} [get_ports aux_fault]
# set_property -dict {PACKAGE_PIN <TBD> IOSTANDARD <TBD>} [get_ports aux_pwr_enable]
