# tb/reset_bridge.mk — Area 7 per-clock reset bridge prototype cocotb
# regression (Icarus 12).  Run from repo root:  make -C tb -f reset_bridge.mk
# Isolated build: only rtl/reset_bridge.sv + this wrapper; no other RTL,
# no reference model, no params/*.yaml, no generated files.
SIM            ?= icarus
TOPLEVEL_LANG  ?= verilog
RTL_DIR        ?= $(abspath $(CURDIR)/../rtl)
VERILOG_SOURCES := $(RTL_DIR)/reset_bridge.sv \
                   $(CURDIR)/tb_reset_bridge.sv
COMPILE_ARGS   += -g2012 -Wno-timescale
SIM_BUILD      := $(CURDIR)/sim_build_reset_bridge
TOPLEVEL       := tb_reset_bridge
MODULE         := test_reset_bridge_rtl
COCOTB_TEST_MODULES := test_reset_bridge_rtl
export COCOTB_TEST_MODULES
export COCOTB_RESOLVE_X ?= VALUE_ERROR
export COCOTB_REDUCED_LOG_FMT ?= 1
include $(shell cocotb-config --makefiles)/Makefile.sim
