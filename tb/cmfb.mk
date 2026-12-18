# tb/cmfb.mk — M2-COD-1 CMFB analysis/synthesis cocotb regression (Icarus).
# Run from tb/:  make -f cmfb.mk
SIM            ?= icarus
TOPLEVEL_LANG  ?= verilog
RTL_DIR        ?= $(abspath $(CURDIR)/../rtl)
WMAS_SPEC_ROOT ?= $(abspath $(CURDIR)/..)
export WMAS_SPEC_ROOT
export PYTHONPATH := $(CURDIR)/../reference:$(CURDIR):$(PYTHONPATH)
VERILOG_SOURCES := $(RTL_DIR)/cmfb_analysis.sv \
                   $(RTL_DIR)/cmfb_synthesis.sv \
                   $(CURDIR)/tb_cmfb_top.sv
COMPILE_ARGS   += -g2012 -Wno-timescale
SIM_BUILD      := $(CURDIR)/sim_build_cmfb
TOPLEVEL       := tb_cmfb_top
MODULE         := test_cmfb_rtl
COCOTB_TEST_MODULES := test_cmfb_rtl
export COCOTB_TEST_MODULES
export COCOTB_RESOLVE_X ?= VALUE_ERROR
export COCOTB_REDUCED_LOG_FMT ?= 1
include $(shell cocotb-config --makefiles)/Makefile.sim
