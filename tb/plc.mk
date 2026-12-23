# tb/plc.mk — M2 Band 0 PLC cocotb regression (Icarus).
# Run from tb/:  make -f plc.mk
SIM            ?= icarus
TOPLEVEL_LANG  ?= verilog
RTL_DIR        ?= $(abspath $(CURDIR)/../rtl)
WMAS_SPEC_ROOT ?= $(abspath $(CURDIR)/..)
export WMAS_SPEC_ROOT
export PYTHONPATH := $(CURDIR)/../reference:$(CURDIR):$(PYTHONPATH)
VERILOG_SOURCES := $(RTL_DIR)/plc_band0.sv \
                   $(CURDIR)/tb_plc_top.sv
COMPILE_ARGS   += -g2012 -Wno-timescale
SIM_BUILD      := $(CURDIR)/sim_build_plc
TOPLEVEL       := tb_plc_top
MODULE         := test_plc_rtl
COCOTB_TEST_MODULES := test_plc_rtl
export COCOTB_TEST_MODULES
export COCOTB_RESOLVE_X ?= VALUE_ERROR
export COCOTB_REDUCED_LOG_FMT ?= 1
include $(shell cocotb-config --makefiles)/Makefile.sim
