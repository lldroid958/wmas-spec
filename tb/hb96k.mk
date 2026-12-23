# tb/hb96k.mk — Area 4 half-band 96k/48k bridge cocotb regression (Icarus).
# Run from repo root:  make -C tb -f hb96k.mk
SIM            ?= icarus
TOPLEVEL_LANG  ?= verilog
RTL_DIR        ?= $(abspath $(CURDIR)/../rtl)
WMAS_SPEC_ROOT ?= $(abspath $(CURDIR)/..)
export WMAS_SPEC_ROOT
export PYTHONPATH := $(CURDIR)/../reference:$(CURDIR):$(PYTHONPATH)
VERILOG_SOURCES := $(RTL_DIR)/hb96k_decim2.sv \
                   $(RTL_DIR)/hb96k_interp2.sv \
                   $(CURDIR)/tb_hb96k_top.sv
COMPILE_ARGS   += -g2012 -Wno-timescale
SIM_BUILD      := $(CURDIR)/sim_build_hb96k
TOPLEVEL       := tb_hb96k_top
MODULE         := test_hb96k_rtl
COCOTB_TEST_MODULES := test_hb96k_rtl
export COCOTB_TEST_MODULES
export COCOTB_RESOLVE_X ?= VALUE_ERROR
export COCOTB_REDUCED_LOG_FMT ?= 1
include $(shell cocotb-config --makefiles)/Makefile.sim
