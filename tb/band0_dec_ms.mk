SIM            ?= icarus
TOPLEVEL_LANG  ?= verilog
RTL_DIR        ?= $(abspath $(CURDIR)/../rtl)
WMAS_SPEC_ROOT ?= $(abspath $(CURDIR)/..)
export WMAS_SPEC_ROOT
export PYTHONPATH := $(CURDIR):$(PYTHONPATH)
VERILOG_SOURCES := $(RTL_DIR)/ms_forward_25bit.sv \
                   $(RTL_DIR)/ms_inverse_25bit.sv \
                   $(RTL_DIR)/band0_bfp_dec.sv \
                   $(CURDIR)/tb_band0_dec_ms_top.sv
COMPILE_ARGS   += -g2012 -Wno-timescale
SIM_BUILD      := $(CURDIR)/sim_build_band0_dec_ms
TOPLEVEL       := tb_band0_dec_ms_top
MODULE         := test_band0_dec_ms
COCOTB_TEST_MODULES := test_band0_dec_ms
export COCOTB_TEST_MODULES
include $(shell cocotb-config --makefiles)/Makefile.sim
