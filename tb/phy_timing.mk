SIM            ?= icarus
TOPLEVEL_LANG  ?= verilog
TOPLEVEL       := tb_phy_timing_top
MODULE         := test_phy_timing
COCOTB_TEST_MODULES := test_phy_timing
export COCOTB_TEST_MODULES
VERILOG_SOURCES := $(CURDIR)/../rtl/tdd_timing_gen.sv \
                   $(CURDIR)/../rtl/phy_alloc_map.sv \
                   $(CURDIR)/../rtl/ctrl_crc16.sv \
                   $(CURDIR)/tb_phy_timing_top.sv
COMPILE_ARGS   += -g2012
SIM_BUILD      := $(CURDIR)/sim_build_phy_timing
export PYTHONPATH := $(CURDIR)/../reference:$(CURDIR)/..:$(PYTHONPATH)
export COCOTB_RESOLVE_X ?= VALUE_ERROR
export COCOTB_REDUCED_LOG_FMT ?= 1
include $(shell cocotb-config --makefiles)/Makefile.sim
