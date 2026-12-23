SIM            ?= icarus
TOPLEVEL_LANG  ?= verilog
TOPLEVEL       := tb_ul_pc_ta_top
MODULE         := test_ul_pc_ta_rtl
COCOTB_TEST_MODULES := test_ul_pc_ta_rtl
export COCOTB_TEST_MODULES
VERILOG_SOURCES := $(CURDIR)/../rtl/ul_pc_fsm.sv \
                   $(CURDIR)/../rtl/ul_ta_ctrl.sv \
                   $(CURDIR)/tb_ul_pc_ta_top.sv
COMPILE_ARGS   += -g2012
SIM_BUILD      := $(CURDIR)/sim_build_ul_pc_ta
export PYTHONPATH := $(CURDIR)/../reference:$(CURDIR)/..:$(PYTHONPATH)
export COCOTB_RESOLVE_X ?= VALUE_ERROR
export COCOTB_REDUCED_LOG_FMT ?= 1
include $(shell cocotb-config --makefiles)/Makefile.sim
