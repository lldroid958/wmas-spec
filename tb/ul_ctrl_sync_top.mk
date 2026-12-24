# tb/ul_ctrl_sync_top.mk — M2-PHY-UL unified ul_ctrl_sync_top, Icarus -g2012 + cocotb 2.x
SIM            ?= icarus
TOPLEVEL_LANG  ?= verilog
TOPLEVEL       := tb_ul_ctrl_sync_top
MODULE         := test_ul_ctrl_sync_top_rtl
COCOTB_TEST_MODULES := test_ul_ctrl_sync_top_rtl
export COCOTB_TEST_MODULES
VERILOG_SOURCES := $(CURDIR)/../rtl/ul_sync_est.sv \
                   $(CURDIR)/../rtl/ul_ta_ctrl.sv \
                   $(CURDIR)/../rtl/ul_pc_fsm.sv \
                   $(CURDIR)/../rtl/ul_ctrl_sync_top.sv \
                   $(CURDIR)/tb_ul_ctrl_sync_top.sv
COMPILE_ARGS   += -g2012 -Wno-timescale
SIM_BUILD      := $(CURDIR)/sim_build_ul_ctrl_sync_top
export PYTHONPATH := $(CURDIR)/../reference:$(CURDIR)/..:$(CURDIR):$(PYTHONPATH)
# ROM images for ul_sync_est $readmemh (A13), exactly like tb/phy_sync.mk:
_GEN_MEM := $(shell python3 $(CURDIR)/gen_sync_coeffs.py)
export COCOTB_RESOLVE_X ?= VALUE_ERROR
export COCOTB_REDUCED_LOG_FMT ?= 1
include $(shell cocotb-config --makefiles)/Makefile.sim
