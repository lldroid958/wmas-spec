# tb/phy_sync.mk — M2 PHY sync (dl_sync_corr / ul_sync_est), Icarus -g2012 + cocotb 2.x
SIM            ?= icarus
TOPLEVEL_LANG  ?= verilog
TOPLEVEL       := tb_phy_sync_top
MODULE         := test_phy_sync_rtl
COCOTB_TEST_MODULES := test_phy_sync_rtl
export COCOTB_TEST_MODULES
VERILOG_SOURCES := $(CURDIR)/../rtl/dl_sync_corr.sv \
                   $(CURDIR)/../rtl/ul_sync_est.sv \
                   $(CURDIR)/tb_phy_sync_top.sv
COMPILE_ARGS   += -g2012 -Wno-timescale
SIM_BUILD      := $(CURDIR)/sim_build_phy_sync
export PYTHONPATH := $(CURDIR)/../reference:$(CURDIR)/..:$(CURDIR):$(PYTHONPATH)
_GEN_MEM := $(shell python3 $(CURDIR)/gen_sync_coeffs.py)
export COCOTB_RESOLVE_X ?= VALUE_ERROR
export COCOTB_REDUCED_LOG_FMT ?= 1
include $(shell cocotb-config --makefiles)/Makefile.sim
