# M2-PHY-2 unified phy_alloc_top cocotb sim (Icarus Verilog 12, -g2012).
# Run: make -C tb -f phy_alloc_top.mk
SIM            ?= icarus
TOPLEVEL_LANG  ?= verilog
TOPLEVEL       := tb_phy_alloc_top
MODULE         := test_phy_alloc_top_rtl
COCOTB_TEST_MODULES := test_phy_alloc_top_rtl
export COCOTB_TEST_MODULES
VERILOG_SOURCES := $(CURDIR)/../rtl/tdd_timing_gen.sv \
                   $(CURDIR)/../rtl/phy_alloc_map.sv \
                   $(CURDIR)/../rtl/phy_alloc_top.sv \
                   $(CURDIR)/tb_phy_alloc_top.sv
COMPILE_ARGS   += -g2012
SIM_BUILD      := $(CURDIR)/sim_build_phy_alloc_top
export PYTHONPATH := $(CURDIR)/../reference:$(CURDIR)/..:$(PYTHONPATH)
export COCOTB_RESOLVE_X ?= VALUE_ERROR
export COCOTB_REDUCED_LOG_FMT ?= 1
include $(shell cocotb-config --makefiles)/Makefile.sim
