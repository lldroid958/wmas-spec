SIM            ?= icarus
TOPLEVEL_LANG  ?= verilog
TOPLEVEL       := tb_remap_limiter_top
MODULE         := test_remap_limiter
COCOTB_TEST_MODULES := test_remap_limiter
export COCOTB_TEST_MODULES
VERILOG_SOURCES := $(CURDIR)/../rtl/remap_fsm.sv \
                   $(CURDIR)/../rtl/safety_limiter_clip.sv \
                   $(CURDIR)/tb_remap_limiter_top.sv
COMPILE_ARGS   += -g2012
SIM_BUILD      := $(CURDIR)/sim_build_remap_limiter
export PYTHONPATH := $(CURDIR)/../reference:$(CURDIR):$(PYTHONPATH)
export COCOTB_RESOLVE_X ?= VALUE_ERROR
include $(shell cocotb-config --makefiles)/Makefile.sim
