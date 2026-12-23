# tb/lvds_exp.mk — Area 6 LEX v1 framer/deframer cocotb regression (Icarus 12).
# Run from repo root:  make -C tb -f lvds_exp.mk
SIM            ?= icarus
TOPLEVEL_LANG  ?= verilog
RTL_DIR        ?= $(abspath $(CURDIR)/../rtl)
WMAS_SPEC_ROOT ?= $(abspath $(CURDIR)/..)
export WMAS_SPEC_ROOT
export PYTHONPATH := $(CURDIR)/..:$(CURDIR)/../tools:$(CURDIR):$(PYTHONPATH)
VERILOG_SOURCES := $(RTL_DIR)/ctrl_crc16.sv \
                   $(RTL_DIR)/lvds_exp_framer.sv \
                   $(RTL_DIR)/lvds_exp_deframer.sv \
                   $(CURDIR)/tb_lvds_exp_top.sv
COMPILE_ARGS   += -g2012 -Wno-timescale
SIM_BUILD      := $(CURDIR)/sim_build_lvds_exp
TOPLEVEL       := tb_lvds_exp_top
MODULE         := test_lvds_exp_rtl
COCOTB_TEST_MODULES := test_lvds_exp_rtl
export COCOTB_TEST_MODULES
export COCOTB_RESOLVE_X ?= VALUE_ERROR
export COCOTB_REDUCED_LOG_FMT ?= 1
include $(shell cocotb-config --makefiles)/Makefile.sim
