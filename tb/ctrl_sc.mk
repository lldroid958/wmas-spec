# tb/ctrl_sc.mk — M2-CTRL-1 DL Control SC packer/unpacker + standby selector cocotb regression (Icarus).
# Run from repo root:  make -C tb -f ctrl_sc.mk
SIM            ?= icarus
TOPLEVEL_LANG  ?= verilog
RTL_DIR        ?= $(abspath $(CURDIR)/../rtl)
WMAS_SPEC_ROOT ?= $(abspath $(CURDIR)/..)
export WMAS_SPEC_ROOT
export PYTHONPATH := $(CURDIR)/../reference:$(CURDIR):$(PYTHONPATH)
VERILOG_SOURCES := $(RTL_DIR)/ctrl_crc16.sv \
                   $(RTL_DIR)/ctrl_sc_pack.sv \
                   $(RTL_DIR)/ctrl_sc_unpack.sv \
                   $(RTL_DIR)/ctrl_standby_sel.sv \
                   $(CURDIR)/tb_ctrl_sc_top.sv
COMPILE_ARGS   += -g2012 -Wno-timescale
SIM_BUILD      := $(CURDIR)/sim_build_ctrl_sc
TOPLEVEL       := tb_ctrl_sc_top
MODULE         := test_ctrl_sc_rtl
COCOTB_TEST_MODULES := test_ctrl_sc_rtl
export COCOTB_TEST_MODULES
export COCOTB_RESOLVE_X ?= VALUE_ERROR
export COCOTB_REDUCED_LOG_FMT ?= 1
include $(shell cocotb-config --makefiles)/Makefile.sim
