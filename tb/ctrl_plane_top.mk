# tb/ctrl_plane_top.mk — Task 22 unified ctrl_plane_top cocotb regression (Icarus 12).
# Run from repo root:  make -C tb -f ctrl_plane_top.mk
# Optional profile:    make -C tb -f ctrl_plane_top.mk MIN_SEP_KHZ=16000 MAX_CANDS=8
SIM            ?= icarus
TOPLEVEL_LANG  ?= verilog
RTL_DIR        ?= $(abspath $(CURDIR)/../rtl)
WMAS_SPEC_ROOT ?= $(abspath $(CURDIR)/..)
export WMAS_SPEC_ROOT
export PYTHONPATH := $(CURDIR)/../reference:$(CURDIR):$(PYTHONPATH)

# DUT profile (defaults mirror params/ctrl_plane.yaml via ctrl_standby_sel.sv).
MAX_CANDS   ?= 8
IDX_W       ?= 3
FREQ_W      ?= 24
MIN_SEP_KHZ ?= 16000
export TEST_MAX_CANDS   := $(MAX_CANDS)
export TEST_IDX_W       := $(IDX_W)
export TEST_FREQ_W      := $(FREQ_W)
export TEST_MIN_SEP_KHZ := $(MIN_SEP_KHZ)

VERILOG_SOURCES := $(RTL_DIR)/ctrl_crc16.sv \
                   $(RTL_DIR)/remap_fsm.sv \
                   $(RTL_DIR)/ctrl_standby_sel.sv \
                   $(RTL_DIR)/ctrl_sc_pack.sv \
                   $(RTL_DIR)/ctrl_sc_unpack.sv \
                   $(RTL_DIR)/ctrl_plane_top.sv \
                   $(CURDIR)/tb_ctrl_plane_top.sv
COMPILE_ARGS   += -g2012 -Wno-timescale
COMPILE_ARGS   += -Ptb_ctrl_plane_top.MAX_CANDS=$(MAX_CANDS) \
                  -Ptb_ctrl_plane_top.IDX_W=$(IDX_W) \
                  -Ptb_ctrl_plane_top.FREQ_W=$(FREQ_W) \
                  -Ptb_ctrl_plane_top.MIN_SEP_KHZ=$(MIN_SEP_KHZ)
SIM_BUILD      := $(CURDIR)/sim_build_ctrl_plane_top
TOPLEVEL       := tb_ctrl_plane_top
MODULE         := test_ctrl_plane_top_rtl
COCOTB_TEST_MODULES := test_ctrl_plane_top_rtl
export COCOTB_TEST_MODULES
export COCOTB_RESOLVE_X ?= VALUE_ERROR
export COCOTB_REDUCED_LOG_FMT ?= 1
include $(shell cocotb-config --makefiles)/Makefile.sim
