# tb/codec_pack.mk — Mode 0 DL packetizer/depacketizer cocotb regression (Icarus).
# Run from tb/:  make -f codec_pack.mk
SIM            ?= icarus
TOPLEVEL_LANG  ?= verilog
RTL_DIR        ?= $(abspath $(CURDIR)/../rtl)
WMAS_SPEC_ROOT ?= $(abspath $(CURDIR)/..)
export WMAS_SPEC_ROOT
export PYTHONPATH := $(CURDIR)/../reference:$(CURDIR):$(PYTHONPATH)
VERILOG_SOURCES := $(RTL_DIR)/codec_pack_tx.sv \
                   $(RTL_DIR)/codec_unpack_rx.sv \
                   $(CURDIR)/tb_codec_pack_top.sv
COMPILE_ARGS   += -g2012 -Wno-timescale
SIM_BUILD      := $(CURDIR)/sim_build_codec_pack
TOPLEVEL       := tb_codec_pack_top
MODULE         := test_codec_pack_rtl
COCOTB_TEST_MODULES := test_codec_pack_rtl
export COCOTB_TEST_MODULES
export COCOTB_RESOLVE_X ?= VALUE_ERROR
export COCOTB_REDUCED_LOG_FMT ?= 1
include $(shell cocotb-config --makefiles)/Makefile.sim
