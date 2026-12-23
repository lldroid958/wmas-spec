# tb/hb96k_lvds_bridge.mk — Area 4 + Area 6 bridge top cocotb regression (Icarus 12).
# Run from repo root:  make -C tb -f hb96k_lvds_bridge.mk
# Optional profiles:   make -C tb -f hb96k_lvds_bridge.mk LANES=2 TELEM_BYTES=8
#                      make -C tb -f hb96k_lvds_bridge.mk LANES=4 TELEM_BYTES=0
SIM            ?= icarus
TOPLEVEL_LANG  ?= verilog
RTL_DIR        ?= $(abspath $(CURDIR)/../rtl)
WMAS_SPEC_ROOT ?= $(abspath $(CURDIR)/..)
export WMAS_SPEC_ROOT
export PYTHONPATH := $(CURDIR)/..:$(CURDIR)/../reference:$(CURDIR)/../tools:$(CURDIR):$(PYTHONPATH)

# DUT profile (defaults = base station, stereo, 1 lane, 8 telemetry bytes).
LANES            ?= 1
TELEM_BYTES      ?= 8
ENDPOINT_TYPE    ?= 0
PROTOCOL_VERSION ?= 1
CAPABILITY_MASK  ?= 1
export TEST_LANES            := $(LANES)
export TEST_TELEM_BYTES      := $(TELEM_BYTES)
export TEST_ENDPOINT_TYPE    := $(ENDPOINT_TYPE)
export TEST_PROTOCOL_VERSION := $(PROTOCOL_VERSION)
export TEST_CAPABILITY_MASK  := $(CAPABILITY_MASK)

VERILOG_SOURCES := $(RTL_DIR)/hb96k_decim2.sv \
                   $(RTL_DIR)/hb96k_interp2.sv \
                   $(RTL_DIR)/ctrl_crc16.sv \
                   $(RTL_DIR)/lvds_exp_framer.sv \
                   $(RTL_DIR)/lvds_exp_deframer.sv \
                   $(RTL_DIR)/hb96k_lvds_bridge_top.sv \
                   $(CURDIR)/tb_hb96k_lvds_bridge_top.sv
COMPILE_ARGS   += -g2012 -Wno-timescale
COMPILE_ARGS   += -Ptb_hb96k_lvds_bridge_top.LANES=$(LANES) \
                  -Ptb_hb96k_lvds_bridge_top.TELEM_BYTES=$(TELEM_BYTES) \
                  -Ptb_hb96k_lvds_bridge_top.ENDPOINT_TYPE=$(ENDPOINT_TYPE) \
                  -Ptb_hb96k_lvds_bridge_top.PROTOCOL_VERSION=$(PROTOCOL_VERSION) \
                  -Ptb_hb96k_lvds_bridge_top.CAPABILITY_MASK=$(CAPABILITY_MASK)
SIM_BUILD      := $(CURDIR)/sim_build_hb96k_lvds_bridge_l$(LANES)_t$(TELEM_BYTES)
TOPLEVEL       := tb_hb96k_lvds_bridge_top
MODULE         := test_hb96k_lvds_bridge_rtl
COCOTB_TEST_MODULES := test_hb96k_lvds_bridge_rtl
export COCOTB_TEST_MODULES
export COCOTB_RESOLVE_X ?= VALUE_ERROR
export COCOTB_REDUCED_LOG_FMT ?= 1
include $(shell cocotb-config --makefiles)/Makefile.sim
