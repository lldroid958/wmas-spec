# tb/lex_mic_endpoint.mk — Area 6 Handheld Mic TX LEX v1 endpoint wrapper cocotb
# regression (Icarus 12).  Run from repo root:  make -C tb -f lex_mic_endpoint.mk
SIM            ?= icarus
TOPLEVEL_LANG  ?= verilog
RTL_DIR        ?= $(abspath $(CURDIR)/../rtl)
WMAS_SPEC_ROOT ?= $(abspath $(CURDIR)/..)
export WMAS_SPEC_ROOT
export PYTHONPATH := $(CURDIR)/..:$(CURDIR)/../tools:$(CURDIR):$(PYTHONPATH)
VERILOG_SOURCES := $(RTL_DIR)/ctrl_crc16.sv \
                   $(RTL_DIR)/lvds_exp_framer.sv \
                   $(RTL_DIR)/lvds_exp_deframer.sv \
                   $(RTL_DIR)/lex_mic_endpoint.sv \
                   $(CURDIR)/tb_lex_mic_endpoint.sv
COMPILE_ARGS   += -g2012 -Wno-timescale
SIM_BUILD      := $(CURDIR)/sim_build_lex_mic_endpoint
TOPLEVEL       := tb_lex_mic_endpoint_top
MODULE         := test_lex_mic_endpoint_rtl
COCOTB_TEST_MODULES := test_lex_mic_endpoint_rtl
export COCOTB_TEST_MODULES
export COCOTB_RESOLVE_X ?= VALUE_ERROR
export COCOTB_REDUCED_LOG_FMT ?= 1
include $(shell cocotb-config --makefiles)/Makefile.sim
