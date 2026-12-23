# tb/subband_codec.mk — M2-LAT-1 / M2-COD-1/2 end-to-end subband codec cocotb
# regression (Icarus). Run from tb/:  make -f subband_codec.mk
SIM            ?= icarus
TOPLEVEL_LANG  ?= verilog
RTL_DIR        ?= $(abspath $(CURDIR)/../rtl)
WMAS_SPEC_ROOT ?= $(abspath $(CURDIR)/..)
export WMAS_SPEC_ROOT
export PYTHONPATH := $(CURDIR)/../reference:$(CURDIR):$(PYTHONPATH)
VERILOG_SOURCES := $(RTL_DIR)/ms_forward_25bit.sv \
                   $(RTL_DIR)/ms_inverse_25bit.sv \
                   $(RTL_DIR)/tpdf_prng.sv \
                   $(RTL_DIR)/cmfb_analysis.sv \
                   $(RTL_DIR)/cmfb_synthesis.sv \
                   $(RTL_DIR)/band0_bfp_enc.sv \
                   $(RTL_DIR)/band0_bfp_dec.sv \
                   $(RTL_DIR)/adpcm_dec.sv \
                   $(RTL_DIR)/adpcm_enc.sv \
                   $(RTL_DIR)/codec_pack_tx.sv \
                   $(RTL_DIR)/codec_unpack_rx.sv \
                   $(RTL_DIR)/safety_limiter_clip.sv \
                   $(RTL_DIR)/wmas_subband_codec.sv \
                   $(CURDIR)/tb_subband_codec_top.sv
COMPILE_ARGS   += -g2012 -Wno-timescale
SIM_BUILD      := $(CURDIR)/sim_build_subband_codec
TOPLEVEL       := tb_subband_codec_top
MODULE         := test_subband_codec_rtl
COCOTB_TEST_MODULES := test_subband_codec_rtl
export COCOTB_TEST_MODULES
export COCOTB_RESOLVE_X ?= VALUE_ERROR
export COCOTB_REDUCED_LOG_FMT ?= 1
include $(shell cocotb-config --makefiles)/Makefile.sim
