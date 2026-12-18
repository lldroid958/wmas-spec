# tb/adpcm.mk — M2-COD-2 ADPCM enc/dec cocotb regression (Icarus).
# Run from tb/:  make -f adpcm.mk
SIM            ?= icarus
TOPLEVEL_LANG  ?= verilog
RTL_DIR        ?= $(abspath $(CURDIR)/../rtl)
WMAS_SPEC_ROOT ?= $(abspath $(CURDIR)/..)
export WMAS_SPEC_ROOT
export PYTHONPATH := $(CURDIR)/../reference:$(CURDIR):$(PYTHONPATH)
VERILOG_SOURCES := $(RTL_DIR)/tpdf_prng.sv \
                   $(RTL_DIR)/adpcm_dec.sv \
                   $(RTL_DIR)/adpcm_enc.sv \
                   $(CURDIR)/tb_adpcm_top.sv
COMPILE_ARGS   += -g2012 -Wno-timescale
SIM_BUILD      := $(CURDIR)/sim_build_adpcm
TOPLEVEL       := tb_adpcm_top
MODULE         := test_adpcm_rtl
COCOTB_TEST_MODULES := test_adpcm_rtl
export COCOTB_TEST_MODULES
export COCOTB_RESOLVE_X ?= VALUE_ERROR
export COCOTB_REDUCED_LOG_FMT ?= 1
include $(shell cocotb-config --makefiles)/Makefile.sim
