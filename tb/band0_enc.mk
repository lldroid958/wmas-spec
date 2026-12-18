SIM            ?= icarus
TOPLEVEL_LANG  ?= verilog
TOPLEVEL       := tb_band0_bfp_top
MODULE         := test_band0_bfp
COCOTB_TEST_MODULES := test_band0_bfp
export COCOTB_TEST_MODULES
VERILOG_SOURCES := $(CURDIR)/../rtl/tpdf_prng.sv \
                   $(CURDIR)/../rtl/band0_bfp_enc.sv \
                   $(CURDIR)/tb_band0_bfp_top.sv
COMPILE_ARGS   += -g2012
SIM_BUILD      := $(CURDIR)/sim_build_band0_enc
export WMAS_VECTORS ?= $(abspath $(CURDIR)/../reference/vectors)
export STRESS       ?= 500
include $(shell cocotb-config --makefiles)/Makefile.sim
