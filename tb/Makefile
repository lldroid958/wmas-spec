# Run from tb/:  make            (cocotb + Icarus, consumes frozen JSONs directly)
#                make STRESS=2000
SIM            ?= icarus
TOPLEVEL_LANG  ?= verilog
TOPLEVEL       := tb_band0_bfp_top
MODULE         := test_band0_bfp
VERILOG_SOURCES := $(CURDIR)/../rtl/tpdf_prng.sv \
                   $(CURDIR)/../rtl/band0_bfp_enc.sv \
                   $(CURDIR)/tb_band0_bfp_top.sv
COMPILE_ARGS   += -g2012
export WMAS_VECTORS ?= $(abspath $(CURDIR)/../reference/vectors)
export STRESS       ?= 500
include $(shell cocotb-config --makefiles)/Makefile.sim
