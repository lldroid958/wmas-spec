# Run from tb/:  make            (cocotb + Icarus, consumes frozen JSONs directly)
#                make STRESS=2000
SIM            ?= icarus
TOPLEVEL_LANG  ?= verilog
TOPLEVEL       := tb_band0_bfp_top
MODULE         := test_band0_bfp
VERILOG_SOURCES := $(PWD)/../rtl/tpdf_prng.sv \
                   $(PWD)/../rtl/band0_bfp_enc.sv \
                   $(PWD)/tb_band0_bfp_top.sv
COMPILE_ARGS   += -g2012
export WMAS_VECTORS ?= $(abspath $(PWD)/../reference/vectors)
export STRESS       ?= 500
include $(shell cocotb-config --makefiles)/Makefile.sim
