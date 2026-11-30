# usage: make -B TESTS=test_uart_tx_115200 VCD=vcd/uart.vcd   (run via run_power.sh)
FINAL ?= $(abspath ../../src/runs/margin5/final)
PDK_ROOT ?= $(HOME)/.ciel/ciel/ihp-sg13/versions/89d42ee6d2fd9b50b86a1aada6fee6673c3e6008
CELLS = $(PDK_ROOT)/ihp-sg13cmos5l/libs.ref/sg13cmos5l_stdcell/verilog
TESTDIR = $(abspath ../../test)
SIM ?= icarus
TOPLEVEL_LANG = verilog
TOPLEVEL = tb
COCOTB_TEST_MODULES ?= test
SIM_BUILD = $(CURDIR)/sim_build
COMPILE_ARGS += -g2012 -DFUNCTIONAL -DSIM -DGL_TEST
PLUSARGS += +vcd=$(VCD)
COCOTB_TEST_FILTER = $(TESTS)
# work/ first: patched rig_cocotb.py (60 MHz clock) shadows test/rig_cocotb.py
export PYTHONPATH := $(CURDIR)/work:$(TESTDIR):$(PYTHONPATH)
VERILOG_SOURCES += $(TESTDIR)/sram_model/RM_IHPSG13_1P_256x32_c2_bm_bist.v $(TESTDIR)/sram_model/RM_IHPSG13_1P_core_behavioral_bm_bist.v
VERILOG_SOURCES += $(CELLS)/sg13cmos5l_udp.v $(CELLS)/sg13cmos5l_stdcell.v
VERILOG_SOURCES += $(PDK_ROOT)/ihp-sg13cmos5l/libs.ref/sg13cmos5l_io/verilog/sg13cmos5l_io.v
VERILOG_SOURCES += $(abspath ../../src/nuntius_art.v) $(abspath ../../src/nuntius_cat.v) $(FINAL)/nl/tt_um_akln0401_nuntius.nl.v
VERILOG_SOURCES += $(CURDIR)/tb_power.v
include $(shell cocotb-config --makefiles)/Makefile.sim
