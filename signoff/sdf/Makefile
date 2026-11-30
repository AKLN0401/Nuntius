# SDF gate-level simulation. Usage:
#   make -B FINAL=<run>/final CORNER=nom_slow_1p08V_125C [TESTS='test_host_access$$|test_uart_tx$$']
# CORNER: nom_slow_1p08V_125C | nom_typ_1p20V_25C | nom_fast_1p32V_m40C
FINAL  ?= $(abspath ../../src/runs/RUN_2026-11-23_19-34-34/final)
CORNER ?= nom_slow_1p08V_125C
PDK_ROOT ?= $(HOME)/.ciel/ciel/ihp-sg13/versions/89d42ee6d2fd9b50b86a1aada6fee6673c3e6008
PDK ?= ihp-sg13cmos5l
# yes: SRAM model branch with specify blocks (IOPATH annotated from SDF); no: functional SRAM, unannotated
SRAM_TIMING ?= yes

CELLS = $(PDK_ROOT)/$(PDK)/libs.ref/sg13cmos5l_stdcell/verilog
TESTDIR = $(abspath ../../test)
SIM_BUILD = $(CURDIR)/sim_build/$(CORNER)
MTM_nom_slow_1p08V_125C = MAXIMUM
MTM_nom_typ_1p20V_25C   = TYPICAL
MTM_nom_fast_1p32V_m40C = MINIMUM
SRAM_DEF = $(if $(filter yes,$(SRAM_TIMING)),,-DFUNCTIONAL)
PREP := $(shell ./prep.sh "$(FINAL)" "$(CORNER)" "$(SIM_BUILD)")

SIM ?= icarus
TOPLEVEL_LANG = verilog
TOPLEVEL = tb
COCOTB_TEST_MODULES = test
COCOTB_RESULTS_FILE = $(CURDIR)/results_$(CORNER).xml
COMPILE_ARGS += -g2012 -gspecify -ginterconnect $(SRAM_DEF) -DSIM -DGL_TEST -DSDF_FILE='"$(SIM_BUILD)/design.sdf"' -DSDF_MTM='"$(MTM_$(CORNER))"'
ifdef TESTS
COCOTB_TEST_FILTER = $(subst |,\|,$(TESTS))
endif
export PYTHONPATH := $(TESTDIR):$(PYTHONPATH)

VERILOG_SOURCES += $(TESTDIR)/sram_model/RM_IHPSG13_1P_256x32_c2_bm_bist.v $(TESTDIR)/sram_model/RM_IHPSG13_1P_core_behavioral_bm_bist.v
VERILOG_SOURCES += $(CELLS)/sg13cmos5l_udp.v $(CELLS)/sg13cmos5l_stdcell.v
VERILOG_SOURCES += $(PDK_ROOT)/$(PDK)/libs.ref/sg13cmos5l_io/verilog/sg13cmos5l_io.v
VERILOG_SOURCES += $(abspath ../../src/nuntius_art.v) $(abspath ../../src/nuntius_cat.v) $(SIM_BUILD)/netlist.v
VERILOG_SOURCES += $(CURDIR)/tb_sdf.v

include $(shell cocotb-config --makefiles)/Makefile.sim
