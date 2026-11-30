# Makefile
# See https://docs.cocotb.org/en/stable/quickstart.html for more info

# defaults
SIM ?= icarus
FST ?= -fst # Use more efficient FST format
TOPLEVEL_LANG ?= verilog
SRC_DIR = $(PWD)/../src
PROJECT_SOURCES = tt_um_akln0401_nuntius.sv pe_sync2.sv pe_host_spi.sv pe_imem.sv pe_engine.sv pe_engine_exec.sv pe_lane.sv pe_lane_cfg.sv pe_lane_lct.sv pe_lane_timer.sv pe_fifo.sv pe_crossbar.sv pe_chipregs.sv RM_IHPSG13_1P_256x32_c2_bm_bist.v

# IHP SRAM behavioural model (RTL and gate level); SIM skips the black box in src/.
VERILOG_SOURCES += $(PWD)/sram_model/RM_IHPSG13_1P_256x32_c2_bm_bist.v $(PWD)/sram_model/RM_IHPSG13_1P_core_behavioral_bm_bist.v
COMPILE_ARGS += -g2012 -DFUNCTIONAL -DSIM
VERILOG_SOURCES += $(SRC_DIR)/nuntius_art.v $(SRC_DIR)/nuntius_cat.v

ifneq ($(GATES),yes)

# RTL simulation:
FIFO_DEPTH ?= 4
LCT_STATES ?= 8
COMPILE_ARGS += -DFIFO_DEPTH=$(FIFO_DEPTH) -DLCT_STATES=$(LCT_STATES)
export FIFO_DEPTH LCT_STATES
SIM_BUILD				= sim_build/rtl_f$(FIFO_DEPTH)_l$(LCT_STATES)
VERILOG_SOURCES += $(addprefix $(SRC_DIR)/,$(PROJECT_SOURCES))

else

# Gate level simulation:
SIM_BUILD				= sim_build/gl
COMPILE_ARGS    += -DGL_TEST
# Cell models for the PDK in $(PDK) (ihp-sg13cmos5l or ihp-sg13g2), e.g. sg13cmos5l_stdcell.v
PDK ?= ihp-sg13cmos5l
PDK_CELL_PREFIX = $(patsubst ihp-%,%,$(PDK))
PDK_LIBS_REF = $(PDK_ROOT)/$(PDK)/libs.ref
VERILOG_SOURCES += $(PDK_LIBS_REF)/$(PDK_CELL_PREFIX)_io/verilog/$(PDK_CELL_PREFIX)_io.v
# Newer PDK versions ship the UDP (user-defined primitive) models in a separate file
VERILOG_SOURCES += $(wildcard $(PDK_LIBS_REF)/$(PDK_CELL_PREFIX)_stdcell/verilog/$(PDK_CELL_PREFIX)_udp.v)
VERILOG_SOURCES += $(PDK_LIBS_REF)/$(PDK_CELL_PREFIX)_stdcell/verilog/$(PDK_CELL_PREFIX)_stdcell.v

# this gets copied in by the GDS action workflow
VERILOG_SOURCES += $(PWD)/gate_level_netlist.v

endif

# Allow sharing configuration between design and testbench via `include`:
COMPILE_ARGS 		+= -I$(SRC_DIR)

# Include the testbench sources:
VERILOG_SOURCES += $(PWD)/tb.v
TOPLEVEL = tb

# List test modules to run, separated by commas and without the .py suffix:
COCOTB_TEST_MODULES = test

# include cocotb's make rules to take care of the simulator setup
include $(shell cocotb-config --makefiles)/Makefile.sim
