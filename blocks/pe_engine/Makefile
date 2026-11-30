# Block commands: make lint | test-model | sim
# TOP is the RTL top module; the testbench top module is tb_$(TOP).
TOP ?= $(notdir $(CURDIR))
RTL ?= rtl
RTL_SRCS := $(wildcard $(RTL)/*.sv $(RTL)/*.v)
TB_SRCS := $(wildcard tb/*.sv tb/*.v)

.PHONY: lint test-model sim

lint:
	verilator --lint-only -Wall --top-module $(TOP) $(RTL_SRCS) ../pe_imem/rtl/pe_imem.sv ../../src/RM_IHPSG13_1P_256x32_c2_bm_bist.v

test-model:
	cd tb && python3 test_model.py

# gen_vectors.py writes tb/vectors.txt and gates stimulus coverage; the bench prints MISMATCHES <n>.
sim:
	cd tb && python3 gen_vectors.py > sim.log; s=$$?; cat sim.log; exit $$s
	iverilog -g2012 -DSIM -DPE_PC=dut.pc_q -o tb/sim.vvp -s tb_$(TOP) $(TB_SRCS) $(RTL_SRCS) ../pe_imem/rtl/pe_imem.sv $(wildcard ../../test/sram_model/*.v)
	cd tb && vvp -n sim.vvp | tee -a sim.log
	grep -q '^MISMATCHES 0$$' tb/sim.log && grep -q '^COVERGAPS_DUT 0$$' tb/sim.log && grep -q '^PC_COMPARE on$$' tb/sim.log
