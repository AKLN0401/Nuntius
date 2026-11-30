# Block commands: make lint | test-model | sim
# TOP is the RTL top module; the testbench top module is tb_$(TOP).
TOP ?= tt_um_akln0401_nuntius
RTL ?= rtl
RTL_SRCS := $(wildcard $(RTL)/*.sv $(RTL)/*.v ../pe_sync2/rtl/*.sv ../pe_host_spi/rtl/*.sv ../pe_imem/rtl/*.sv ../pe_engine/rtl/*.sv ../pe_lane/rtl/*.sv ../pe_fifo/rtl/*.sv ../pe_crossbar/rtl/*.sv ../pe_chipregs/rtl/*.sv)
TB_SRCS := $(wildcard tb/*.sv tb/*.v)

.PHONY: lint test-model sim

lint:
	verilator --lint-only -Wall --top-module $(TOP) $(RTL_SRCS) ../../src/RM_IHPSG13_1P_256x32_c2_bm_bist.v

test-model:
	cd tb && python3 test_model.py

# tb/run_sim.sh sweeps CONFIGS ("FifoDepth,LctStates" pairs): gen_vectors.py (coverage gate), build, run.
# SEED=<n> make sim replays; the bench prints MISMATCHES <n> per configuration and the script a total.
sim:
	bash tb/run_sim.sh $(TOP) "$(TB_SRCS) $(RTL_SRCS) $(wildcard ../../test/sram_model/*.v)"
