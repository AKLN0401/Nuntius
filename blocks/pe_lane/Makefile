# Block commands: make lint | test-model | sim
# TOP is the RTL top module; the testbench top module is tb_$(TOP).
TOP ?= $(notdir $(CURDIR))
RTL ?= rtl
RTL_SRCS := $(wildcard $(RTL)/*.sv $(RTL)/*.v)
TB_SRCS := $(wildcard tb/*.sv tb/*.v)

.PHONY: lint test-model sim

lint:
	verilator --lint-only -Wall --top-module $(TOP) $(RTL_SRCS)

test-model:
	cd tb && python3 test_model.py

# gen_vectors.py writes tb/vectors.txt and gates stimulus coverage; the bench prints MISMATCHES <n>.
sim:
	cd tb && python3 gen_vectors.py > sim.log; s=$$?; cat sim.log; exit $$s
	iverilog -g2012 -o tb/sim.vvp -s tb_$(TOP) $(TB_SRCS) $(RTL_SRCS)
	cd tb && vvp -n sim.vvp | tee -a sim.log
	cd tb && python3 cov_check.py dut_trace.txt | tee -a sim.log
	grep -q '^DUT_COVER_GAPS 0$$' tb/sim.log
	grep -q '^MISMATCHES 0$$' tb/sim.log

.PHONY: lint-bad-states
lint-bad-states:
	! verilator --lint-only -Wall -Wno-UNUSEDSIGNAL -Wno-DECLFILENAME --top-module bad_states tb/neg/bad_states.sv $(RTL_SRCS) > tb/neg/lint.log 2>&1
	grep -q 'LctStates' tb/neg/lint.log
