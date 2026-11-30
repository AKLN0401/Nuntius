#!/usr/bin/env bash
# usage: run_sim.sh <testcase> <name>   (cocotb and Icarus on PATH, see test/README.md)
#   -> vcd/<name>.vcd, logs/sim_<name>.log
cd "$(dirname "$0")"
make -B COCOTB_TEST_MODULES=${MOD:-test} TESTS="$1\$\$" VCD="$PWD/vcd/$2.vcd" COCOTB_RESULTS_FILE="$PWD/logs/results_$2.xml" > "logs/sim_$2.log" 2>&1
grep -E "PASS|FAIL|TESTS=" "logs/sim_$2.log" | tail -5; ls -l "vcd/$2.vcd"
