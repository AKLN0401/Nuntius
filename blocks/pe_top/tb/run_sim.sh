#!/usr/bin/env bash
# Sweeps (FifoDepth, LctStates) over CONFIGS from the block directory. Each configuration regenerates
# tb/vectors.txt (gen_vectors.py gates stimulus coverage), builds the bench with those parameters and runs it.
# Usage: SEED=<n> tb/run_sim.sh <top> "<rtl and tb sources>" ; CONFIGS="4,8 2,16 4,16 2,8" by default.
top=$1
srcs=$2
SEED=${SEED:-20261122}
export SEED
configs=${CONFIGS:-"4,8 2,16 4,16 2,8"}
log=tb/sim.log
: > "$log"
fail=0
total=0
for c in $configs; do
  fd=${c%,*}
  ls=${c#*,}
  echo "=== CONFIG FifoDepth=$fd LctStates=$ls ===" | tee -a "$log"
  if ! (cd tb && FIFO_DEPTH=$fd LCT_STATES=$ls python3 gen_vectors.py) > tb/gen.log 2>&1; then
    cat tb/gen.log >> "$log"
    echo "COVERAGE GAP or generator error ($c)" | tee -a "$log"
    grep -E '^(GAP|Traceback|[A-Za-z]*Error)' tb/gen.log | head -12; tail -4 tb/gen.log
    fail=1
    continue
  fi
  cat tb/gen.log >> "$log"
  iverilog -g2012 -DSIM -P"tb_$top.FIFO_DEPTH=$fd" -P"tb_$top.LCT_STATES=$ls" -o tb/sim.vvp -s "tb_$top" $srcs || exit 1
  (cd tb && vvp -n sim.vvp "+SEED=$SEED") > tb/run.log 2>&1
  cat tb/run.log >> "$log"
  head -45 tb/run.log
  n=$(grep '^MISMATCHES' tb/run.log | tail -1 | awk '{print $2}')
  total=$((total + ${n:-1}))
  gen_cycles=$(grep '^CYCLES' tb/gen.log | tail -1 | awk '{print $2}')
  run_cycles=$(grep '^CYCLES' tb/run.log | tail -1 | awk '{print $2}')
  if [ -z "$gen_cycles" ] || [ "$gen_cycles" != "$run_cycles" ]; then
    echo "CYCLE COUNT MISMATCH ($c): generator ${gen_cycles:-none}, bench ${run_cycles:-none}" | tee -a "$log"
    total=$((total + 1))
  fi
done
echo "MISMATCHES $total" | tee -a "$log"
[ "$fail" -eq 0 ] && [ "$total" -eq 0 ]
