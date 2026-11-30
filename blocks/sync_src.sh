#!/usr/bin/env bash
# Copy the verified block RTL into src/ for the TT flow; blocks/ stays the source of truth.
set -euo pipefail
cd "$(dirname "$0")"
files=(
  pe_top/rtl/tt_um_akln0401_nuntius.sv
  pe_sync2/rtl/pe_sync2.sv
  pe_host_spi/rtl/pe_host_spi.sv
  pe_imem/rtl/pe_imem.sv
  pe_engine/rtl/pe_engine.sv
  pe_engine/rtl/pe_engine_exec.sv
  pe_lane/rtl/pe_lane.sv
  pe_lane/rtl/pe_lane_cfg.sv
  pe_lane/rtl/pe_lane_lct.sv
  pe_lane/rtl/pe_lane_timer.sv
  pe_fifo/rtl/pe_fifo.sv
  pe_crossbar/rtl/pe_crossbar.sv
  pe_chipregs/rtl/pe_chipregs.sv
)
for f in "${files[@]}"; do
  cp "$f" ../src/
done
