#!/usr/bin/env bash
# usage: run.sh <job> <signal:width>...   e.g. run.sh host bus_we:1 bus_addr:16
# Proves, from reset with abc pdr, that the listed top-level signals of the RTL (read_slang) equal those of the same RTL after the
# synthesis flow's Yosys frontend and FSM recoding. The SRAM is replaced by a registered stub shared in behaviour by both copies.
set -e
JOB=$1; shift
D=$(cd "$(dirname "$0")" && pwd)
SRC=$D/../../../src
W=$D/work_$JOB
rm -rf "$W"; mkdir -p "$W"
EXPOSE=""; DECL=""; CONN_A=""; CONN_B=""; ASSERT=""
for s in "$@"; do
  n=${s%:*}; w=${s#*:}
  EXPOSE="$EXPOSE w:$n"
  DECL="$DECL  wire [$((w-1)):0] a_$n, b_$n;"$'\n'
  CONN_A="$CONN_A, .$n(a_$n)"; CONN_B="$CONN_B, .$n(b_$n)"
  ASSERT="$ASSERT  always @(*) assert (a_$n === b_$n);"$'\n'
done
cat > "$W/chk.v" <<EOV
module chk(input clk, input rst_n_in, input ena, input [7:0] ui_in, input [7:0] uio_in);
  reg init = 1'b1;
  always @(posedge clk) init <= 1'b0;
  wire rst_n = init ? 1'b0 : rst_n_in;
  wire [7:0] uo_a, uio_o_a, uio_e_a, uo_b, uio_o_b, uio_e_b;
$DECL  gold a (.ui_in(ui_in), .uo_out(uo_a), .uio_in(uio_in), .uio_out(uio_o_a), .uio_oe(uio_e_a), .ena(ena), .clk(clk), .rst_n(rst_n)$CONN_A);
  gate b (.ui_in(ui_in), .uo_out(uo_b), .uio_in(uio_in), .uio_out(uio_o_b), .uio_oe(uio_e_b), .ena(ena), .clk(clk), .rst_n(rst_n)$CONN_B);
$ASSERT
endmodule
EOV
sed -e "s#SRC_FILES#$(ls $SRC/*.sv | tr '\n' ' ')#g" -e "s#SRAM_STUB#$D/sram_stub.v#g" -e "s#CHK_V#$W/chk.v#" -e "s#EXPOSE_W#$EXPOSE#g" "$D/build.ys" > "$W/build.ys"
cat > "$W/chk.sby" <<EOS
[options]
mode prove
[engines]
abc pdr
[script]
read_rtlil chk.il
prep -top chk
[files]
chk.il
EOS
cd "${LIBRELANE:?set LIBRELANE to a LibreLane checkout with its Nix shell}"
time nix-shell --run "ulimit -s unlimited 2>/dev/null || ulimit -s \$(ulimit -Hs); cd $W && yosys -q -s build.ys && sby -f chk.sby"
