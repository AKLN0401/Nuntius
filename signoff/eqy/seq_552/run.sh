#!/usr/bin/env bash
# usage: run.sh <netlist.nl.v> [out_dir]
# Sequential miter from reset, proved with ABC PDR: the RTL and the netlist drive the same inputs, reset is asserted in the first
# two cycles, and the registered instruction-memory pins and the divider counters must match on every cycle. The SRAM read data of each
# engine is a free input shared by both copies, and a stub register records its control and address pins.
set -e
D=$(cd "$(dirname "$0")" && pwd)
E=$D/..
OUT=${2:-$D/work}
SRC=$E/../../src
rm -rf "$OUT"; mkdir -p "$OUT"
NL=$OUT/netlist_nophys.v
grep -vE '^ *sg13cmos5l_(fill|decap|antennanp|tap|filltie|endcap)\w* ' "$1" > "$NL"
SIGS=${SIGS:-"u_engine0.u_imem.u_sram.pins_q:11 u_engine1.u_imem.u_sram.pins_q:11 u_engine0.div_cnt_q:16 u_engine1.div_cnt_q:16"}
EXPOSE=""; DECL=""; CONN_A=""; CONN_B=""; ASSERT=""
i=0
for s in $SIGS; do
  n=${s%:*}; w=${s#*:}
  for ((b = 0; b < w; b++)); do
    EXPOSE="$EXPOSE w:$n?$b?"
    DECL="$DECL  wire a_$i, b_$i;"$'\n'
    CONN_A="$CONN_A, .\\$n[$b] (a_$i)"; CONN_B="$CONN_B, .\\$n[$b] (b_$i)"
    ASSERT="$ASSERT  always @(*) if (!init) assert (a_$i === b_$i);"$'\n'
    i=$((i+1))
  done
done
cat > "$OUT/chk.v" <<EOV
module chk(input clk, input rst_n_in, input ena, input [7:0] ui_in, input [7:0] uio_in, input [31:0] dout0, input [31:0] dout1);
  reg [1:0] init_q = 2'b11;
  always @(posedge clk) init_q <= {init_q[0], 1'b0};
  wire init = |init_q;
  wire rst_n = init ? 1'b0 : rst_n_in;
  wire [7:0] uo_a, uio_o_a, uio_e_a, uo_b, uio_o_b, uio_e_b;
$DECL  gold a (.ui_in(ui_in), .uo_out(uo_a), .uio_in(uio_in), .uio_out(uio_o_a), .uio_oe(uio_e_a), .ena(ena), .clk(clk), .rst_n(rst_n), .\\u_engine0.u_imem.u_sram.A_DOUT (dout0), .\\u_engine1.u_imem.u_sram.A_DOUT (dout1)$CONN_A);
  gate b (.ui_in(ui_in), .uo_out(uo_b), .uio_in(uio_in), .uio_out(uio_o_b), .uio_oe(uio_e_b), .ena(ena), .clk(clk), .rst_n(rst_n), .\\u_engine0.u_imem.u_sram.A_DOUT (dout0), .\\u_engine1.u_imem.u_sram.A_DOUT (dout1)$CONN_B);
$ASSERT
endmodule
EOV
sed -e "s#SRC_FILES#$(ls $SRC/*.sv | tr '\n' ' ')#g" -e "s#SRAM_STUB#$D/sram_stub.v#g" -e "s#ART_BB#$SRC/nuntius_art.v $SRC/nuntius_cat.v#" \
    -e "s#CELLS_V#$E/cells.v#" -e "s#NETLIST#$NL#" -e "s#CHK_V#$OUT/chk.v#" -e "s#EXPOSE_W#$EXPOSE#g" "$D/build.ys" > "$OUT/build.ys"
cat > "$OUT/chk.sby" <<EOS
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
time nix-shell --run "ulimit -s unlimited 2>/dev/null || ulimit -s \$(ulimit -Hs); cd $OUT && yosys -q -s build.ys && sby -f chk.sby"
