#!/usr/bin/env bash
# usage: run.sh <netlist.nl.v> [out_dir]
set -e
D=$(cd "$(dirname "$0")" && pwd)
OUT=${2:-$D/work}
SRC=$D/../../src
rm -rf "$OUT"; mkdir -p "$OUT"
NL=$OUT/netlist_nophys.v
grep -vE '^ *sg13cmos5l_(fill|decap|antennanp|tap|filltie|endcap)\w* ' "$1" > "$NL"
sed -e "s#SRC_FILES#$(ls $SRC/*.sv | tr '\n' ' ')#" -e "s#SRAM_BB#$D/sram_bb.v#" -e "s#ART_BB#$SRC/nuntius_art.v $SRC/nuntius_cat.v#" \
    -e "s#CELLS_V#$D/cells.v#" -e "s#NETLIST#$NL#" "$D/nuntius.eqy.in" > "$OUT/nuntius.eqy"
cd "${LIBRELANE:?set LIBRELANE to a LibreLane checkout with its Nix shell}"
time nix-shell --run "ulimit -s unlimited 2>/dev/null || ulimit -s $(ulimit -Hs); cd $OUT && eqy -f -d eqy_run nuntius.eqy" 
