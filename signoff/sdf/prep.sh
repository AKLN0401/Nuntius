#!/usr/bin/env bash
# usage: prep.sh <final_dir> <corner> <outdir>
# Writes work copies of the netlist and SDF that Icarus can annotate:
#  - dots inside escaped identifiers (e.g. "\u_engine0.u_imem.u_sram") become underscores; Icarus cannot
#    resolve such an instance in an SDF path;
#  - VOLTAGE/PROCESS/TEMPERATURE header lines are dropped (no typical value, Icarus reports errors);
#  - the top-level INTERCONNECT cell is dropped unless INTERCONNECT=yes (Icarus annotates 63k interconnects
#    in super-linear time, over 8 CPU minutes without finishing);
#  - the SRAM cell blocks are dropped unless SRAM_SDF=yes (Icarus's SDF parser rejects the bus bit
#    A_DOUT[0] in IOPATH with a syntax error).
set -e
final=$1; corner=$2; out=$3
mkdir -p "$out"
perl -pe 's/(\\\S+)/(my $x = $1) =~ s{\.}{_}g; $x/ge' "$final/nl/tt_um_akln0401_nuntius.nl.v" > "$out/netlist.v"
perl -0777 -pe '
  s/^ \((VOLTAGE|PROCESS|TEMPERATURE) [^\n]*\n//mg;
  s/\\\./_/g;
  my @c = split /(?=^ \(CELL\n)/m, $_;
  $_ = join "", grep { !(($ENV{INTERCONNECT} ne "yes" && /\(INSTANCE\)/) || ($ENV{SRAM_SDF} ne "yes" && /\(CELLTYPE "RM_/)) } @c;
' "$final/sdf/$corner/tt_um_akln0401_nuntius__$corner.sdf" > "$out/design.sdf"
