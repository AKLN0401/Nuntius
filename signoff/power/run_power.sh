#!/usr/bin/env bash
# usage: run_power.sh <name> [novcd]   -> logs/power_<name>.log   (sims first via run_sim.sh)
cd "$(dirname "$0")"; D=$PWD
V=$D/vcd/$1.vcd; [ "$2" = novcd ] && V=
cd "${LIBRELANE:?set LIBRELANE to the librelane checkout}" && VCD=$V PDK_REF="${PDK_REF:?set PDK_REF}" nix-shell --run "sta -no_init -exit $D/power.tcl" > "$D/logs/power_$1.log" 2>&1
