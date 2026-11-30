#!/usr/bin/env bash
# Runs every formal task for pe_lane. Usage: ./run.sh   (from anywhere; enters LibreLane's Nix shell once per task)
set -e
here=$(cd "$(dirname "$0")" && pwd)
lib=${LIBRELANE:?set LIBRELANE to a LibreLane checkout with its Nix shell}
run() { (cd "$lib" && nix-shell --run "cd $here && sby -f $1.sby $2 2>&1 | grep -E 'SBY.*(asserted|DONE|Elapsed clock)'"); }
for t in prove8 prove16 lcov1 lcov2 lcov3 lcov4; do echo "lct $t"; run lct $t || true; done
for t in prove8 prove16 bmc8 cov1 cov2 cov3 cov4 cov5 cov6 cov7 cov8; do echo "lane $t"; run lane $t || true; done
