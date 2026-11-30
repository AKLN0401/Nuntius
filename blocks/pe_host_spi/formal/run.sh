#!/usr/bin/env bash
# Usage: run.sh [task ...]   (default: prove). Tasks: prove bmc cov_we cov_re_dummy cov_re_pre cov_pop cov_err
set -e
tasks=${*:-prove}
here=$(cd "$(dirname "$0")" && pwd)
cd "${LIBRELANE:?set LIBRELANE to a LibreLane checkout with its Nix shell}"
nix-shell --run "cd $here && sby -f host_spi.sby $tasks"
