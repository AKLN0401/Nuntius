#!/usr/bin/env bash
# Run all pe_fifo formal tasks inside the LibreLane Nix shell.
here=$(cd "$(dirname "$0")" && pwd)
cd "${LIBRELANE:?set LIBRELANE to a LibreLane checkout with its Nix shell}" && nix-shell --run "cd $here && sby -f fifo.sby"
