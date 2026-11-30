#!/usr/bin/env bash
# usage: run.sh <final_dir> <corner> [test regex]   logs to logs/<corner>.log
cd "$(dirname "$0")"
mkdir -p logs
PATH=../../.venv/bin:$PATH PDK_ROOT=${PDK_ROOT:-$HOME/.ciel/ciel/ihp-sg13/versions/89d42ee6d2fd9b50b86a1aada6fee6673c3e6008} \
  /usr/bin/time -p make -B FINAL="$(cd "$1" && pwd)" CORNER="$2" ${3:+TESTS="$3"} > "logs/$2${4:+_$4}.log" 2>&1
