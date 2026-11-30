#!/usr/bin/env bash
# Replay a failing sby trace: debug.sh <task dir, e.g. lane_bmc8> <sig,sig,...>; run inside the Nix shell.
set -e
d=$1
cd "$d"
yosys-witness aiw2yw engine_0/trace.aiw model/design_aiger.ywa engine_0/t.yw > /dev/null
yosys -q -p "read_rtlil model/design.il; ${CONV:-async2sync}; chformal -lower; sim -r engine_0/t.yw -scope ${TOP:-f_lane} -vcd engine_0/t.vcd -w" > /dev/null 2>&1 || true
python3 - "$2" <<'PY'
import sys
want = sys.argv[1].split(',')
ids = {}; scope = []; t = 0; rows = {}
for l in open('engine_0/t.vcd'):
  l = l.strip()
  if l.startswith('$scope'): scope.append(l.split()[2])
  elif l.startswith('$upscope'): scope.pop()
  elif l.startswith('$var'):
    p = l.split()
    if '.'.join(scope[1:] + [p[4]]) in want or (len(scope) == 1 and p[4] in want): ids[p[3]] = '.'.join(scope[1:] + [p[4]])
  elif l.startswith('#'): t = int(l[1:])
  elif l and l[0] == 'b':
    v, i = l.split()
    if i in ids: rows.setdefault(t, {})[ids[i]] = v[1:]
  elif l and l[0] in '01xz' and l[1:] in ids: rows.setdefault(t, {})[ids[l[1:]]] = l[0]
for t in sorted(rows): print(t, rows[t])
PY
