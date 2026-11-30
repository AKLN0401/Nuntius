#!/usr/bin/env python3
# Rewrite an Icarus VCD as single-bit pin channels (sigrok's VCD input reads only 1-bit signals).
import sys

src, dst = sys.argv[1], sys.argv[2]
buses = {"uo_out": "o", "uio_out": "b", "ui_in": "i", "uio_in": "u", "uio_oe": "e"}
ids = {}
scope = []
with open(src) as f:
  lines = iter(f)
  for line in lines:
    tok = line.split()
    if tok[:1] == ["$scope"]:
      scope.append(tok[2])
    elif tok[:1] == ["$upscope"]:
      scope.pop()
    elif tok[:1] == ["$var"] and scope == ["tb"] and tok[4] in buses:
      ids[tok[3]] = (buses[tok[4]], int(tok[2]))
    elif tok[:1] == ["$enddefinitions"]:
      break
  with open(dst, "w") as out:
    out.write("$timescale 1ps $end\n$scope module tb $end\n")
    for prefix, width in ids.values():
      for b in range(width):
        out.write(f"$var wire 1 {prefix}{b} {prefix}{b} $end\n")
    out.write("$upscope $end\n$enddefinitions $end\n")
    state = {}
    t = None
    for line in lines:
      if line.startswith("#"):
        t = line.strip()
        continue
      if line.startswith("b"):
        val, ident = line.split()
        if ident not in ids:
          continue
        prefix, width = ids[ident]
        bits = val[1:].rjust(width, "0").replace("x", "0").replace("z", "0")
        changes = []
        for b in range(width):
          v = bits[width - 1 - b]
          if state.get((prefix, b)) != v:
            state[(prefix, b)] = v
            changes.append(f"{v}{prefix}{b}\n")
        if changes:
          out.write(t + "\n" + "".join(changes))
