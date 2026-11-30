#!/usr/bin/env python3
"""Recounts functional coverage from the DUT trace written by tb_pe_lane.sv (inputs plus observed outputs)."""
import sys
import cov
import vecio

trk = {0: cov.Tracker(8), 1: cov.Tracker(16)}
for line in open(sys.argv[1]):
  if line.strip():
    cfg16, mark, i, o = vecio.parse_trace(line)
    trk[cfg16].process(i, o, mark)
gaps = 0
for cfg16, name in ((1, "L16"), (0, "L8")):
  for n in cov.gaps(trk[cfg16].cnt):
    print("DUT_COVER_GAP %s.%s" % (name, n))
    gaps += 1
print("DUT_COVER_GAPS %d" % gaps)
