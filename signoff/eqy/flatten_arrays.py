#!/usr/bin/env python3
# Rename netlist flops of unpacked-array registers from name[word][bit] to the flat name[word*W+bit] that read_slang gives the RTL.
import re, sys
# name: (word width, word count); read_slang puts word 0 in the most significant slot
ARRAYS = {"tbl_q": (10, 64), "mem_q": (32, 4), "owner_q": (5, 15), "insel_q": (4, 16)}
pat = re.compile(r"(\\\S*?\b(" + "|".join(ARRAYS) + r"))\[(\d+)\]\[(\d+)\] ")
def sub(m):
  w, n = ARRAYS[m.group(2)]
  return "%s[%d] " % (m.group(1), (n - 1 - int(m.group(3))) * w + int(m.group(4)))
for line in sys.stdin:
  sys.stdout.write(pat.sub(sub, line))
