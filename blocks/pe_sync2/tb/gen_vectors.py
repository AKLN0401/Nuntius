# Columns (hex, one line per clock cycle):
#   rst_n pulse d1 d13 q1 q13 m1 m13
# rst_n: level driven for the cycle's rising edge. pulse: 1 = rst_n asserted low between
# this edge and the next, then restored. q*: expected after the edge. m*: expected after the pulse.
import os
import random
import sys
from model import Model

SEED = int(os.environ.get("SEED", "1"))
print("SEED", SEED)
rnd = random.Random(SEED)

W = {1: Model(1), 13: Model(13)}
cover = {}
lines = []
prev_d = {1: 0, 13: 0}
prev_q = {1: 0, 13: 0}
bit_rise = 0
last_rst = [1]
bit_fall = 0


def hit(name, cond=True):
  cover.setdefault(name, 0)
  if cond:
    cover[name] += 1


for w in (1, 13):
  for g in ("d_rise", "d_fall", "pulse_s1_set", "pulse_q_set", "rst_low_with_q_set", "q_nonzero"):
    hit("w%d_%s" % (w, g), False)
hit("w13_all_bits_rise", False)
hit("w13_all_bits_fall", False)
hit("pulse_with_rst_low", False)
hit("pulse_during_rst_high", False)
hit("rst_release_after_hold", False)


def cycle(rst_n, pulse, d1, d13):
  global bit_rise, bit_fall
  d = {1: d1, 13: d13}
  q = {}
  mid = {}
  for w in (1, 13):
    m = W[w]
    if d[w] & ~prev_d[w] & m.mask:
      hit("w%d_d_rise" % w)
    if ~d[w] & prev_d[w] & m.mask:
      hit("w%d_d_fall" % w)
    if not rst_n and prev_q[w]:
      hit("w%d_rst_low_with_q_set" % w)
    q[w] = m.step(rst_n, d[w])
    if q[w]:
      hit("w%d_q_nonzero" % w)
    if pulse:
      if m.s1:
        hit("w%d_pulse_s1_set" % w)
      if m.s2:
        hit("w%d_pulse_q_set" % w)
      mid[w] = m.async_reset()
    else:
      mid[w] = q[w]
    prev_q[w] = mid[w]
  bit_rise |= d13 & ~prev_d[13]
  bit_fall |= ~d13 & prev_d[13] & 0x1FFF
  if rst_n and last_rst[0] == 0 and (d1 or d13):
    hit("rst_release_after_hold")
  if pulse:
    hit("pulse_with_rst_low" if not rst_n else "pulse_during_rst_high")
  last_rst[0] = rst_n
  prev_d[1] = d1
  prev_d[13] = d13
  lines.append("%x %x %x %x %x %x %x %x" % (rst_n, pulse, d1, d13, q[1], q[13], mid[1], mid[13]))


# directed
cycle(0, 0, 0, 0)
cycle(0, 0, 1, 0x1FFF)
cycle(1, 0, 1, 0x1FFF)
for _ in range(4):
  cycle(1, 0, 0, 0)
for i in range(13):                       # single-cycle pulses, walking bit
  cycle(1, 0, i & 1, 1 << i)
  cycle(1, 0, 0, 0)
  cycle(1, 0, 0, 0)
for _ in range(4):                        # d toggles every cycle
  cycle(1, 0, 1, 0x1555)
  cycle(1, 0, 0, 0x0AAA)
for _ in range(3):                        # async reset with both stages set
  cycle(1, 0, 1, 0x1FFF)
  cycle(1, 0, 1, 0x1FFF)
  cycle(1, 1, 1, 0x1FFF)
  cycle(1, 0, 0, 0)                       # next edge must still see zeros in both stages
  cycle(1, 0, 0, 0)
cycle(1, 0, 1, 0x1FFF)
cycle(1, 1, 1, 0x1FFF)                    # only stage 1 holds fresh data after prior edge
cycle(1, 0, 1, 0x1FFF)
cycle(1, 0, 1, 0x1FFF)
cycle(0, 0, 1, 0x1FFF)                    # reset held across an edge
cycle(0, 1, 1, 0x1FFF)
cycle(1, 0, 1, 0x1FFF)
cycle(1, 0, 1, 0x1FFF)
cycle(1, 0, 1, 0x1FFF)
cycle(0, 0, 0, 0)
cycle(1, 0, 0, 0)

# random
for _ in range(4000):
  r = rnd.random()
  rst_n = 0 if r < 0.03 else 1
  pulse = 1 if rnd.random() < 0.08 else 0
  cycle(rst_n, pulse, rnd.getrandbits(1), rnd.getrandbits(13))

if bit_rise == 0x1FFF:
  hit("w13_all_bits_rise")
if bit_fall == 0x1FFF:
  hit("w13_all_bits_fall")

with open("vectors.txt", "w") as f:
  f.write("\n".join(lines) + "\n")

gap = 0
for k in sorted(cover):
  print("COVER", k, cover[k])
  if cover[k] == 0:
    gap = 1
print("VECTORS", len(lines))
sys.exit(gap)
