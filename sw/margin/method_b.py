"""Method (b): a lane table with m steps of P clocks per bit and one extra step every K bits.

The counter (R23) counts bits and its hit stretches one bit by one step of P clocks, so the mean bit period is
m * P + P / K. The same counter is the only one the lane has, so the table cannot also count ones for bit
stuffing: the packet must contain no run of six ones. With 8 LCT states, m <= 4 (state = level * m + position).
"""

import asyncio

import lct
import protocols as pr
from rig import IssRig
from margin.usbwave import J, K, SE0, packet_words


def stretch_table(m):
  assert 2 <= m <= 4
  def rule(state, _sel2, hit, b):
    level, pos = divmod(state, m)
    if pos == 0:
      new = level if b else 1 - level
      return new * m + 1, new, 1, lct.CNT_INC
    if pos < m - 1:
      return state + 1, level, 0
    if hit:
      return state, level, 0, lct.CNT_CLEAR
    return level * m, level, 0
  return lct.build(2 * m, rule)


def wait_ticks(prog, n):
  while n > 0:
    d = min(31, n - 1)
    prog.set("x", 0, delay=d)
    n -= d + 1


def firmware(avg):
  """Lane runs the packet; on underrun (the tick after the last bit) the engine drives SE0 for 2 bits, J for 1."""
  prog = pr.Prog()
  prog.set("pins", 0b10)
  prog.set("pindirs", 0b11)
  prog.lane("tx")
  prog.wait(1, "lane", isa_flag("underrun"))
  prog.set("pins", 0)
  prog.lane("disable")
  wait_ticks(prog, round(2 * avg) - 1)
  prog.set("pins", 0b10)
  wait_ticks(prog, round(avg) - 1)
  prog.set("pindirs", 0)
  prog.label("halt").jmp("always", "halt")
  return prog.words()


def isa_flag(name):
  import isa
  return isa.LANE_FLAGS[name]


async def run(m, p, k_hits, payload, rig=None):
  rig = rig or IssRig()
  avg = m * p + p / k_hits
  words = packet_words(payload)
  await rig.owner(7, 0, 0)
  await rig.owner(8, 0, 1)
  await pr.lane_setup(rig, 0, stretch_table(m), [J, K, SE0, SE0], p=p, sel1=lct.SEL_HIT, k=k_hits,
                      lsr_t=32, attach=True)
  await rig.engine_cfg(0, 1)
  await rig.load(0, firmware(avg))
  for w in words[:rig.fifo_depth - 1]:
    await rig.tx_put(0, w)
  await rig.start(0)
  for w in words[rig.fifo_depth - 1:]:
    await rig.tx_put_when_space(0, w)
  await rig.run_until(lambda: len(rig.trace) > 50 and rig.uio_oe == 0 and any(o for _, _, o in rig.trace),
                      int(60 * (avg + 2) * (len(words) * 32 + 40)))
  return rig


def trace_for(m, p, k_hits, payload, **kw):
  return asyncio.run(run(m, p, k_hits, payload, **kw)).trace


def candidates(lo=36.0, hi=44.0):
  """(mean period, stretch step P, m, K) for every table this method can build; K = 0 means no stretch."""
  out = []
  for m in (2, 3, 4):
    for p in range(2, 60):
      out.append((m * p, p, m, 0))
      for k in range(1, 256):
        out.append((m * p + p / k, p, m, k))
  return [c for c in out if lo <= c[0] <= hi]
