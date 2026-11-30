"""Method (c): the engine restarts the lane phase once per symbol; the lane runs the USB NRZI and stuffing table.

LANE tx on an enabled lane restarts its phase (R20), so with 0.5 * period < P <= period the lane emits one
symbol tick P clocks after each restart. The symbol spacing is then the engine loop length, B or B + 1 clocks
chosen by one bit of a rotating 32-bit pattern. The table also emits EOP (SE0 SE0 J) when the LSR runs empty.
"""

import asyncio

import lct
import protocols as pr
from margin.dither import pad_delays, pattern_word, split_period
from rig import IssRig
from margin.usbwave import J, K, SE0, packet_words, runs_of


def usb_table():
  """States 0 and 1: line level J and K. States 2, 3, 4: first SE0, second SE0, J (event). sel2 = LSR empty, sel1 = hit."""
  def rule(state, sel2, hit, b):
    if state in (0, 1):
      if hit:
        return 1 - state, 1 - state, 0, lct.CNT_CLEAR
      if sel2:
        return 2, 2, 0, lct.CNT_CLEAR
      if b:
        return state, state, 1, lct.CNT_INC
      return 1 - state, 1 - state, 1, lct.CNT_CLEAR
    if state == 2:
      return 3, 2, 0
    if state == 3:
      return 4, 0, 0, lct.CNT_HOLD, 1
    return 4, 0, 0, lct.CNT_HOLD, 1
  return lct.build(5, rule)


def firmware(base, pattern, p, jp=0):
  """Engine program. Loop length is base clocks (base + 1 when the pattern bit is 1) for jump penalty jp."""
  prog = pr.Prog()
  prog.set("x", pattern & 0xFFFF)
  prog.in_("x", 16)
  prog.set("x", pattern >> 16)
  prog.in_("x", 16)
  # short path: LANE 1+d1, MOV, OUT, MOV, IN, JMP, SET, JMP event, JMP top 1+d2, plus 2 taken jumps
  d1, d2 = pad_delays(base - 9 - 2 * jp)
  prog.label("top").lane("tx", delay=d1)
  prog.mov("osr", "none", "isr")
  prog.out("x", 1)
  prog.mov("y", "none", "isr")
  prog.in_("y", 1)
  prog.jmp("!x", "short")
  prog.set("x", 0)
  prog.jmp("always", "join")
  prog.label("short").set("x", 0)
  prog.label("join").jmp("event", "done")
  prog.jmp("always", "top", delay=d2)
  prog.label("done").set("x", 0, delay=31)
  prog.set("x", 0, delay=31)
  prog.lane("disable")
  prog.label("end").jmp("always", "end")
  return prog.words()


async def run(period, payload, p=30, jp=0, rig=None):
  rig = rig or IssRig()
  if jp:
    from iss import Chip
    rig.chip = Chip(lct_states=8, fifo_depth=4, jump_penalty=jp)
  base, k = split_period(period)
  table = usb_table()
  await rig.owner(7, 0, 0)
  await rig.owner(8, 0, 1)
  await pr.lane_setup(rig, 0, table, [J, K, SE0, SE0], p=p, sel1=lct.SEL_HIT, sel2=lct.SEL_LSR_EMPTY, k=6,
                      lsr_t=32, attach=True)
  await rig.engine_cfg(0, 1)
  await rig.load(0, firmware(base, pattern_word(k), p, jp))
  words = packet_words(payload)
  for w in words[:rig.fifo_depth - 1]:
    await rig.tx_put(0, w)
  await rig.start(0)
  for w in words[rig.fifo_depth - 1:]:
    await rig.tx_put_when_space(0, w)
  await rig.run_until(lambda: len(rig.trace) > 50 and rig.uio_oe == 0 and any(o for _, _, o in rig.trace),
                      int(60 * (period + 2) * (len(words) * 32 + 40)))
  return rig


def trace_for(period, payload, **kw):
  return asyncio.run(run(period, payload, **kw)).trace
