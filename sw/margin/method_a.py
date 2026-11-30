"""Method (a): the engine bit-bangs USB NRZI and stuffing; a second engine paces the bit slots.

Engine 0 writes the pads once per pace flag (IRQ 0) and computes the next level in the idle time. Engine 1 sets the
flag every B or B + 1 clocks, choosing by one bit of a rotating 32-bit pattern kept in its ISR. One engine alone
runs out of registers: X is the data bit, Y the count of ones, the ISR the bit count, the OSR the data, and the
pattern bit needs the OSR to be extracted.
"""

import asyncio

import protocols as pr
from margin.dither import pad_delays, pattern_word, split_period
from rig import IssRig
from margin.usbwave import packet_words

PIN_J, PIN_K, PIN_SE0 = 0b10, 0b01, 0b00  # logical pin 1 = B, pin 0 = A


def bitbang_firmware(nbits):
  prog = pr.Prog()
  prog.set("pins", PIN_J)
  prog.set("pindirs", 0b11)
  prog.set("y", 6)
  prog.set("x", nbits)
  prog.mov("isr", "none", "x")
  prog.jmp("always", "S_J")
  for name, other, pins in (("J", "K", PIN_J), ("K", "J", PIN_K)):
    prog.label("S_" + name).wait(1, "irq", 0)
    prog.set("pins", pins)
    prog.irq("clear", 0)
    prog.jmp("!y", "stuff_" + name)
    prog.mov("x", "none", "isr")
    prog.jmp("x--", "have_" + name)
    prog.jmp("always", "eop")
    prog.label("have_" + name).mov("isr", "none", "x")
    prog.out("x", 1)
    prog.jmp("!x", "zero_" + name)
    prog.jmp("y--", "S_" + name)
    prog.label("zero_" + name).set("y", 6)
    prog.jmp("always", "S_" + other)
    prog.label("stuff_" + name).set("y", 6)
    prog.jmp("always", "S_" + other)
  prog.label("eop")
  for pins in (PIN_SE0, PIN_SE0, PIN_J):
    prog.wait(1, "irq", 0)
    prog.set("pins", pins)
    prog.irq("clear", 0)
  prog.wait(1, "irq", 0)
  prog.irq("clear", 0)
  prog.set("pindirs", 0)
  prog.label("halt").jmp("always", "halt")
  return prog.words()


def pacer_firmware(base, pattern, jp=0):
  """Sets IRQ 0 every base clocks (base + 1 when the rotating pattern bit is 1)."""
  prog = pr.Prog()
  prog.set("x", pattern & 0xFFFF)
  prog.in_("x", 16)
  prog.set("x", pattern >> 16)
  prog.in_("x", 16)
  d1, d2 = pad_delays(base - 8 - 2 * jp)
  prog.label("top").irq("set", 0, delay=d1)
  prog.mov("osr", "none", "isr")
  prog.out("x", 1)
  prog.mov("y", "none", "isr")
  prog.in_("y", 1)
  prog.jmp("!x", "short")
  prog.set("x", 0)
  prog.jmp("always", "join")
  prog.label("short").set("x", 0)
  prog.label("join").jmp("always", "top", delay=d2)
  return prog.words()


async def run(period, payload, jp=0, rig=None):
  rig = rig or IssRig()
  if jp:
    from iss import Chip
    rig.chip = Chip(lct_states=8, fifo_depth=4, jump_penalty=jp)
  base, k = split_period(period)
  words = packet_words(payload)
  await rig.owner(7, 0, 0)
  await rig.owner(8, 0, 1)
  await rig.engine_cfg(0, 1, shiftcfg=1 << 6)
  await rig.engine_cfg(1, 1)
  await rig.load(0, bitbang_firmware(32 * len(words)))
  await rig.load(1, pacer_firmware(base, pattern_word(k), jp))
  for w in words[:rig.fifo_depth - 1]:
    await rig.tx_put(0, w)
  await rig.start(0)
  await rig.start(1)
  for w in words[rig.fifo_depth - 1:]:
    await rig.tx_put_when_space(0, w)
  await rig.run_until(lambda: len(rig.trace) > 50 and rig.uio_oe == 0 and any(o for _, _, o in rig.trace),
                      int(60 * (period + 2) * (len(words) * 32 + 40)))
  return rig


def trace_for(period, payload, **kw):
  return asyncio.run(run(period, payload, **kw)).trace
