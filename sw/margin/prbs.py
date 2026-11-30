"""F2: PRBS from the lane CRC unit fed with zeros, read by the engine with MOV CRC.

The lane runs one table entry (adv = 1) so each step shifts one zero from the LSR into the CRC (R23, R27); the
engine rewrites the LSR before it can run empty (R24, R25). One engine iteration reads R fresh bits and takes
exactly R * P ticks, so the stream is contiguous.
"""

import asyncio

import lct
import protocols as pr
from rig import IssRig

# n: (CRC width, number of fresh bits a read can take, polynomial for the O.150 order, literal polynomial)
POLY_RECIPROCAL = {7: 0x03, 15: 0x0003, 31: 0x00000009}  # x^n + x^(n-k) + 1 without the x^n term
POLY_LITERAL = {7: 0x41, 15: 0x4001, 31: 0x10000001}  # x^n + x^k + 1 without the x^n term
LOW_TAP = {"reciprocal": {7: 1, 15: 1, 31: 3}, "literal": {7: 0, 15: 0, 31: 0}}  # register bits below the raw window


def table():
  return lct.build(1, lambda state, sel2, sel1, sel0: (0, 0, 1))


def head_ticks(skip, zero):
  """Ticks of one read: the CRC read, the IN, and the LSR rewrite (zero: 'none', 'y', or 'x' = SET x, 0 first)."""
  return (3 if skip else 1) + 1 + {"none": 0, "y": 1, "x": 2}[zero]


def read_head(prog, skip, r, zero, pad=0):
  """Emit one read slot head; the last instruction carries `pad` delay ticks."""
  if skip:
    prog.mov("osr", "none", "crc")
    prog.out("null", skip)
    prog.out("x", r)
  else:
    prog.mov("x", "none", "crc")
  if zero == "none":
    prog.in_("x", r, delay=pad)
  elif zero == "y":
    prog.in_("x", r)
    prog.mov("lsr", "none", "y", delay=pad)
  else:
    prog.in_("x", r)
    prog.set("x", 0)
    prog.mov("lsr", "none", "x", delay=pad)


def generator_firmware(n, convention, r, p, seed, jp=0):
  """Read r fresh bits every r * p ticks into the ISR (autopush sends the word to the RX FIFO)."""
  skip = LOW_TAP[convention][n]
  prog = pr.Prog()
  prog.set("x", seed)
  prog.mov("crc", "none", "x")
  prog.set("y", 0)
  prog.mov("lsr", "none", "y")
  prog.lane("crcon")
  prog.lane("tx")
  pad = r * p - head_ticks(skip, "y") - 1 - jp
  assert pad >= 0, "loop of %d instructions does not fit in %d ticks" % (head_ticks(skip, "y") + 1, r * p)
  prog.label("top")
  read_head(prog, skip, r, "y")
  prog.jmp("always", "top", delay=pad)
  return prog.words()


async def capture(n, convention, r, p, cycles, seed=0xACE1, thr=32, jp=0):
  """Run the generator and drain the RX FIFO every cycle. Returns the words, the cycle of each, and the chip."""
  rig = IssRig()
  if jp:
    from iss import Chip
    rig.chip = Chip(lct_states=8, fifo_depth=4, jump_penalty=jp)
  poly = (POLY_RECIPROCAL if convention == "reciprocal" else POLY_LITERAL)[n]
  await pr.lane_setup(rig, 0, table(), [pr.USB_J, pr.USB_K, pr.USB_SE0, pr.USB_SE0], p=p, lsr_t=32, crc=(poly, n))
  await rig.engine_cfg(0, 1, shiftcfg=(1 << 14) | (1 << 13) | ((thr & 31) << 8))
  await rig.load(0, generator_firmware(n, convention, r, p, seed, jp))
  await rig.start(0)
  chip = rig.chip
  words, stamps = [], []
  for _ in range(cycles):
    chip.step()
    while chip.rxf[0].level():
      words.append(chip.host_read(0x7004))
      stamps.append(chip.cycle_count)
  return words, stamps, chip


def words_to_bits(words, width=32):
  """Words are MSB first: the oldest bit is the top bit."""
  return [(w >> (width - 1 - i)) & 1 for w in words for i in range(width)]


def run(n, convention, r, p, cycles, thr=32, jp=0):
  return asyncio.run(capture(n, convention, r, p, cycles, thr=thr, jp=jp))


# ---- Word comparator: engine 0 reads and sends words, engine 1 regenerates and compares ----------------

def reload_modes(reads, r, p, first):
  """LSR holds 32 zeros; with a word of reads * r * p steps under 32 it needs a rewrite only once per word."""
  every_slot = reads * r * p >= 32
  return [first if (every_slot or i == 0) else "none" for i in range(reads)]


def sender_firmware(n, convention, r, p, reads, every, seed):
  """Per word: `reads` slots of r*p ticks. The last slot adds 1 to the word every `every` words, then pushes it
  to the other engine."""
  skip, slot = LOW_TAP[convention][n], r * p
  modes = reload_modes(reads, r, p, "y")
  head = head_ticks(skip, modes[-1])
  d_ok, d_bad = slot - head - 5, slot - head - 9
  assert d_bad >= 0, "last slot of %d ticks is too short for %d" % (slot, head + 9)
  prog = pr.Prog()
  prog.set("x", seed)
  prog.mov("crc", "none", "x")
  prog.set("y", 0)
  prog.mov("lsr", "none", "y")
  prog.set("t", every - 1)
  prog.lane("crcon")
  prog.lane("tx")
  prog.label("top")
  for i in range(reads):
    read_head(prog, skip, r, modes[i], pad=slot - head_ticks(skip, modes[i]) if i < reads - 1 else 0)
  prog.mov("x", "none", "t")
  prog.jmp("x--", "ok")
  prog.mov("x", "none", "isr")
  prog.add("x", 1)
  prog.mov("isr", "none", "x")
  prog.set("t", every - 1)
  prog.jmp("always", "send", delay=d_bad)
  prog.label("ok").mov("t", "none", "x", delay=d_ok)
  prog.label("send").push(other=True)
  prog.jmp("always", "top")
  return prog.words()


def checker_firmware(n, convention, r, p, reads, seed, lead):
  skip, slot = LOW_TAP[convention][n], r * p
  modes = reload_modes(reads, r, p, "x")
  head = head_ticks(skip, modes[-1])
  d_ok, d_err = slot - head - 6, slot - head - 9
  assert d_err >= 0, "last slot of %d ticks is too short for %d" % (slot, head + 9)
  prog = pr.Prog()
  prog.set("t", 0)
  prog.set("x", 0, delay=lead)
  prog.set("x", seed)
  prog.mov("crc", "none", "x")
  prog.set("x", 0)
  prog.mov("lsr", "none", "x")
  prog.lane("crcon")
  prog.lane("tx")
  prog.label("top")
  for i in range(reads):
    read_head(prog, skip, r, modes[i], pad=slot - head_ticks(skip, modes[i]) if i < reads - 1 else 0)
  prog.pull()
  prog.mov("y", "none", "osr")
  prog.mov("x", "none", "isr")
  prog.in_("null", 32)
  prog.jmp("x!=y", "err")
  prog.jmp("always", "top", delay=d_ok)
  prog.label("err").mov("x", "none", "t")
  prog.add("x", 1)
  prog.mov("t", "none", "x")
  prog.jmp("always", "top", delay=d_err)
  return prog.words()


async def compare(n, convention, r, p, reads, every, cycles, lead=24):
  rig = IssRig()
  poly = (POLY_RECIPROCAL if convention == "reciprocal" else POLY_LITERAL)[n]
  seed = 0xACE1
  for e in (0, 1):
    await pr.lane_setup(rig, e, table(), [pr.USB_J, pr.USB_K, pr.USB_SE0, pr.USB_SE0], p=p, lsr_t=32, crc=(poly, n))
    await rig.engine_cfg(e, 1, shiftcfg=(1 << 13))
  await rig.load(0, sender_firmware(n, convention, r, p, reads, every, seed))
  await rig.load(1, checker_firmware(n, convention, r, p, reads, seed, lead))
  await rig.start(0)
  await rig.start(1)
  for _ in range(cycles):
    rig.chip.step()
  chip = rig.chip
  return {"errors": chip.engines[1].t, "stalled": chip.engines[1].pc, "err_flags": chip.err, "chip": chip}
