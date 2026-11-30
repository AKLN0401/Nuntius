"""Chip firmware that turns packed (TMS, TDI) pairs into JTAG clocks and packs the sampled TDO bits back.

Command, written to the TX FIFO of engine 0: a header (bits 15:0 = clocks - 1, bit 16 = push the partial
result word at the end), then one word per 16 clocks with (TMS, TDI) pairs, TMS in the even bit. Every
clock samples TDO while TCK is high, which is the value TDO held before the edge. Autopush sends each
full 32-sample word to the RX FIFO, first sample in bit 0; a partial last word holds its n samples in the
top n bits. Logical outputs: 0 TMS, 1 TDI, 2 TCK; logical input 0 is TDO. TCK idles low.
"""

from protocols import Prog

DIV = 5
SHIFTCFG = 0x4000  # ISR autopush at 32 bits
MAX_STEPS = 16


def jtag_bridge_prog():
  p = Prog()
  p.set("pins", 0)
  p.label("cmd").pull()
  p.set("y", 0)
  p.mov("isr", "none", "y")
  p.out("x", 16)
  p.out("y", 1)
  p.mov("t", "none", "y")
  p.out("null", 15)
  p.label("clk").pull(ifempty=True)
  p.out("y", 2)
  p.mov("pins", "none", "y", delay=1)
  p.add("y", 4)
  p.mov("pins", "none", "y", delay=1)
  p.in_("pins", 1)
  p.add("y", -4)
  p.mov("pins", "none", "y")
  p.jmp("x--", "clk")
  p.mov("y", "none", "t")
  p.jmp("!y", "cmd")
  p.push()
  p.jmp("always", "cmd")
  return p.words()


def command_words(clocks):
  n = len(clocks)
  words = [(n - 1) | ((n % 32 != 0) << 16)]
  for base in range(0, n, 16):
    w = 0
    for k, (tms, tdi) in enumerate(clocks[base:base + 16]):
      w |= (tms << (2 * k)) | (tdi << (2 * k + 1))
    words.append(w)
  return words


def result_bits(words, n):
  bits = []
  for i, w in enumerate(words):
    m = min(32, n - 32 * i)
    shift = 32 - m
    bits += [(w >> (shift + k)) & 1 for k in range(m)]
  return bits


class JtagBridge:
  def __init__(self, rig, div=DIV, poll=20):
    self.rig, self.div, self.poll = rig, div, poll
    self.batches = 0
    self.clocks = 0

  async def setup(self):
    rig = self.rig
    await rig.owner(0, 0, 2)  # TCK
    await rig.owner(1, 0, 0)  # TMS
    await rig.owner(2, 0, 1)  # TDI
    await rig.insel(0, 0, 0)  # TDO <- ui_in[3]
    await rig.engine_cfg(0, self.div, SHIFTCFG)
    await rig.load(0, jtag_bridge_prog())
    await rig.start(0)

  async def run(self, clocks):
    per = MAX_STEPS * (self.rig.fifo_depth - 1)
    out = []
    for i in range(0, len(clocks), per):
      out += await self.batch(clocks[i:i + per])
    return out

  async def batch(self, clocks):
    rig = self.rig
    for w in command_words(clocks):
      await rig.tx_put(0, w)
    words = []
    for _ in range((len(clocks) + 31) // 32):
      while not (await rig.status()) & 0x10:
        await rig.cycle(self.poll)
      words.append(await rig.rx_pop(0))
    self.batches += 1
    self.clocks += len(clocks)
    return result_bits(words, len(clocks))
