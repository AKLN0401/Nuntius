"""Scenario rig: one interface over the ISS and the RTL simulation, so a protocol scenario is
written once (protocols.py) and runs on both. A backend supplies one clock cycle (`clock`) and host
register access (`write`, `read`); everything else is shared.

Pads: protocol inputs are ui_in[7:3] (`ui`, bits already in place) and uio_in (`uio_in`); outputs of
the last cycle are in `uo`, `uio_out`, `uio_oe`. External devices (protocols.py) read the outputs
and set the inputs for the next cycle.
"""

import isa
from iss import Chip

FIFO_BASE = 0x7000


class Rig:
  def __init__(self):
    self.devices = []
    self.ui = 0
    self.uio_in = 0
    self.uo = 0
    self.uio_out = 0
    self.uio_oe = 0
    self.t = 0
    self.fifo_depth, self.lct_states = 4, 8
    self.trace = []  # one (uo, uio_out, uio_oe) per cycle

  async def clock(self):
    raise NotImplementedError

  def forget(self):
    """Drop devices, trace, and driven inputs before a fresh run on the same rig."""
    self.devices, self.trace, self.t = [], [], 0
    self.ui = self.uio_in = 0

  async def fresh(self):
    raise NotImplementedError

  async def write(self, addr, words):
    raise NotImplementedError

  async def read(self, addr, n=1):
    raise NotImplementedError

  async def cycle(self, n=1):
    for _ in range(n):
      await self.clock()
      self.t += 1
      self.trace.append((self.uo, self.uio_out, self.uio_oe))
      for d in self.devices:
        d.step(self)

  async def run_until(self, cond, limit):
    """Advance until cond() is true; fail if limit cycles pass first."""
    for _ in range(limit):
      if cond():
        return
      await self.cycle(1)
    assert cond(), "timeout after %d cycles" % limit

  # Chip configuration helpers (spec.md R4-R6, R26).
  async def load(self, e, words):
    await self.write(0x1000 * e, words)

  async def owner(self, pad, engine, lp):
    await self.write(0x6000 + 4 * pad, [(engine + 1) | (lp << 2)])

  async def insel(self, e, lp, pad):
    await self.write(0x6040 + 4 * (8 * e + lp), [pad])

  async def engine_cfg(self, e, div, shiftcfg=0):
    await self.write(0x4008 + 0x100 * e, [div])
    await self.write(0x400C + 0x100 * e, [shiftcfg])

  async def lane_cfg(self, e, reg, value):
    await self.write(0x5000 + 0x100 * e + reg, [value])

  async def start(self, e):
    await self.cycle(2)  # R12: a run write right after an instruction-memory write is ignored
    await self.write(0x4000 + 0x100 * e, [1])
    await self.cycle(4)

  async def halt(self, e):
    await self.write(0x4000 + 0x100 * e, [2])
    await self.cycle(4)  # the ISS applies a host action at the next clock; the RTL takes 4 after the last SCK

  async def tx_put(self, e, word):
    await self.write(FIFO_BASE + 0x10 * e, [word])

  async def tx_put_when_space(self, e, word):
    while (await self.levels())["tx%d" % e] >= self.fifo_depth:
      await self.cycle(50)
    await self.tx_put(e, word)

  async def rx_pop(self, e):
    return (await self.read(FIFO_BASE + 0x10 * e + 4))[0]

  async def levels(self):
    v = (await self.read(0x8000 + 0x0C))[0]
    return {"tx0": v & 15, "rx0": (v >> 4) & 15, "tx1": (v >> 8) & 15, "rx1": (v >> 12) & 15}

  async def rx_drain(self, e):
    lv = await self.levels()
    out = []
    for _ in range(lv["rx%d" % e]):
      out.append(await self.rx_pop(e))
    return out

  async def status(self):
    raise NotImplementedError

  async def err(self):
    return (await self.read(0x8004))[0]

  def pad_out(self, pad):
    """Value on output pad 0-14 as the pad flop shows it (bidirectional pads: value and enable)."""
    if pad <= 6:
      return (self.uo >> pad) & 1
    return (self.uio_out >> (pad - 7)) & 1

  def drive_ui(self, bit, val):
    """Set protocol input ui_in[bit] (bit 3-7)."""
    self.ui = (self.ui & ~(1 << bit)) | (val << bit)

  def drive_uio(self, bit, val):
    self.uio_in = (self.uio_in & ~(1 << bit)) | (val << bit)


class IssRig(Rig):
  """The cycle-accurate ISS as a backend. LctStates 8 and FifoDepth 4 match the chip defaults."""

  def __init__(self, lct_states=8, fifo_depth=4):
    super().__init__()
    self.lct_states, self.fifo_depth = lct_states, fifo_depth
    self.chip = Chip(lct_states=lct_states, fifo_depth=fifo_depth)

  async def clock(self):
    c = self.chip
    c.set_inputs(self.ui, self.uio_in)
    c.step()
    self.uo = c.uo_out & 0x7F
    self.uio_out = c.uio_out
    self.uio_oe = c.uio_oe

  async def fresh(self):
    self.forget()
    self.chip = Chip(lct_states=self.lct_states, fifo_depth=self.fifo_depth)

  async def write(self, addr, words):
    for i, w in enumerate(words):
      if FIFO_BASE <= addr < FIFO_BASE + 0x1000:
        self.chip.host_write(addr, w)
        await self.cycle(1)  # R19: one staged host word at a time
      else:
        self.chip.host_write(addr + 4 * i, w)

  async def status(self):
    return self.chip.status()

  async def read(self, addr, n=1):
    if FIFO_BASE <= addr < FIFO_BASE + 0x1000:
      return [self.chip.host_read(addr) for _ in range(n)]
    return [self.chip.host_read(addr + 4 * i) for i in range(n)]
