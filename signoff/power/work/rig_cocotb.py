# SPDX-License-Identifier: Apache-2.0
# RTL backend of the scenario rig (sw/rig.py): the host SPI port and the pads of the cocotb DUT.

import os
import sys

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, FallingEdge

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "sw"))
from rig import FIFO_BASE, Rig  # noqa: E402

SCK, CS_N, MOSI = 0, 1, 2
HALF = 8  # clk cycles per SCK phase; spec R1 needs at least 4


class CocotbRig(Rig):
  def __init__(self, dut):
    super().__init__()
    self.dut = dut
    self.fifo_depth = int(os.environ.get("FIFO_DEPTH", 4))
    self.lct_states = int(os.environ.get("LCT_STATES", 8))
    self.host = 1 << CS_N
    self.miso = 0

  async def clock(self):
    self.dut.ui_in.value = self.ui | self.host
    self.dut.uio_in.value = self.uio_in
    await FallingEdge(self.dut.clk)
    bits = str(self.dut.uo_out.value)  # MSB first
    assert set(bits[1:]) <= {"0", "1"}, "uo_out = %s at cycle %d" % (bits, self.t)
    self.uo = int(bits[1:], 2)
    self.miso = int(bits[0]) if bits[0] in "01" else None
    self.uio_out = int(self.dut.uio_out.value)
    self.uio_oe = int(self.dut.uio_oe.value)

  def host_bit(self, idx, val):
    self.host = (self.host & ~(1 << idx)) | (val << idx)

  async def reset(self, pulse_cycles=10):
    if not hasattr(self, "clk_started"):
      cocotb.start_soon(Clock(self.dut.clk, 16666, unit="ps").start())
      self.clk_started = True
    self.dut.ena.value = 1
    self.host = 1 << CS_N
    self.dut.ui_in.value = self.ui | self.host
    self.dut.uio_in.value = self.uio_in
    self.dut.rst_n.value = 0
    await ClockCycles(self.dut.clk, pulse_cycles)
    self.dut.rst_n.value = 1
    await self.cycle(16)

  async def fresh(self):
    self.forget()
    await self.reset()

  async def spi(self, tx, check_from=None):
    """One transaction: CS_n low, the bytes in tx, CS_n high. Returns the MISO bytes."""
    self.host_bit(CS_N, 0)
    await self.cycle(HALF)
    rx = []
    for index, byte in enumerate(tx):
      got = 0
      for i in range(7, -1, -1):
        self.host_bit(MOSI, (byte >> i) & 1)
        await self.cycle(HALF)
        if check_from is not None and index >= check_from:
          assert self.miso is not None, "MISO is X in the data phase at cycle %d" % self.t
        got = (got << 1) | (self.miso or 0)
        self.host_bit(SCK, 1)
        await self.cycle(HALF)
        self.host_bit(SCK, 0)
      rx.append(got)
    await self.cycle(HALF)
    self.host_bit(CS_N, 1)
    await self.cycle(HALF)
    return rx

  async def write(self, addr, words):
    def le(w):
      return [(w >> (8 * k)) & 0xFF for k in range(4)]
    if FIFO_BASE <= addr < FIFO_BASE + 0x1000:
      for w in words:  # R19: one staged word at a time
        await self.spi([0x02, addr >> 8, addr & 0xFF] + le(w))
    else:
      data = []
      for w in words:
        data += le(w)
      await self.spi([0x02, addr >> 8, addr & 0xFF] + data)

  async def read(self, addr, n=1):
    rx = await self.spi([0x03, addr >> 8, addr & 0xFF, 0] + [0] * (4 * n), check_from=3)
    d = rx[4:]
    return [sum(d[4 * i + k] << (8 * k) for k in range(4)) for i in range(n)]

  async def status(self):
    return (await self.spi([0x05, 0], check_from=1))[1]
