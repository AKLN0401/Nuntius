# SPDX-License-Identifier: Apache-2.0
# Chip tests of sw/protocols_sirc.py: Sony SIRC infrared transmitter and receiver at time scale 1/10, envelope only.
# Each scenario runs on the ISS and on the RTL, checked on the pad by an oracle written from the SIRC description (from
# memory, no Sony document read), and the observables must match. A transmit scenario is four frames (18 ms).

import os
import sys

import cocotb

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "sw"))
import protocols_sirc as sc  # noqa: E402
from rig import IssRig  # noqa: E402
from rig_cocotb import CocotbRig  # noqa: E402

R = sc.rx_frame
GOOD = R(12, 0x15, 0x0F)


def run_sync(coro):
  """Drive a coroutine that never suspends (the ISS rig) to completion."""
  try:
    coro.send(None)
  except StopIteration as stop:
    return stop.value
  raise RuntimeError("scenario suspended on the ISS")


async def both(dut, scn, **kw):
  expected = run_sync(scn(IssRig(lct_states=int(os.environ.get("LCT_STATES", 8)),
                                 fifo_depth=int(os.environ.get("FIFO_DEPTH", 4))), **kw))
  rig = CocotbRig(dut)
  await rig.reset()
  got = await scn(rig, **kw)
  assert got == expected, "RTL %r differs from ISS %r" % (got, expected)


@cocotb.test()
async def test_sirc_tx_12_15_20_bit_and_repeat(dut):
  await both(dut, sc.scn_sirc_tx)


@cocotb.test()
async def test_sirc_tx_extremes(dut):
  await both(dut, sc.scn_sirc_tx, frames=sc.TX_EXTREMES)


@cocotb.test()
async def test_sirc_rx_12_15_20_bit(dut):
  await both(dut, sc.scn_sirc_rx)


@cocotb.test()
async def test_sirc_rx_timing_tolerance(dut):
  await both(dut, sc.scn_sirc_rx, frames=(R(12, 0x15, 0x0F, scale=0.85), R(15, 0x7F, 0xFF, scale=1.15), GOOD))


@cocotb.test()
async def test_sirc_rx_wrong_bit_count(dut):
  frames = tuple((sc.sirc_units(n, 0x2AA), 1.0, 8 * sc.UNIT) for n in (11, 13, 16, 22))
  await both(dut, sc.scn_sirc_rx, frames=frames + (GOOD,))


@cocotb.test()
async def test_sirc_rx_out_of_tolerance(dut):
  await both(dut, sc.scn_sirc_rx, frames=(R(12, 0x15, 0x0F, start=2.0), R(12, 0x15, 0x0F, start=6.0),
                                          R(12, 0x15, 0x0F, marks=[1, 1, 3.5] + [1] * 9), GOOD))
