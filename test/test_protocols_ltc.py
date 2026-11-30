# SPDX-License-Identifier: Apache-2.0
# Chip tests of sw/protocols_ltc.py: SMPTE linear timecode generator and reader at 25 and 30 fps, time scaled 1/10. Each
# scenario runs on the ISS and on the RTL, checked on the pad by models written from the ST 12-1 description (from
# memory, not checked against the standard), and the observables must match. Three frames per scenario, about 0.8 million clocks.

import os
import sys

import cocotb

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "sw"))
import protocols_ltc as lt  # noqa: E402
from rig import IssRig  # noqa: E402
from rig_cocotb import CocotbRig  # noqa: E402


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


def flip(frame, *bits):
  for b in bits:
    frame ^= 1 << b
  return frame


@cocotb.test()
async def test_ltc_tx_30fps(dut):
  await both(dut, lt.scn_ltc_tx)


@cocotb.test()
async def test_ltc_tx_25fps(dut):
  await both(dut, lt.scn_ltc_tx, frames=lt.FRAMES_25, fps=25)


@cocotb.test()
async def test_ltc_tx_drop_frame(dut):
  await both(dut, lt.scn_ltc_tx, frames=lt.FRAMES_DROP_SKIP)


@cocotb.test()
async def test_ltc_rx_30fps(dut):
  await both(dut, lt.scn_ltc_rx)


@cocotb.test()
async def test_ltc_rx_25fps(dut):
  await both(dut, lt.scn_ltc_rx, frames=lt.FRAMES_25, fps=25)


@cocotb.test()
async def test_ltc_rx_bad_sync(dut):
  f = list(lt.FRAMES_30)
  f[1] = flip(f[1], 72, 73)
  await both(dut, lt.scn_ltc_rx, frames=f)


@cocotb.test()
async def test_ltc_rx_bad_bcd_and_polarity(dut):
  f = list(lt.FRAMES_30)
  f[0] = lt.fix_polarity(lt.put(f[0] & ~0xF, 0, 4, 11), 30)
  f[1] = flip(f[1], 12)
  await both(dut, lt.scn_ltc_rx, frames=f)
