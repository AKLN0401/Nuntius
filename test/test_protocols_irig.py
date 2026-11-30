# SPDX-License-Identifier: Apache-2.0
# Chip tests of sw/protocols_irig.py: IRIG-B (B00x, DC level shift) generator and reader, time scaled 1/100. Each scenario
# runs on the ISS and on the RTL, checked on the pad by models written from the IRIG Standard 200 description (from memory,
# not checked against the standard), and the observables must match. Two frames per scenario, about 1.4 million clocks.

import os
import sys

import cocotb

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "sw"))
import protocols_irig as ir  # noqa: E402
from rig import IssRig  # noqa: E402
from rig_cocotb import CocotbRig  # noqa: E402

T = (26, 331, 12, 34, 56)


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


def with_symbols(frame, **changes):
  f = list(frame)
  for pos, value in changes.items():
    f[int(pos[1:])] = value
  return f


@cocotb.test()
async def test_irig_tx_two_frames(dut):
  await both(dut, ir.scn_irig_tx)


@cocotb.test()
async def test_irig_rx_two_frames(dut):
  await both(dut, ir.scn_irig_rx)


@cocotb.test()
async def test_irig_rx_over_wide_pulse(dut):
  f = ir.irig_pack(*T)
  await both(dut, ir.scn_irig_rx, frames=[with_symbols(f, p5=3), ir.irig_pack(*ir.irig_next(T))])


@cocotb.test()
async def test_irig_rx_missing_marker(dut):
  f = ir.irig_pack(*T)
  await both(dut, ir.scn_irig_rx, frames=[with_symbols(f, p39=1), ir.irig_pack(*ir.irig_next(T))])
