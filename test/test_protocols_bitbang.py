# SPDX-License-Identifier: Apache-2.0
# RTL tests of the bit-banged protocols in sw/protocols_bitbang.py: each scenario runs on the ISS and on
# the RTL, and the observables must match.

import os
import sys

import cocotb

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "sw"))
import protocols_bitbang as pb  # noqa: E402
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


@cocotb.test()
async def test_ws2812(dut):
  await both(dut, pb.scn_ws2812)


@cocotb.test()
async def test_jtag(dut):
  await both(dut, pb.scn_jtag)


@cocotb.test()
async def test_swd(dut):
  await both(dut, pb.scn_swd)


@cocotb.test()
async def test_ps2(dut):
  await both(dut, pb.scn_ps2)
