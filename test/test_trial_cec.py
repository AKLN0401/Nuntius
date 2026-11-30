# SPDX-License-Identifier: Apache-2.0
# Flexibility trial, HDMI-CEC: the chip sends a 10-block Vendor Command message to a follower model that
# acknowledges every block. Runs on the ISS and the RTL; the observables must match (sw/trial/cec.py).

import os
import sys

import cocotb

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "sw"))
sys.path.insert(0, os.path.join(HERE, "..", "sw", "trial"))
import cec  # noqa: E402
from rig import IssRig  # noqa: E402
from rig_cocotb import CocotbRig  # noqa: E402


def run_sync(coro):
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
async def test_cec_vendor_command(dut):
  await both(dut, cec.scn_cec)


@cocotb.test()
async def test_cec_not_acked(dut):
  await both(dut, cec.scn_cec, addr=5)
