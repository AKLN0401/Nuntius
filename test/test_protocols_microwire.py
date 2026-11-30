# SPDX-License-Identifier: Apache-2.0
# Chip tests of sw/protocols_microwire.py: Microwire serial EEPROM master. Each scenario runs on the ISS and on the
# RTL, checked on the pads by a 93LC46 model written from the datasheet behaviour as recalled (datasheet not read), and
# the observables must match. A write cycle is 1 ms in the model (6 ms maximum in the part).

import os
import sys

import cocotb

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "sw"))
import protocols_microwire as mw  # noqa: E402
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
async def test_microwire_read_write_erase(dut):
  await both(dut, mw.scn_microwire)


@cocotb.test()
async def test_microwire_write_rejected_while_disabled(dut):
  await both(dut, mw.scn_microwire, ops=mw.MW_DISABLED)


@cocotb.test()
async def test_microwire_absent_device(dut):
  await both(dut, mw.scn_microwire, ops=mw.MW_SEQ + [("WRITE", 1, 2)], present=False)


@cocotb.test()
async def test_microwire_command_during_write_cycle(dut):
  await both(dut, mw.scn_microwire, ops=[("EWEN",), ("WRITE", 3, 0x5555, False), ("READ", 3)])


@cocotb.test()
async def test_microwire_sk_too_fast_flagged(dut):
  await both(dut, mw.scn_microwire, ops=mw.MW_SEQ, h=7)
