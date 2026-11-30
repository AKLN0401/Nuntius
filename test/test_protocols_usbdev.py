# SPDX-License-Identifier: Apache-2.0
# Chip tests of sw/protocols_usbdev.py: a low-speed USB device enumerated by a host model written from USB 2.0.
# Each scenario runs on the ISS and on the RTL; the transcripts and turnaround times must be identical.

import os
import sys

import cocotb

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "sw"))
import protocols_usbdev as pu  # noqa: E402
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
  dut._log.info("transcript:\n" + "\n".join(got["transcript"]))
  dut._log.info("RTL cycles: %d" % rig.t)


@cocotb.test()
async def test_usb_enumerate(dut):
  await both(dut, pu.scn_enumerate)


@cocotb.test()
async def test_usb_enumerate_address_63(dut):
  await both(dut, pu.scn_enumerate, new_addr=63, recovery_bits=10)


@cocotb.test()
async def test_usb_negative(dut):
  await both(dut, pu.scn_negative)


@cocotb.test()
async def test_usb_retry(dut):
  await both(dut, pu.scn_retry)


@cocotb.test()
async def test_usb_bus_reset(dut):
  await both(dut, pu.scn_bus_reset)
