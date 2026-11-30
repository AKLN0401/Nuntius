# SPDX-License-Identifier: Apache-2.0
# Chip tests of sw/protocols_unio.py: UNI/O single-wire EEPROM master. Each scenario runs on the ISS and on the
# RTL, checked on the pad by an 11AA010 model written from the datasheet behaviour as recalled (datasheet not read),
# and the observables must match. A write cycle is 2.5 ms in the model (5 ms maximum in the part); the bit period is
# 40 us unless a test says otherwise.

import os
import sys

import cocotb

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "sw"))
import protocols_unio as un  # noqa: E402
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
async def test_unio_read_four_bytes(dut):
  await both(dut, un.scn_unio, ops=[("READ", 0, 4)])


@cocotb.test()
async def test_unio_write_status_read_back(dut):
  await both(dut, un.scn_unio)


@cocotb.test()
async def test_unio_write_without_enable(dut):
  await both(dut, un.scn_unio, ops=[("WRITE", 5, (1, 2)), ("READ", 5, 2)])


@cocotb.test()
async def test_unio_absent_device(dut):
  await both(dut, un.scn_unio, ops=[("READ", 0, 2)], present=False)


@cocotb.test()
async def test_unio_wrong_address_then_good(dut):
  await both(dut, un.scn_unio, ops=[("READ", 0, 2, 0xA2), ("READ", 1, 1)])


@cocotb.test()
async def test_unio_short_standby_flagged(dut):
  await both(dut, un.scn_unio, ops=[("READ", 0, 1), ("GAP", 10), ("READ", 0, 1)])


@cocotb.test()
async def test_unio_bit_period_out_of_range(dut):
  await both(dut, un.scn_unio, ops=[("READ", 0, 1)], div=5)


@cocotb.test()
async def test_unio_fastest_bit_period(dut):
  await both(dut, un.scn_unio, ops=[("READ", 0, 3)], div=10)
