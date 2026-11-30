# SPDX-License-Identifier: Apache-2.0
# Chip tests of sw/protocols_mgmt.py: MDIO station management master and Modbus RTU master. Each scenario
# runs on the ISS and on the RTL, checked on the pads by models written from the standards, and the
# observables must match.

import os
import sys

import cocotb

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "sw"))
import protocols_mgmt as pm  # noqa: E402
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
async def test_mdio_read_id(dut):
  await both(dut, pm.scn_mdio, ops=pm.MDIO_READ_ID)


@cocotb.test()
async def test_mdio_write_read_back(dut):
  await both(dut, pm.scn_mdio, ops=pm.MDIO_WRITE_READBACK)


@cocotb.test()
async def test_mdio_absent_phy(dut):
  await both(dut, pm.scn_mdio, ops=pm.MDIO_ABSENT)


@cocotb.test()
async def test_modbus_good_8e1(dut):
  await both(dut, pm.scn_modbus_read)


@cocotb.test()
async def test_modbus_good_8n2(dut):
  await both(dut, pm.scn_modbus_read, fmt="8N2", reads=((0, 3, None), (5, 2, None)))


@cocotb.test()
async def test_modbus_bad_crc(dut):
  await both(dut, pm.scn_modbus_read, reads=((0, 2, ("crc",)), (0, 1, None)))


@cocotb.test()
async def test_modbus_exception(dut):
  await both(dut, pm.scn_modbus_read, reads=((0x100, 1, None), (0, 1, None)))


@cocotb.test()
async def test_modbus_character_gap(dut):
  await both(dut, pm.scn_modbus_read, reads=((0, 3, ("gap", 2.0, 3)), (0, 1, None)))


@cocotb.test()
async def test_modbus_fixed_timers(dut):
  await both(dut, pm.scn_modbus_read, div=62, fixed=True, reads=((0, 2, None), (0, 1, None)))
