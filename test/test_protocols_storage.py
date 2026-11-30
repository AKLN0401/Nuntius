# SPDX-License-Identifier: Apache-2.0
# Chip tests of sw/protocols_storage.py: quad SPI flash read (Fast Read Quad Output) and SD card in SPI
# mode (initialization, single block read with CRC16 check, absent card, corrupted data). Each scenario
# runs on the ISS and on the RTL, checked on the pads by models written from the datasheet and the SD
# specification, and the observables must match.

import os
import sys

import cocotb

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "sw"))
import protocols_storage as ps  # noqa: E402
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
async def test_qspi_read(dut):
  await both(dut, ps.scn_qspi_read)


@cocotb.test()
async def test_qspi_unknown_instruction(dut):
  await both(dut, ps.scn_qspi_read, reads=((0x000040, 6),), cmd=0x00)


@cocotb.test()
async def test_qspi_slow_output(dut):
  await both(dut, ps.scn_qspi_read, reads=((0x0ABCDE, 8),), tv=3)


@cocotb.test()
async def test_sd_read(dut):
  await both(dut, ps.scn_sd_read)


@cocotb.test()
async def test_sd_card_absent(dut):
  await both(dut, ps.scn_sd_read, present=False)


@cocotb.test()
async def test_sd_data_crc_error(dut):
  await both(dut, ps.scn_sd_read, corrupt=300)


@cocotb.test()
async def test_sd_response_delays(dut):
  await both(dut, ps.scn_sd_read, ncr=8, nac=5, busy=0, block=63)


@cocotb.test()
async def test_sd_v1_card_rejected(dut):
  await both(dut, ps.scn_sd_read, v2=False)


@cocotb.test()
async def test_sd_out_of_range_block(dut):
  await both(dut, ps.scn_sd_read, block=64)


@cocotb.test()
async def test_sd_error_token(dut):
  await both(dut, ps.scn_sd_read, error_token=0x08)
