# SPDX-License-Identifier: Apache-2.0
# Chip tests of sw/protocols_lane.py: CAN transmit, HDLC transmit and receive, 1-Wire master. Each scenario
# runs on the ISS and on the RTL, checked on the pads by models written from the protocol standards, and the
# observables must match.

import os
import sys

import cocotb

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "sw"))
import protocols_lane as pl  # noqa: E402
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
async def test_can_tx(dut):
  await both(dut, pl.scn_can_tx)


@cocotb.test()
async def test_can_tx_no_ack(dut):
  await both(dut, pl.scn_can_tx, ack=False, frames=pl.CAN_FRAMES[:2])


@cocotb.test()
async def test_hdlc_tx(dut):
  for payload in pl.HDLC_PAYLOADS:
    await both(dut, pl.scn_hdlc_tx, payload=payload)


@cocotb.test()
async def test_hdlc_rx(dut):
  for payload in pl.HDLC_PAYLOADS:
    await both(dut, pl.scn_hdlc_rx, payload=payload)


@cocotb.test()
async def test_hdlc_rx_bad_fcs(dut):
  await both(dut, pl.scn_hdlc_rx, corrupt=True)


@cocotb.test()
async def test_onewire_read_rom(dut):
  await both(dut, pl.scn_onewire_read_rom)


@cocotb.test()
async def test_onewire_bad_crc(dut):
  await both(dut, pl.scn_onewire_read_rom, rom=pl.ow_rom(bad_crc=True))


@cocotb.test()
async def test_onewire_no_device(dut):
  await both(dut, pl.scn_onewire_read_rom, present=False)
