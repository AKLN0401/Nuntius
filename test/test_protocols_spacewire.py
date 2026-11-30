# SPDX-License-Identifier: Apache-2.0
# Chip tests of sw/protocols_spacewire.py: SpaceWire data-strobe characters, transmit (NULL fill, FCT, N-chars, EOP,
# EEP) and receive (bursts of up to four FIFO words and a slow continuous stream). Each scenario runs on the ISS and on
# the RTL, checked on the pads by models written from the standard (ECSS-E-ST-50-12C, as recalled), and the
# observables must match.

import os
import sys

import cocotb

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "sw"))
import protocols_spacewire as sw  # noqa: E402
from rig import IssRig  # noqa: E402
from rig_cocotb import CocotbRig  # noqa: E402

LONG = [("NULL",), ("FCT",)] + [("N", (17 * i) & 255) for i in range(16)] + [("EOP",)]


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
async def test_spw_tx_packet(dut):
  await both(dut, sw.scn_spw_tx)


@cocotb.test()
async def test_spw_tx_12_mbit(dut):
  await both(dut, sw.scn_spw_tx, n=5)


@cocotb.test()
async def test_spw_rx_burst(dut):
  await both(dut, sw.scn_spw_rx)


@cocotb.test()
async def test_spw_rx_parity_error(dut):
  await both(dut, sw.scn_spw_rx, bad_parity=(3,))


@cocotb.test()
async def test_spw_rx_escape_error(dut):
  await both(dut, sw.scn_spw_rx, chars=[("NULL",), ("ESC",), ("N", 5), ("EOP",)])


@cocotb.test()
async def test_spw_rx_20_mbit(dut):
  await both(dut, sw.scn_spw_rx, bt=3)


@cocotb.test()
async def test_spw_rx_continuous_stream(dut):
  await both(dut, sw.scn_spw_rx, chars=LONG, bt=80, burst=False)
