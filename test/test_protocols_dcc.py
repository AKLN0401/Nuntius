# SPDX-License-Identifier: Apache-2.0
# Chip tests of sw/protocols_dcc.py: NMRA DCC command station (engine 0) and decoder (engine 1). Each scenario runs
# on the ISS and on the RTL; the transmitted track is checked against NMRA S-9.1 table 2.1 and S-9.2 by
# decode_track, the decoder against a reference decoder written from the standard, and the observables must match.

import os
import sys

import cocotb

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "sw"))
import protocols_dcc as pd  # noqa: E402
from rig import IssRig  # noqa: E402
from rig_cocotb import CocotbRig  # noqa: E402

SPEED3 = pd.speed_baseline(3, True, 1, 0b0101)


def run_sync(coro):
  """Drive a coroutine that never suspends (the ISS rig) to completion."""
  try:
    coro.send(None)
  except StopIteration as stop:
    return stop.value
  raise RuntimeError("scenario suspended on the ISS")


async def both(dut, scn, *args, **kw):
  expected = run_sync(scn(IssRig(lct_states=int(os.environ.get("LCT_STATES", 8)),
                                 fifo_depth=int(os.environ.get("FIFO_DEPTH", 4))), *args, **kw))
  rig = CocotbRig(dut)
  await rig.reset()
  got = await scn(rig, *args, **kw)
  assert got == expected, "RTL %r differs from ISS %r" % (got, expected)
  return got


def item(data, **kw):
  return dict(data=pd.with_edc(data), **kw)


@cocotb.test()
async def test_dcc_tx_baseline(dut):
  await both(dut, pd.scn_tx, pd.TX_BASELINE)


@cocotb.test()
async def test_dcc_tx_extended(dut):
  await both(dut, pd.scn_tx, pd.TX_EXTENDED)


@cocotb.test()
async def test_dcc_tx_stream_bad_error_byte(dut):
  await both(dut, pd.scn_tx, pd.TX_STREAM)


@cocotb.test()
async def test_dcc_tx_short_and_long_address(dut):
  await both(dut, pd.scn_tx, (("short", pd.speed_baseline(127, True, 0, 1), False),
                              ("long", pd.speed_baseline(10239, True, 0, 1), False)))


@cocotb.test()
async def test_dcc_tx_idle_only(dut):
  await both(dut, pd.scn_tx, (None, None))


@cocotb.test()
async def test_dcc_rx_packets(dut):
  await both(dut, pd.scn_rx_packets)


@cocotb.test()
async def test_dcc_rx_negative(dut):
  await both(dut, pd.scn_rx_negative)


@cocotb.test()
async def test_dcc_rx_tolerance(dut):
  await both(dut, pd.scn_rx_tolerance)


@cocotb.test()
async def test_dcc_rx_stretched_zero(dut):
  await both(dut, pd.scn_rx_packets, [item(SPEED3, edits={14: (100, 1000)}),
                                      item(SPEED3, edits={15: (9000, 9000), 24: (95, 95)})])


@cocotb.test()
async def test_dcc_rx_preamble_limits(dut):
  await both(dut, pd.scn_rx_packets, [item(SPEED3, preamble=10), item(SPEED3, preamble=9)])


@cocotb.test()
async def test_dcc_rx_zero_limits(dut):
  await both(dut, pd.scn_rx_packets, [item(SPEED3, zero=(90.5, 90.5)), item(SPEED3, zero=(10000, 10000))])


@cocotb.test()
async def test_dcc_rx_long_address(dut):
  d = pd.speed_baseline(1234, True, 1, 0b0101)
  await both(dut, pd.scn_rx_packets, [item(d), item(pd.speed_baseline(1235, True, 1, 0b0101)),
                                      item(pd.speed_128(1234, True, 0x20))], 0xC4D2, True)


@cocotb.test()
async def test_dcc_rx_other_address_and_idle(dut):
  await both(dut, pd.scn_rx_packets, [item(pd.speed_baseline(5, True, 1, 1)), item(pd.IDLE)])


@cocotb.test()
async def test_dcc_loopback(dut):
  await both(dut, pd.scn_loopback)
