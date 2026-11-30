# SPDX-License-Identifier: Apache-2.0
# Chip tests of sw/protocols_arinc429.py: ARINC 429 transmitter on engine 0 looped back to a receiver on engine 1
# at 100 kbit/s and 12.5 kbit/s, and the receiver against a rail source (bad parity, short gap, all ones and all
# zeros, label bit order, truncated word). Each scenario runs on the ISS and on the RTL, checked on the pads by a
# model written from the specification as remembered, and the observables must match.

import os
import sys

import cocotb

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "sw"))
import protocols_arinc429 as pm  # noqa: E402
from protocols_arinc429 import A  # noqa: E402
from rig import IssRig  # noqa: E402
import rig_cocotb  # noqa: E402
from rig_cocotb import CocotbRig  # noqa: E402

# The host drains the 4-deep RX FIFO every four bit times; the minimum legal SCK phase keeps polls short.
rig_cocotb.HALF = 4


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


@cocotb.test()
async def test_arinc429_loopback_100k(dut):
  await both(dut, pm.scn_arinc_loopback, pm.LOOP_WORDS)


@cocotb.test()
async def test_arinc429_loopback_12k5(dut):
  await both(dut, pm.scn_arinc_loopback, pm.LOOP_WORDS_LS, b=pm.LS_B)


@cocotb.test()
async def test_arinc429_rx_good_and_label_order(dut):
  await both(dut, pm.scn_arinc_rx, pm.RX_GOOD)


@cocotb.test()
async def test_arinc429_rx_bad_parity(dut):
  await both(dut, pm.scn_arinc_rx, pm.RX_PARITY)


@cocotb.test()
async def test_arinc429_rx_all_zero_all_one_patterns(dut):
  await both(dut, pm.scn_arinc_rx, pm.RX_RAW)


@cocotb.test()
async def test_arinc429_rx_short_gap(dut):
  await both(dut, pm.scn_arinc_rx, pm.RX_GAP)


@cocotb.test()
async def test_arinc429_rx_truncated_word(dut):
  await both(dut, pm.scn_arinc_rx, pm.RX_CUT)


@cocotb.test()
async def test_arinc429_rx_12k5(dut):
  await both(dut, pm.scn_arinc_rx, [A(0o310, 1, 0x1A5A5, 3), A(0o310, 1, 0x1A5A5, 3, bad=True), A(0o125, gap=2.0)],
             b=pm.LS_B)
