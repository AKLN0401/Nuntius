# SPDX-License-Identifier: Apache-2.0
# Chip tests of sw/protocols_rc5.py: Philips RC-5 infrared transmitter and receiver at time scale 1/10, envelope only.
# Each scenario runs on the ISS and on the RTL, checked on the pad by an oracle written from the RC-5 description (from
# memory, no Philips document read), and the observables must match. A transmit scenario is three frames (34 ms).

import os
import sys

import cocotb

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "sw"))
import protocols_rc5 as rc  # noqa: E402
from rig import IssRig  # noqa: E402
from rig_cocotb import CocotbRig  # noqa: E402

F = rc.rx_frame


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
async def test_rc5_tx_press_repeat_press(dut):
  await both(dut, rc.scn_rc5_tx)


@cocotb.test()
async def test_rc5_tx_extremes(dut):
  await both(dut, rc.scn_rc5_tx, frames=rc.TX_EXTREMES)


@cocotb.test()
async def test_rc5_rx_frames(dut):
  await both(dut, rc.scn_rc5_rx)


@cocotb.test()
async def test_rc5_rx_half_bit_tolerance(dut):
  await both(dut, rc.scn_rc5_rx, frames=(F((1, 10, 20), 0.85), F((0, 31, 1), 1.2), F((1, 3, 33), 1.0)))


@cocotb.test()
async def test_rc5_rx_half_bit_out_of_tolerance(dut):
  await both(dut, rc.scn_rc5_rx, frames=(F((1, 10, 20), 1.4), F((1, 10, 20), 0.5), F((0, 21, 42))))


@cocotb.test()
async def test_rc5_rx_truncated(dut):
  await both(dut, rc.scn_rc5_rx, frames=(F((1, 10, 20), keep=26), F((1, 10, 20), keep=24), F((0, 21, 42))))


@cocotb.test()
async def test_rc5_rx_bad_start_bit(dut):
  halves = rc.rc5_halves(0, 5, 53)
  halves[2:4] = [1, 0]
  await both(dut, rc.scn_rc5_rx, frames=((halves, None, 8 * rc.HALF), F((0, 21, 42))))
