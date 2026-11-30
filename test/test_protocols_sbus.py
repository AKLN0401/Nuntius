# SPDX-License-Identifier: Apache-2.0
# Chip tests of sw/protocols_sbus.py: Futaba S.BUS transmitter and receiver. Each scenario runs on the ISS and on the
# RTL, checked on the pad by models written from the S.BUS description (from memory, no public Futaba specification),
# and the observables must match. Two frames per scenario: 17 ms at the 14 ms period, 10 ms at 7 ms; receive about 8 ms
# with 1 ms of idle between frames instead of 11 ms.

import os
import sys

import cocotb

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "sw"))
import protocols_sbus as sb  # noqa: E402
from rig import IssRig  # noqa: E402
from rig_cocotb import CocotbRig  # noqa: E402

I = sb.RX_IDLE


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
async def test_sbus_tx_14ms(dut):
  await both(dut, sb.scn_sbus_tx)


@cocotb.test()
async def test_sbus_tx_fast_7ms(dut):
  await both(dut, sb.scn_sbus_tx, frames=(sb.FRAME_RAMP, sb.FRAME_EDGE), period_ms=7)


@cocotb.test()
async def test_sbus_rx_extremes_and_flags(dut):
  await both(dut, sb.scn_sbus_rx)


@cocotb.test()
async def test_sbus_rx_parity_error(dut):
  await both(dut, sb.scn_sbus_rx, frames=((sb.FRAME_RAMP, 5, I), (sb.FRAME_EDGE, None, I)))


@cocotb.test()
async def test_sbus_rx_missing_byte(dut):
  short = sb.FRAME_RAMP[:10] + sb.FRAME_RAMP[11:]
  await both(dut, sb.scn_sbus_rx, frames=((short, None, I), (sb.FRAME_EDGE, None, I)))


@cocotb.test()
async def test_sbus_rx_frames_too_close(dut):
  await both(dut, sb.scn_sbus_rx, frames=((sb.FRAME_RAMP, None, 24000), (sb.FRAME_EDGE, None, I)))
