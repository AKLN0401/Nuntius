# SPDX-License-Identifier: Apache-2.0
# Chip tests of sw/protocols_pulse.py: S/PDIF, NEC infrared, DShot600, SENT, DALI, Wiegand, I2S, and differential
# Manchester. Each scenario runs on the ISS and on the RTL, checked on the pads by models written from the protocol
# standards, and the observables must match.

import os
import sys

import cocotb

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "sw"))
import protocols_pulse as pp  # noqa: E402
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
async def test_spdif_tx(dut):
  await both(dut, pp.scn_spdif_tx)


@cocotb.test()
async def test_spdif_rx(dut):
  await both(dut, pp.scn_spdif_rx)


@cocotb.test()
async def test_nec_tx(dut):
  await both(dut, pp.scn_nec_tx)


@cocotb.test()
async def test_nec_rx(dut):
  await both(dut, pp.scn_nec_rx)


@cocotb.test()
async def test_dshot_tx(dut):
  await both(dut, pp.scn_dshot_tx)


@cocotb.test()
async def test_sent_tx(dut):
  await both(dut, pp.scn_sent_tx)


@cocotb.test()
async def test_sent_rx(dut):
  await both(dut, pp.scn_sent_rx)


@cocotb.test()
async def test_dali_scaled(dut):
  await both(dut, pp.scn_dali, te=250, exchanges=pp.DALI_EXCHANGES_FAST)


@cocotb.test()
async def test_dali_real_time(dut):
  await both(dut, pp.scn_dali)


@cocotb.test()
async def test_wiegand_tx_nominal(dut):
  await both(dut, pp.scn_wiegand_tx, frames=pp.WG_FRAMES_TX[:1])


@cocotb.test()
async def test_wiegand_tx_limits(dut):
  await both(dut, pp.scn_wiegand_tx, frames=pp.WG_FRAMES_TX[1:])


@cocotb.test()
async def test_wiegand_rx(dut):
  await both(dut, pp.scn_wiegand_rx)


@cocotb.test()
async def test_i2s_tx(dut):
  await both(dut, pp.scn_i2s_tx)


@cocotb.test()
async def test_diff_manchester(dut):
  await both(dut, pp.scn_diffmanchester)
