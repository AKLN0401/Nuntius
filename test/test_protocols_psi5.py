# SPDX-License-Identifier: Apache-2.0
# Chip tests of sw/protocols_psi5.py: PSI5 sensor transmitter (asynchronous and sync mode) and ECU receiver. Each
# scenario runs on the ISS and on the RTL, checked on the pad by models written from the PSI5 description (as recalled,
# not checked against the specification), and the observables must match. Frames are 15 to 25 bits of 5.3 or 8 us.

import os
import sys

import cocotb

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "sw"))
import protocols_psi5 as ps  # noqa: E402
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
async def test_psi5_tx_125k_crc3(dut):
  await both(dut, ps.scn_psi5_tx)


@cocotb.test()
async def test_psi5_tx_189k_16bit_parity(dut):
  await both(dut, ps.scn_psi5_tx, data=(0xA5C3, 0xFFFF, 0), n=16, check="parity", div=ps.DIV_189K)


@cocotb.test()
async def test_psi5_tx_20bit_crc3(dut):
  await both(dut, ps.scn_psi5_tx, data=(0xA5C3F, 1, 0xFFFFF), n=20)


@cocotb.test()
async def test_psi5_sync_slot_0(dut):
  await both(dut, ps.scn_psi5_sync)


@cocotb.test()
async def test_psi5_sync_slot_1_189k(dut):
  await both(dut, ps.scn_psi5_sync, delay_us=ps.SLOT_BASE_US + ps.SLOT_PITCH_US, div=ps.DIV_189K)


@cocotb.test()
async def test_psi5_sync_late_answer(dut):
  await both(dut, ps.scn_psi5_sync, delay_us=ps.SLOT_BASE_US + ps.SLOT_TOL_US + 40)


@cocotb.test()
async def test_psi5_sync_no_answer_without_word(dut):
  await both(dut, ps.scn_psi5_sync, data=(1, 2), pulses=4)


@cocotb.test()
async def test_psi5_rx_ok_bad_check_bad_start(dut):
  await both(dut, ps.scn_psi5_rx)


@cocotb.test()
async def test_psi5_rx_16bit_parity_189k(dut):
  await both(dut, ps.scn_psi5_rx, frames=((0xBEEF, False, False), (0x1234, True, False), (0, False, False)), n=16,
             check="parity", div=ps.DIV_189K)


@cocotb.test()
async def test_psi5_rx_20bit_crc3(dut):
  await both(dut, ps.scn_psi5_rx, frames=((0xFFFFF, False, False), (0x80001, False, False)), n=20)
