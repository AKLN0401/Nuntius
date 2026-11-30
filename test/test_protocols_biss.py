# SPDX-License-Identifier: Apache-2.0
# Chip tests of sw/protocols_biss.py: SSI master and BiSS-C master. Each scenario runs on the ISS and on the RTL,
# checked on the pads by encoder models written from the protocol descriptions, and the observables must match.

import os
import sys

import cocotb

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "sw"))
import protocols_biss as pb  # noqa: E402
from rig import IssRig  # noqa: E402
from rig_cocotb import CocotbRig  # noqa: E402

FRAMES = pb.FRAMES_DEFAULT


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
async def test_ssi_gray_13_bit(dut):
  await both(dut, pb.scn_ssi)


@cocotb.test()
async def test_ssi_binary_25_bit(dut):
  await both(dut, pb.scn_ssi, n=25, gray=False, positions=(0x1ABCDEF, 0x0000001, 0x1FFFFFF))


@cocotb.test()
async def test_ssi_cable_delay(dut):
  await both(dut, pb.scn_ssi, delay=10)


@cocotb.test()
async def test_ssi_fast_clock(dut):
  await both(dut, pb.scn_ssi, h=3)


@cocotb.test()
async def test_ssi_encoder_absent(dut):
  await both(dut, pb.scn_ssi, present=False, positions=(5, 5))


@cocotb.test()
async def test_ssi_early_restart(dut):
  await both(dut, pb.scn_ssi, fw_tm=600, positions=(0x0123, 0x0456, 0x0789))


@cocotb.test()
async def test_biss_continuous(dut):
  await both(dut, pb.scn_biss, frames=FRAMES * 2)


@cocotb.test()
async def test_biss_delay_0(dut):
  await both(dut, pb.scn_biss, frames=FRAMES[:2], delay=0)


@cocotb.test()
async def test_biss_delay_7(dut):
  await both(dut, pb.scn_biss, frames=FRAMES[:2], delay=7)


@cocotb.test()
async def test_biss_delay_22(dut):
  await both(dut, pb.scn_biss, frames=FRAMES[:2], delay=22)


@cocotb.test()
async def test_biss_width_8(dut):
  await both(dut, pb.scn_biss, frames=[dict(pos=0x5A), dict(pos=0xFF)], nbits=8)


@cocotb.test()
async def test_biss_width_21(dut):
  await both(dut, pb.scn_biss, frames=[dict(pos=0x1ABCDE), dict(pos=1)], nbits=21)


@cocotb.test()
async def test_biss_slow_clock(dut):
  await both(dut, pb.scn_biss, frames=FRAMES[:2], h=30, delay=58)


@cocotb.test()
async def test_biss_10mhz(dut):
  await both(dut, pb.scn_biss, frames=FRAMES[:2], h=6, delay=10)


@cocotb.test()
async def test_biss_15mhz(dut):
  await both(dut, pb.scn_biss, frames=FRAMES[:2], h=2, delay=0)


@cocotb.test()
async def test_biss_crc_error(dut):
  await both(dut, pb.scn_biss, frames=[dict(pos=0x0ABC), dict(pos=0x0ABC, crc_bad=True), dict(pos=0x0ABC)])


@cocotb.test()
async def test_biss_missing_start(dut):
  await both(dut, pb.scn_biss, frames=[dict(pos=0x0ABC, start=False), dict(pos=0x0ABC)])


@cocotb.test()
async def test_biss_error_bit(dut):
  await both(dut, pb.scn_biss, frames=[dict(pos=0x0ABC, err=True)])


@cocotb.test()
async def test_biss_no_ack(dut):
  await both(dut, pb.scn_biss, frames=[dict(pos=1, ack=False), dict(pos=2)])


@cocotb.test()
async def test_biss_absent(dut):
  await both(dut, pb.scn_biss, frames=[dict(pos=1)] * 2, present=False)
