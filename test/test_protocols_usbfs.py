# SPDX-License-Identifier: Apache-2.0
# Chip tests of sw/protocols_usbfs.py: a full-speed (12 Mbit/s, 5 clocks per bit) USB device enumerated by a host
# model written from USB 2.0, with the two data lines wired as a bus. Each scenario runs on the ISS and on the
# RTL; the transcripts, turnaround times, and descriptors must be identical.

import os
import sys

import cocotb

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "sw"))
import protocols_usbfs as pu  # noqa: E402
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
  dut._log.info("transcript:\n" + "\n".join(got["transcript"]))
  dut._log.info("turnaround clocks: %s; RTL cycles: %d" % (sorted(set(got["gaps"])), rig.t))


@cocotb.test()
async def test_usbfs_enumerate(dut):
  await both(dut, pu.scn_enumerate)


@cocotb.test()
async def test_usbfs_enumerate_address_127_gap_10(dut):
  await both(dut, pu.scn_enumerate, new_addr=127, gap=10)


@cocotb.test()
async def test_usbfs_enumerate_fast_host(dut):
  await both(dut, pu.scn_enumerate, ppm=-2500)


@cocotb.test()
async def test_usbfs_enumerate_slow_host(dut):
  await both(dut, pu.scn_enumerate, ppm=2500)


@cocotb.test()
async def test_usbfs_fastest_reply(dut):
  await both(dut, pu.scn_fastest_reply)


@cocotb.test()
async def test_usbfs_negative(dut):
  await both(dut, pu.scn_negative)


@cocotb.test()
async def test_usbfs_busy(dut):
  await both(dut, pu.scn_busy)


@cocotb.test()
async def test_usbfs_retry(dut):
  await both(dut, pu.scn_retry)


@cocotb.test()
async def test_usbfs_bus_reset(dut):
  await both(dut, pu.scn_bus_reset)


@cocotb.test()
async def test_usbfs_stuffing(dut):
  await both(dut, pu.scn_stuffing)


@cocotb.test()
async def test_usbfs_host_gaps(dut):
  await both(dut, pu.scn_gaps)


@cocotb.test()
async def test_usbfs_random_setup_data(dut):
  await both(dut, pu.scn_random, seed=7, n=30)


@cocotb.test()
async def test_usbfs_long_packets(dut):
  await both(dut, pu.scn_long)


@cocotb.test()
async def test_usbfs_bad_status_crc(dut):
  await both(dut, pu.scn_bad_status)
