# SPDX-License-Identifier: Apache-2.0
# Chip tests of sw/protocols_i3c.py: MIPI I3C Basic SDR controller. Each scenario runs on the ISS and on
# the RTL, checked on the pads by a target model and a bus monitor written from the specification, and
# the observables must match.

import os
import sys

import cocotb

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "sw"))
import protocols_i3c as pi  # noqa: E402
from rig import IssRig  # noqa: E402
from rig_cocotb import CocotbRig  # noqa: E402

D = pi.TARGET_DYNAMIC
MALFORMED = ["repeated START inside an address header", "controller drove SDA high in an address header",
                         "SCL low below tLOW_OD"]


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
async def test_setdasa_private_write_and_read(dut):
  await both(dut, pi.scn_i3c)


@cocotb.test()
async def test_nack_unassigned_address(dut):
  await both(dut, pi.scn_i3c, ops=[("S",), ("A", D, "W"), ("P",), ("S",), ("A", pi.TARGET_STATIC, "W"), ("P",)])


@cocotb.test()
async def test_nack_wrong_static_address(dut):
  await both(dut, pi.scn_i3c, ops=[("S",), ("A", 0x7E, "W"), ("B", 0x87), ("Sr",), ("A", 0x33, "W"), ("P",),
                                   ("S",), ("A", D, "W"), ("P",)])


@cocotb.test()
async def test_bad_parity_write(dut):
  await both(dut, pi.scn_i3c, violations=["parity"],
             ops=pi.SETDASA_OPS + [("S",), ("A", D, "W"), ("B", 0x11), ("B", 0x22, True), ("B", 0x33), ("P",)])


@cocotb.test()
async def test_controller_ends_read(dut):
  await both(dut, pi.scn_i3c, reply=(1, 2, 3, 4, 5, 6),
             ops=pi.SETDASA_OPS + [("S",), ("A", D, "R"), ("R", 4, True), ("P",)])


@cocotb.test()
async def test_target_ends_read(dut):
  await both(dut, pi.scn_i3c, reply=(0xAA, 0x55), ops=pi.SETDASA_OPS + [("S",), ("A", D, "R"), ("R", 4), ("P",)])


@cocotb.test()
async def test_read_ended_twice_into_headers(dut):
  await both(dut, pi.scn_i3c, reply=(1, 2, 3, 4, 5, 6),
             ops=pi.SETDASA_OPS + [("S",), ("A", D, "R"), ("R", 2, True), ("A", D, "R"), ("R", 2, True), ("P",)])


@cocotb.test()
async def test_read_ended_then_header_write(dut):
  await both(dut, pi.scn_i3c, reply=(1, 2, 3),
             ops=pi.SETDASA_OPS + [("S",), ("A", D, "R"), ("R", 2, True), ("A", D, "W"), ("B", 0x5A), ("P",)])


@cocotb.test()
async def test_extra_repeated_start_after_read_end_is_malformed(dut):
  await both(dut, pi.scn_i3c, reply=(1, 2, 3, 4, 5, 6), violations=MALFORMED,
             ops=pi.SETDASA_OPS + [("S",), ("A", D, "R"), ("R", 2, True), ("Sr",), ("A", D, "R"), ("R", 1, True), ("P",)])
