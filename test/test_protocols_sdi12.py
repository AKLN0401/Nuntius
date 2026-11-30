# SPDX-License-Identifier: Apache-2.0
# Chip tests of sw/protocols_sdi12.py: SDI-12 data recorder and sensor. Each scenario runs on the ISS and on the
# RTL, checked on the pad by models written from the SDI-12 specification v1.4, and the observables must match.
# One millisecond of line time is 60 000 clocks, so each scenario simulates tens to hundreds of milliseconds.

import os
import sys

import cocotb

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "sw"))
import protocols_sdi12 as sd  # noqa: E402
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
async def test_sdi12_recorder_acknowledge(dut):
  await both(dut, sd.scn_recorder, cmds=(("0!", False),))


@cocotb.test()
async def test_sdi12_recorder_late_response_retry(dut):
  await both(dut, sd.scn_recorder, plan=[dict(delay_ms=18.0), dict()])


@cocotb.test()
async def test_sdi12_recorder_measurement_and_data(dut):
  await both(dut, sd.scn_recorder, cmds=(("0M!", False), ("0D0!", True)))


@cocotb.test()
async def test_sdi12_recorder_parity_error_retry(dut):
  await both(dut, sd.scn_recorder, plan=[dict(bad_parity_at=1), dict()])


@cocotb.test()
async def test_sdi12_sensor_acknowledge_measurement_data(dut):
  await both(dut, sd.scn_sensor, steps=[dict(text="0!"), dict(text="0M!", break_ms=0, mark_ms=0),
                                        dict(text="0D0!", break_ms=0, mark_ms=0)])


@cocotb.test()
async def test_sdi12_sensor_crc(dut):
  await both(dut, sd.scn_sensor, steps=[dict(text="0MC!"), dict(text="0D0!", break_ms=0, mark_ms=0)])


@cocotb.test()
async def test_sdi12_sensor_ignored_commands(dut):
  await both(dut, sd.scn_sensor, steps=[dict(text="1!", respond=False),
                                        dict(text="0!", break_ms=5.0, respond=False),
                                        dict(text="0!", mark_ms=5.0, respond=False),
                                        dict(text="0!", bad_parity_at=0, respond=False),
                                        dict(text="0!", break_ms=0, mark_ms=17.0)])
