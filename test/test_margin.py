# SPDX-License-Identifier: Apache-2.0
# Margin-tester subset on the RTL: UART rate stress (M1), sample-offset scan (M2), the two-axis shmoo, and the
# lane loopback boundaries (M4). Every cell runs on the ISS and on the RTL, the raw outcomes (frames, received
# words, flags) must be identical, and each pass/fail must equal the derived prediction.

import os
import sys

import cocotb

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "sw"))
import lct  # noqa: E402
from margin import fine, loopback as lb, m5, uart  # noqa: E402
from margin.driver import solve  # noqa: E402
from rig import IssRig  # noqa: E402
from rig_cocotb import CocotbRig  # noqa: E402


async def cell(dut, rig, outcome, *args):
  """Run one cell on the ISS and the RTL; returns the common outcome."""
  iss = solve(outcome(IssRig(), *args))
  await rig.fresh()
  rtl = await outcome(rig, *args)
  assert rtl == iss, "cell %r: RTL %r differs from ISS %r" % (args, rtl, iss)
  return rtl


async def rtl_rig(dut):
  rig = CocotbRig(dut)
  await rig.reset()
  return rig


async def m1_outcome(rig, kw, t):
  await rig.fresh()
  model = await uart.m1_run_safe(rig, t, kw, uart.M1_BYTE)
  return model.frames, model.deltas


async def m2_outcome(rig, p, t, skew, s):
  await rig.fresh()
  return await uart.m2_run(rig, p, s, t, skew)


async def answer_outcome(rig, kw, p, skew, t, s):
  await rig.fresh()
  return await uart.answer_run(rig, t, s, kw, p, skew)


async def loop_outcome(rig, name, p, t):
  await rig.fresh()
  return await lb.loop_run(rig, name, t, p)


@cocotb.test()
async def test_uart_rate_row(dut):
  kw = dict(oversample=16, centre=8, tick=16, phase=0)
  rig = await rtl_rig(dut)
  frames, deltas = await cell(dut, rig, m1_outcome, kw, 256)
  t_min, t_max = uart.rx_limits(16, 8, 16, deltas[0])
  for t in (t_min - 1, t_min, 256, t_max, t_max + 1):
    frames, _ = await cell(dut, rig, m1_outcome, kw, t)
    assert (frames == [(uart.M1_BYTE, True)]) == (t_min <= t <= t_max), (t, frames)


@cocotb.test()
async def test_uart_sample_column(dut):
  p, t, skew = 64, 64, 7
  lo, hi = uart.eye_limits(p, t, skew)
  rig = await rtl_rig(dut)
  for s in (0, 1, lo - 1, lo, lo + 1, 32, hi, 63):
    words, flags = await cell(dut, rig, m2_outcome, p, t, skew, s)
    ok = [w >> 24 for w in words] == [uart.M1_BYTE] and not flags & 1
    if s != 0 and ok != (lo <= s <= hi):
      assert not ok and lo <= s <= hi, "unexpected cell S=%d" % s


@cocotb.test()
async def test_uart_two_axis(dut):
  p, skew = 256, 12
  kw = dict(oversample=16, centre=8, tick=16, phase=0)
  rig = await rtl_rig(dut)
  delta = (await cell(dut, rig, answer_outcome, kw, p, skew, p, 100))[2][0]
  t_min, t_max = uart.rx_limits(16, 8, 16, delta)
  s_min, s_max = uart.eye_limits(p, p, skew)
  for s in (skew - 1, skew, 100):
    for t in (t_min - 1, t_min, p, t_max, t_max + 1):
      words, flags, _ = await cell(dut, rig, answer_outcome, kw, p, skew, t, s)
      ok = [w >> 24 for w in words] == [uart.M1_BYTE] and not flags & 1
      assert ok == (t_min <= t <= t_max and s_min <= s <= s_max), (t, s, ok)


@cocotb.test()
async def test_loopback_boundaries(dut):
  rig = await rtl_rig(dut)
  for name, p in (("usb_nrzi", 100), ("can_stuff", 100), ("manchester", 60)):
    code = next(mk() for mk in lct.LIBRARY if mk().name == name)
    want = lb.limits(code, p, p // 2)
    for t in (want["t_min"] - 1, want["t_min"], want["t_max"], want["t_max"] + 1):
      got = await cell(dut, rig, loop_outcome, name, p, t)
      ok = got == list(lb.WORDS[:rig.fifo_depth])
      assert ok == (want["t_min"] <= t <= want["t_max"]), (name, p, t, ok)


async def fine_outcome(rig, name, p, t32, drift):
  await rig.fresh()
  plan = fine.plan_for(name)
  return await fine.loop_run(rig, plan, fine.slot_lengths(len(plan.symbols), t32, drift), p)


async def prbs_outcome(rig, n, every, cycles):
  await rig.fresh()
  return await m5.count_run(rig, n, every, cycles)


@cocotb.test()
async def test_fine_usb_boundary(dut):
  plan = fine.plan_for("usb_nrzi")
  rig = await rtl_rig(dut)
  for t32, want in ((1368, True), (1369, False)):
    got = await cell(dut, rig, fine_outcome, "usb_nrzi", 40, t32, 0)
    assert (got == plan.words) == want, (t32, got)


@cocotb.test()
async def test_drift_boundary(dut):
  plan = fine.plan_for("usb_nrzi")
  rig = await rtl_rig(dut)
  for d, want in ((3, True), (4, False)):
    got = await cell(dut, rig, fine_outcome, "usb_nrzi", 40, 1280, d)
    assert (got == plan.words) == want, (d, got)


@cocotb.test()
async def test_prbs15_counter(dut):
  rig = await rtl_rig(dut)
  cycles = 350 * 28  # the RTL start offset moves the word count by about ten words, never across a multiple of 100
  errors, flags = await cell(dut, rig, prbs_outcome, 15, 65535, cycles)
  assert (errors, flags) == (0, 0), (errors, flags)
  errors, flags = await cell(dut, rig, prbs_outcome, 15, 100, cycles)
  assert (errors, flags) == (3, 0), (errors, flags)
