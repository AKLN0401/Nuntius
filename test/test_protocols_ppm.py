# SPDX-License-Identifier: Apache-2.0
# Chip tests of sw/protocols_ppm.py: RC PPM (CPPM) sum-signal generator and decoder. Each scenario runs on the ISS and
# on the RTL, checked by models written from the PPM description (from memory, no standard document), and the
# observables must match. The nominal cases run one full 22.5 ms frame; the negative cases use frames of about 13 ms.

import os
import sys

import cocotb

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "sw"))
import protocols_ppm as pp  # noqa: E402
from rig import IssRig  # noqa: E402
from rig_cocotb import CocotbRig  # noqa: E402

SHORT = 13000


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
async def test_ppm_tx_nominal_frame(dut):
  await both(dut, pp.scn_ppm_tx)


@cocotb.test()
async def test_ppm_tx_out_of_range_channel(dut):
  iv = pp.ppm_intervals([[1000, 900, 1000, 1000, 1000, 1000, 1000, 1000], [1000, 1000, 1000, 1000, 2100, 1000, 1000, 1000]],
                        SHORT)
  await both(dut, pp.scn_ppm_tx, intervals=iv)


@cocotb.test()
async def test_ppm_tx_missing_sync_gap(dut):
  await both(dut, pp.scn_ppm_tx, intervals=[1000] * 16 + [3000])


@cocotb.test()
async def test_ppm_tx_wide_separator(dut):
  await both(dut, pp.scn_ppm_tx, intervals=pp.ppm_intervals([[1000] * 8], SHORT), sep_us=450)


@cocotb.test()
async def test_ppm_rx_nominal_frame(dut):
  await both(dut, pp.scn_ppm_rx,
             pulses=pp.rx_pulses(pp.ppm_intervals([[1000, 2000, 1500, 1250, 1750, 1000, 2000, 1500]])))


@cocotb.test()
async def test_ppm_rx_out_of_range_then_good(dut):
  iv = pp.ppm_intervals([[1000, 1000, 1000, 2100, 1000, 1000, 1000, 1000], [1100] * 8], SHORT)
  await both(dut, pp.scn_ppm_rx, pulses=pp.rx_pulses(iv))


@cocotb.test()
async def test_ppm_rx_missing_sync_gap(dut):
  await both(dut, pp.scn_ppm_rx, pulses=pp.rx_pulses([1000] * 16 + [3000]))


@cocotb.test()
async def test_ppm_rx_bad_separator(dut):
  await both(dut, pp.scn_ppm_rx, pulses=pp.rx_pulses(pp.ppm_intervals([[1000] * 8], SHORT), sep_us=250))
