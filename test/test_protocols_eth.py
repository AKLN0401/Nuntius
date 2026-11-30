# SPDX-License-Identifier: Apache-2.0
# Chip tests of sw/protocols_eth.py: 10BASE-T link pulses, frame transmit, frame receive, link monitor. Each
# scenario runs on the ISS and on the RTL, checked on the pads by an encoder and decoder written from IEEE
# 802.3, and the observables must match.

import os
import sys

import cocotb

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "sw"))
import protocols_eth as pe  # noqa: E402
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
async def test_eth_tx_link_pulses(dut):
  await both(dut, pe.scn_eth_tx_nlp, intervals=2)


@cocotb.test()
async def test_eth_tx_frame(dut):
  await both(dut, pe.scn_eth_tx_frame)


@cocotb.test()
async def test_eth_rx_good_64(dut):
  await both(dut, pe.scn_eth_rx_case, name="good64")


@cocotb.test()
async def test_eth_rx_clock_offsets(dut):
  for ppm in (100, -100):
    await both(dut, pe.scn_eth_rx_case, name="good1518", ppm=ppm)


@cocotb.test()
async def test_eth_rx_clock_offset_extremes(dut):
  for ppm in (3000, -3000):
    await both(dut, pe.scn_eth_rx_case, name="good1518", ppm=ppm)


@cocotb.test()
async def test_eth_rx_bad_fcs(dut):
  await both(dut, pe.scn_eth_rx_case, name="bad_fcs")


@cocotb.test()
async def test_eth_rx_runts(dut):
  for name in ("runt40", "runt12"):
    await both(dut, pe.scn_eth_rx_case, name=name)


@cocotb.test()
async def test_eth_rx_address_filter(dut):
  for name in ("good_broadcast", "other_address"):
    await both(dut, pe.scn_eth_rx_case, name=name)


@cocotb.test()
async def test_eth_link_monitor_early_and_regular_pulses(dut):
  await both(dut, pe.scn_eth_link, starts=[1000 + 60000 * i for i in range(20)], run_clocks=1400000)
  await both(dut, pe.scn_eth_link, starts=[1000 + 983040 * i for i in range(3)], run_clocks=2300000)


@cocotb.test()
async def test_eth_arp_one_load(dut):
  await both(dut, pe.scn_eth_arp, names=("request", "other_ip", "bad_fcs", "not_arp", "unicast_other", "request"))
