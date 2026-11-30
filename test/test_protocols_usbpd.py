# SPDX-License-Identifier: Apache-2.0
# Chip tests of sw/protocols_usbpd.py: USB Power Delivery BMC physical layer, source (Source_Capabilities out,
# GoodCRC in) and sink (packet in, GoodCRC out). Each scenario runs on the ISS and on the RTL, checked on the pad by
# models written from the specification chapter 5 (as recalled, not checked against the document), and the
# observables must match. A source scenario takes about 0.4 ms of chip time plus the wait for the GoodCRC.

import os
import sys

import cocotb

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "sw"))
import protocols_usbpd as pd  # noqa: E402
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
async def test_usbpd_source_goodcrc(dut):
  await both(dut, pd.scn_pd_source)


@cocotb.test()
async def test_usbpd_source_no_reply(dut):
  await both(dut, pd.scn_pd_source, reply="none")


@cocotb.test()
async def test_usbpd_source_reply_bad_crc(dut):
  await both(dut, pd.scn_pd_source, reply="bad_crc")


@cocotb.test()
async def test_usbpd_sink_goodcrc(dut):
  await both(dut, pd.scn_pd_sink)


@cocotb.test()
async def test_usbpd_sink_crc_error(dut):
  await both(dut, pd.scn_pd_sink, bits=pd.pd_bits(pd.SOURCE_CAP, crc=bytes(4)))


@cocotb.test()
async def test_usbpd_sink_no_eop(dut):
  await both(dut, pd.scn_pd_sink, bits=pd.pd_bits(pd.SOURCE_CAP)[:-5])


@cocotb.test()
async def test_usbpd_sink_270kbps(dut):
  await both(dut, pd.scn_pd_sink, ui=222)


@cocotb.test()
async def test_usbpd_sink_330kbps(dut):
  await both(dut, pd.scn_pd_sink, ui=182)


@cocotb.test()
async def test_usbpd_sink_too_fast(dut):
  await both(dut, pd.scn_pd_sink, ui=120)


@cocotb.test()
async def test_usbpd_sink_goodcrc_is_not_acknowledged(dut):
  await both(dut, pd.scn_pd_sink, data=pd.goodcrc(2))
