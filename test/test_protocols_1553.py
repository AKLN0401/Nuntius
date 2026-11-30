# SPDX-License-Identifier: Apache-2.0
# Chip tests of sw/protocols_1553.py: MIL-STD-1553B bus controller transmit, and a remote terminal that receives
# commands and data, answers with a status word (and data) inside the 4.0 to 12.0 us response time, and rejects
# bad parity, bad Manchester, bad sync, wrong addresses and word counts. Each scenario runs on the ISS and on the
# RTL, checked on the pads by an encoder and decoder written from the standard, and the observables must match.

import os
import sys

import cocotb

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "sw"))
import protocols_1553 as pm  # noqa: E402
from protocols_1553 import W, command_word as C  # noqa: E402
from rig import IssRig  # noqa: E402
import rig_cocotb  # noqa: E402
from rig_cocotb import CocotbRig  # noqa: E402

# The host drains the 4-deep RX FIFO over SPI while words arrive every 1200 clocks; the minimum legal SCK phase
# (spec R1: 4 clocks) keeps the poll loop faster than the token rate.
rig_cocotb.HALF = 4


def run_sync(coro):
  """Drive a coroutine that never suspends (the ISS rig) to completion."""
  try:
    coro.send(None)
  except StopIteration as stop:
    return stop.value
  raise RuntimeError("scenario suspended on the ISS")


async def both(dut, scn, *args, **kw):
  expected = run_sync(scn(IssRig(lct_states=int(os.environ.get("LCT_STATES", 8)),
                                 fifo_depth=int(os.environ.get("FIFO_DEPTH", 4))), *args, **kw))
  rig = CocotbRig(dut)
  await rig.reset()
  got = await scn(rig, *args, **kw)
  assert got == expected, "RTL %r differs from ISS %r" % (got, expected)
  return got


def D(*values):
  return [W(v) for v in values]


@cocotb.test()
async def test_1553_bc_command_and_data(dut):
  await both(dut, pm.scn_m1553_bc, [[(C(5, 0, 1, 2), "C"), (0x1234, "D"), (0xFFFF, "D")]])


@cocotb.test()
async def test_1553_bc_messages_and_gaps(dut):
  await both(dut, pm.scn_m1553_bc, [[(C(5, 1, 1, 1), "C")], [(C(6, 0, 1, 1), "C"), (0xA5A5, "D")],
                                    [(C(31, 0, 1, 1), "C"), (0x0000, "D")]])


@cocotb.test()
async def test_1553_bc_streamed_message(dut):
  await both(dut, pm.scn_m1553_bc, [[(C(9, 0, 4, 12), "C")] + [((i * 0x1111 + i) & 0xFFFF, "D") for i in range(12)]])


@cocotb.test()
async def test_1553_rt_receive_status(dut):
  r = await both(dut, pm.scn_m1553_rt, [dict(words=[W(C(7, 0, 1, 2), "C")] + D(0x1234, 0xBEEF))])
  assert r["responses"] == [[("C", pm.status_word(7))]]


@cocotb.test()
async def test_1553_rt_transmit_status_and_data(dut):
  r = await both(dut, pm.scn_m1553_rt, [dict(words=[W(C(7, 1, 3, 3), "C")])], tx_values=[0x0001, 0x8000, 0xFFFF])
  assert len(r["responses"][0]) == 4


@cocotb.test()
async def test_1553_rt_other_address_and_broadcast(dut):
  msgs = [dict(words=[W(C(8, 0, 1, 2), "C")] + D(1, 2), gap=2500),
          dict(words=[W(C(31, 0, 1, 1), "C")] + D(3), gap=2500),
          dict(words=[W(C(31, 1, 1, 1), "C")], gap=2500),
          dict(words=[W(C(9, 1, 1, 1), "C")], gap=2500)]
  r = await both(dut, pm.scn_m1553_rt, msgs)
  assert r["responses"] == [[], [], [], []]


@cocotb.test()
async def test_1553_rt_rejects_bad_words(dut):
  msgs = [dict(words=[W(C(7, 0, 1, 2), "C"), W(1), W(2, bad_parity=True)], gap=2500),
          dict(words=[W(C(7, 0, 1, 1), "C", bad_parity=True), W(1)], gap=2500),
          dict(words=[W(C(7, 0, 1, 2), "C"), W(1, manchester_fault=5), W(2)], gap=2500),
          dict(words=[W(C(7, 0, 1, 2), "C"), W(1, bad_sync=[1, 1, -1, -1, 1, 1]), W(2)], gap=2500),
          dict(words=[W(C(7, 0, 1, 1), "D"), W(2)], gap=2500),
          dict(words=[W(C(7, 0, 1, 3), "C")] + D(1, 2), gap=2500),
          dict(words=[W(C(7, 0, 1, 1), "C")] + D(1, 2), gap=2500),
          dict(words=[W(C(7, 0, 1, 1), "C")] + D(7))]
  r = await both(dut, pm.scn_m1553_rt, msgs)
  assert r["responses"][:-1] == [[]] * 7 and r["responses"][-1] == [("C", pm.status_word(7))]


@cocotb.test()
async def test_1553_rt_clock_offsets_and_dead_band(dut):
  words = [W(C(7, 0, 1, 4), "C")] + D(0xA5A5, 0x5A5A, 0x0000, 0xFFFF)
  for ppm, dead in ((1000, 2.0), (-1000, 4.0), (0, 0.0)):
    await both(dut, pm.scn_m1553_rt, [dict(words=words)], ppm=ppm, dead=dead)


@cocotb.test()
async def test_1553_rt_minimum_gap_between_messages(dut):
  msgs = [dict(words=[W(C(9, 0, 1, 2), "C")] + D(1, 2), gap=120),
          dict(words=[W(C(31, 0, 1, 1), "C")] + D(3), gap=2500),  # the host drains one record per 664 clocks
          dict(words=[W(C(9, 1, 1, 1), "C")], gap=120),
          dict(words=[W(C(7, 0, 1, 1), "C")] + D(5))]
  r = await both(dut, pm.scn_m1553_rt, msgs)
  assert r["responses"][-1] == [("C", pm.status_word(7))]


@cocotb.test()
async def test_1553_rt_back_to_back_responses(dut):
  msgs = [dict(words=[W(C(7, 0, 1, 2), "C")] + D(1, 2), gap=2000),
          dict(words=[W(C(7, 1, 1, 2), "C")], gap=4400),
          dict(words=[W(C(7, 0, 1, 1), "C")] + D(3))]
  r = await both(dut, pm.scn_m1553_rt, msgs, tx_values=[9, 8])
  assert [len(x) for x in r["responses"]] == [1, 3, 1]


@cocotb.test()
async def test_1553_rt_long_messages(dut):
  vals = [(i * 0x0101) & 0xFFFF for i in range(10)]
  await both(dut, pm.scn_m1553_rt, [dict(words=[W(C(7, 0, 2, 10), "C")] + D(*vals), gap=2500)])
  await both(dut, pm.scn_m1553_rt, [dict(words=[W(C(7, 1, 2, 10), "C")], gap=2500)], tx_values=vals)


@cocotb.test()
async def test_1553_bc_default_gap(dut):
  r = await both(dut, pm.scn_m1553_bc, [[(C(5, 1, 1, 1), "C")], [(C(6, 0, 1, 1), "C"), (0xA5A5, "D")],
                                        [(C(5, 1, 1, 1), "C")]])
  assert r["gaps"] == [360] * 2


@cocotb.test()
async def test_1553_bc_no_response_timeout(dut):
  msgs = [[(C(7, 0, 1, 1), "C"), (5, "D")], [(C(7, 1, 1, 1), "C")], [(C(31, 0, 1, 1), "C"), (9, "D")],
          [(C(7, 1, 1, 1), "C")], [(C(8, 0, 1, 1), "C"), (1, "D")]]
  r = await both(dut, pm.scn_m1553_bc_status, msgs, [False, True, None, False, True])
  assert r["records"] == [0, 1, 0, 1]
  assert all(pm.NO_RESPONSE_TIMEOUT <= r["gaps"][i] <= pm.NO_RESPONSE_TIMEOUT + 60 for i in (0, 3)), r["gaps"]


@cocotb.test()
async def test_1553_bc_status_at_response_limits(dut):
  for response in (pm.RESPONSE_MIN, pm.RESPONSE_MAX):
    msgs = [[(C(7, 0, 1, 1), "C"), (5, "D")], [(C(7, 1, 1, 1), "C")]]
    r = await both(dut, pm.scn_m1553_bc_status, msgs, [True, True], response=response)
    assert r["records"] == [1, 1], response


@cocotb.test()
async def test_1553_rt_status_flags(dut):
  names = sorted(pm.STATUS_BIT_TIMES, key=pm.STATUS_BIT_TIMES.get)
  msgs = [dict(words=[W(C(7, 0, 1, 1), "C")] + D(0x5555), gap=2500), dict(words=[W(C(7, 1, 1, 1), "C")])]
  for run_bit in range(4):
    flags = {n: 1 for i, n in enumerate(names) if (i + 1) >> run_bit & 1}
    word = (7 << 11) | sum(1 << (19 - pm.STATUS_BIT_TIMES[n]) for n in flags)
    r = await both(dut, pm.scn_m1553_rt, msgs, tx_values=[0x1234], flags=flags)
    assert r["responses"] == [[("C", word)], [("C", word), ("D", 0x1234)]], flags
