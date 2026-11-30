# SPDX-License-Identifier: Apache-2.0
# Chip tests of sw/protocols_quad.py: incremental quadrature decoder (lane table plus engine counting) and move
# generator. Each scenario runs on the ISS and on the RTL, checked on the pads by an encoder model and a reference
# decoder written from the quadrature definition, and the observables must match.

import os
import sys

import cocotb

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "sw"))
import protocols_quad as pq  # noqa: E402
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
  return got


@cocotb.test()
async def test_decode_reversal_in_mid_cycle(dut):
  await both(dut, pq.scn_decode, moves=pq.MOVES_REVERSAL)


@cocotb.test()
async def test_decode_index_both_directions(dut):
  await both(dut, pq.scn_decode, moves=pq.MOVES_INDEX)


@cocotb.test()
async def test_decode_illegal_transitions(dut):
  await both(dut, pq.scn_decode, moves=pq.MOVES_ILLEGAL)


@cocotb.test()
async def test_decode_contact_bounce(dut):
  await both(dut, pq.scn_glitch)


@cocotb.test()
async def test_decode_contact_bounce_other_phase(dut):
  await both(dut, pq.scn_glitch, widths=(2, 5), skew=3)


@cocotb.test()
async def test_rate_at_the_limit_is_exact(dut):
  r = await both(dut, pq.scn_rate, tau=pq.TAU_EXACT)
  assert r["exact"] and not r["flagged"], r


@cocotb.test()
async def test_rate_one_clock_faster_is_flagged(dut):
  r = await both(dut, pq.scn_rate, tau=pq.TAU_EXACT - 1)
  assert not r["exact"] and r["flagged"], r


@cocotb.test()
async def test_rate_far_beyond_is_flagged(dut):
  r = await both(dut, pq.scn_rate, tau=3, moves=pq.MOVES_REVERSAL)
  assert not r["exact"] and r["flagged"], r


@cocotb.test()
async def test_rate_constant_direction_limit(dut):
  r = await both(dut, pq.scn_rate, tau=pq.TAU_RUN, moves=[("f", 120)])
  assert r["exact"] and not r["flagged"], r
  r = await both(dut, pq.scn_rate, tau=pq.TAU_RUN - 1, moves=[("f", 120)])
  assert not r["exact"] and r["flagged"], r


@cocotb.test()
async def test_generate_forward_then_back(dut):
  await both(dut, pq.scn_generate, n=10, m=7, period=4)


@cocotb.test()
async def test_generate_fastest(dut):
  await both(dut, pq.scn_generate, n=9, m=9, period=2)


@cocotb.test()
async def test_generate_divider(dut):
  await both(dut, pq.scn_generate, n=3, m=1, period=33, div=2)


@cocotb.test()
async def test_generate_decoded_through_a_cable(dut):
  await both(dut, pq.scn_generate, n=10, m=7, period=14, decode=True)
