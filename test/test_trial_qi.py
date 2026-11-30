# SPDX-License-Identifier: Apache-2.0
# Flexibility trial, protocol Qi (sw/trial/qi.py): the chip sends the packet on uo_out[0]; the receiver model checks it on the pads and the
# observables must equal the ISS's. The pad waveform is written, time-rescaled, to signoff/sigrok/out/trial_qi_<RTL or GL>.vcd for sigrok.

import os
import sys

import cocotb

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "sw"))
sys.path.insert(0, os.path.join(HERE, "..", "sw", "trial"))
import qi  # noqa: E402
from rig import IssRig  # noqa: E402
from rig_cocotb import CocotbRig  # noqa: E402


def run_sync(coro):
  try:
    coro.send(None)
  except StopIteration as stop:
    return stop.value
  raise RuntimeError("scenario suspended on the ISS")


@cocotb.test()
async def test_qi_tx(dut):
  expected = run_sync(qi.scn_qi_tx(IssRig(lct_states=int(os.environ.get("LCT_STATES", 8)),
                                          fifo_depth=int(os.environ.get("FIFO_DEPTH", 4)))))
  rig = CocotbRig(dut)
  await rig.reset()
  got = await qi.scn_qi_tx(rig)
  assert got == expected, "RTL %r differs from ISS %r" % (got, expected)
  tag = "GL" if os.environ.get("GATES") == "yes" else "RTL"
  qi.write_vcd(rig.trace, os.path.join(HERE, "..", "signoff", "sigrok", "out", "trial_qi_%s.vcd" % tag))
