# SPDX-License-Identifier: Apache-2.0
# Flexibility trial, protocol sdcard_sd (sw/trial/sdcard_sd.py): the chip is the SD host on CMD (uio[0]) with CLK on uo_out[0]; the card model
# answers on CMD, the bus checker validates framing, CRC7, Ncr and Ncc, and the observables must equal the ISS's. The pin capture goes to
# signoff/sigrok/out/trial_sdcard_sd_<RTL or GL>.pins.vcd and is decoded by sigrok-cli (decoder sdcard_sd).

import os
import sys

import cocotb

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "sw"))
sys.path.insert(0, os.path.join(HERE, "..", "sw", "trial"))
import sdcard_sd as sd  # noqa: E402
from rig import IssRig  # noqa: E402
from rig_cocotb import CocotbRig  # noqa: E402

OUT = os.path.join(HERE, "..", "signoff", "sigrok", "out")


def run_sync(coro):
  try:
    coro.send(None)
  except StopIteration as stop:
    return stop.value
  raise RuntimeError("scenario suspended on the ISS")


@cocotb.test()
async def test_sdcard_sd(dut):
  expected = run_sync(sd.scn_sdcard_sd(IssRig(lct_states=int(os.environ.get("LCT_STATES", 8)),
                                              fifo_depth=int(os.environ.get("FIFO_DEPTH", 4)))))
  tag = "GL" if os.environ.get("GATES") == "yes" else "RTL"
  vcd = os.path.join(OUT, "trial_sdcard_sd_%s.pins.vcd" % tag)
  rig = CocotbRig(dut)
  await rig.reset()
  got = await sd.scn_sdcard_sd(rig, vcd=vcd)
  assert got == expected, "RTL %r differs from ISS %r" % (got, expected)
  host = sd.sigrok_decode(vcd, os.path.join(OUT, "trial_sdcard_sd_%s.sigrok.txt" % tag))
  args = [a for c, a in host if c.endswith("(32)") or c.endswith("(33)")]
  decoded = b"".join(a.to_bytes(4, "big") for a in args)
  assert decoded == sd.PAYLOAD, decoded.hex()
  dut._log.info("PAYLOAD %s decoded by sigrok %s" % (got["payload"], decoded.hex()))
