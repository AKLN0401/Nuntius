import os
import sys

import cocotb

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "..", "sw"))
from rig_cocotb import CocotbRig  # noqa: E402


@cocotb.test()
async def test_idle(dut):
  rig = CocotbRig(dut)
  await rig.reset()
  await rig.cycle(5000)
