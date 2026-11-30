# SPDX-License-Identifier: Apache-2.0
# OpenOCD 0.12 scans a two-TAP JTAG chain and reads both IDCODEs through the RTL: remote_bitbang -> bridge
# -> host SPI -> chip firmware -> TCK/TMS/TDI/TDO pins -> TAP model (sw/interop).

import os
import sys

import cocotb

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "sw"))
from interop.session import check_log, run_session  # noqa: E402
from rig_cocotb import CocotbRig  # noqa: E402

LOG = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "sw", "interop", "openocd_rtl.log")


@cocotb.test()
async def test_openocd_scan_chain_and_idcode(dut):
  rig = CocotbRig(dut)
  await rig.reset()
  result = await run_session(rig, LOG, timeout=3600)
  with open(LOG) as f:
    text = f.read()
  assert result["code"] == 0, text
  check_log(text)
  dut._log.info("clocks %d, cycles %d (%.2f ms at 60 MHz), batches %d" % (
    result["bridge"].clocks, result["cycles"], result["cycles"] / 60e3, result["bridge"].batches))
