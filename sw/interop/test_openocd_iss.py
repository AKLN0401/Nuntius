"""OpenOCD 0.12 scans and reads the IDCODEs of a two-TAP chain through the chip firmware on the ISS.

Run: cd sw && python3 -m unittest -v interop.test_openocd_iss
"""

import asyncio
import os
import shutil
import unittest

import asm
from interop import jtag_bridge
from interop.session import check_log, run_session
from rig import IssRig

HERE = os.path.dirname(os.path.abspath(__file__))
LOG = os.path.join(HERE, "openocd_iss.log")


class TestFirmware(unittest.TestCase):
  def test_example_assembles_to_firmware(self):
    with open(os.path.join(HERE, "..", "examples", "jtag_bridge.asm")) as f:
      self.assertEqual(asm.assemble(f.read()), jtag_bridge.jtag_bridge_prog())

  def test_result_packing(self):
    n = 37
    bits = [(i * 7 + 3) % 5 % 2 for i in range(n)]
    words = [sum(b << i for i, b in enumerate(bits[:32])), sum(b << (32 - 5 + i) for i, b in enumerate(bits[32:]))]
    self.assertEqual(jtag_bridge.result_bits(words, n), bits)


@unittest.skipUnless(shutil.which("openocd"), "openocd not installed")
class TestOpenocdIss(unittest.TestCase):
  def test_scan_chain_and_idcode(self):
    result = asyncio.run(run_session(IssRig(), LOG))
    with open(LOG) as f:
      text = f.read()
    self.assertEqual(result["code"], 0, text)
    check_log(text)
    print("clocks %d, cycles %d, batches %d" % (result["bridge"].clocks, result["cycles"], result["bridge"].batches))


if __name__ == "__main__":
  unittest.main()
