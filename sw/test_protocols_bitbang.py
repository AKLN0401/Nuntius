"""Bit-banged protocol scenarios (protocols_bitbang.py) on the ISS. The same scenarios run on the RTL in
test/test_protocols_bitbang.py.

Run: cd sw && python3 -m unittest -v test_protocols_bitbang
"""

import asyncio
import unittest

import protocols_bitbang as pb
from rig import IssRig


def run(scn, **kw):
  return asyncio.run(scn(IssRig(), **kw))


class TestBitbang(unittest.TestCase):
  def test_ps2(self):
    run(pb.scn_ps2)

  def test_ws2812(self):
    run(pb.scn_ws2812)

  def test_jtag(self):
    run(pb.scn_jtag)

  def test_swd(self):
    run(pb.scn_swd)


if __name__ == "__main__":
  unittest.main()
