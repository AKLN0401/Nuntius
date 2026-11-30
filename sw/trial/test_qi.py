"""Qi packet on the ISS: firmware timing, the receiver model, and the model against corrupted waveforms.
Run: cd sw/trial && python3 -m unittest -v test_qi
"""

import asyncio
import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import asm  # noqa: E402
import qi  # noqa: E402
from rig import IssRig  # noqa: E402

EXAMPLE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "examples", "trial_qi.asm")


def trace_of(bits, level0=0):
  """Ideal pad waveform of a bit list, for checker tests."""
  hb = qi.halfbits(bits)
  return [(v, 0, 0) for v in hb for _ in range(qi.HALF)]


class TestChecker(unittest.TestCase):
  def test_packet_roundtrip(self):
    self.assertEqual(qi.decode(trace_of(qi.packet_bits(qi.PAYLOAD)) + [(0, 0, 0)] * 1), qi.PAYLOAD)

  def test_bad_parity_checksum_framing_preamble(self):
    good = qi.packet_bits(qi.PAYLOAD)
    for name, pos in (("parity", qi.PREAMBLE + 9), ("framing", qi.PREAMBLE), ("checksum", len(good) - 11 + 1), ("header size", qi.PREAMBLE + 1)):
      bad = list(good)
      bad[pos] ^= 1
      with self.assertRaises(qi.QiError, msg=name):
        qi.decode(trace_of(bad) + [(0, 0, 0)])
    with self.assertRaises(qi.QiError):
      qi.decode(trace_of(good[6:]) + [(0, 0, 0)])

  def test_asm_matches_firmware(self):
    with open(EXAMPLE) as f:
      self.assertEqual(asm.assemble(f.read()), qi.prog())


class TestIss(unittest.TestCase):
  def test_packet(self):
    rig = IssRig()
    res = asyncio.run(qi.scn_qi_tx(rig))
    self.assertEqual(res["payload"], qi.PAYLOAD.hex())
    e = qi.edges(rig.trace)
    gaps = {b - a for a, b in zip(e, e[1:])}
    self.assertEqual(gaps, {qi.HALF, qi.BIT})


if __name__ == "__main__":
  unittest.main()
