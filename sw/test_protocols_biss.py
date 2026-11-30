"""Scenarios of protocols_biss.py on the ISS: SSI master and BiSS-C point-to-point master. The same scenarios
run on the RTL in test/test_protocols_biss.py.

Run: cd sw && python3 -m unittest -v test_protocols_biss
"""

import asyncio
import unittest

import protocols_biss as pb
from rig import IssRig


def run(scn, **kw):
  return asyncio.run(scn(IssRig(), **kw))


FRAMES = pb.FRAMES_DEFAULT


class TestOracles(unittest.TestCase):
  def test_gray_round_trip(self):
    for v in range(4096):
      self.assertEqual(pb.from_gray(pb.to_gray(v)), v)
    self.assertEqual([pb.to_gray(v) for v in range(8)], [0, 1, 3, 2, 6, 7, 5, 4])

  def test_crc6_zero_message(self):
    self.assertEqual(pb.crc6_biss([0] * 20), 0x3F)

  def test_crc6_detects_single_bit_errors(self):
    msg = pb.bits_msb(0x2A5B, 16)
    good = pb.crc6_biss(msg)
    for i in range(16):
      bad = list(msg)
      bad[i] ^= 1
      self.assertNotEqual(pb.crc6_biss(bad), good)

  def test_residue_constant(self):
    for v in (0, 1, 0x1234, 0xFFFF):
      msg = pb.bits_msb(v, 16)
      c = pb.crc6_biss(msg)
      reg = c ^ 0x3F  # the register after the message
      self.assertEqual(pb.crc6_biss(msg + pb.bits_msb(c, 6)) ^ 0x3F, pb.BISS_RESIDUE)

  def test_decode_flags(self):
    data = pb.bits_msb(0x155, 9) + [0, 1]
    bits = [0, 1, 1] + data + pb.bits_msb(pb.crc6_biss(data), 6)
    r = pb.biss_decode(bits, 9)
    self.assertEqual((r["pos"], r["error"], r["warning"], r["crc_ok"]), (0x155, True, False, True))


class TestSsi(unittest.TestCase):
  def test_gray_13_bit_1mhz(self):
    r = run(pb.scn_ssi)
    self.assertEqual(r["decoded"], [0, 0x1555, 0xAAA, 0x1FFF, 1])
    self.assertEqual(r["raw"][1], pb.to_gray(0x1555))
    self.assertEqual(r["early"], 0)

  def test_binary_25_bit(self):
    r = run(pb.scn_ssi, n=25, gray=False, positions=(0x1ABCDEF, 0x0000001, 0x1FFFFFF))
    self.assertEqual(r["decoded"], [0x1ABCDEF, 1, 0x1FFFFFF])

  def test_cable_delay(self):
    run(pb.scn_ssi, delay=10)

  def test_fast_clock(self):
    r = run(pb.scn_ssi, h=3)
    self.assertEqual(r["clk_h"], 3)

  def test_encoder_absent_reads_all_ones(self):
    r = run(pb.scn_ssi, present=False, positions=(5, 5))
    self.assertEqual(r["raw"], [0x1FFF, 0x1FFF])

  def test_early_restart_detected(self):
    r = run(pb.scn_ssi, fw_tm=600, positions=(0x0123, 0x0456, 0x0789))
    self.assertGreater(r["early"], 0)
    self.assertNotEqual(r["decoded"], [0x0123, 0x0456, 0x0789])


class TestBiss(unittest.TestCase):
  def test_continuous_frames(self):
    r = run(pb.scn_biss, frames=FRAMES * 2)
    self.assertEqual([f["pos"] for f in r["frames"]], [f["pos"] for f in FRAMES * 2])
    self.assertEqual(r["sent"], 8)

  def test_status_bits(self):
    r = run(pb.scn_biss, frames=FRAMES)
    self.assertEqual([(f["error"], f["warning"], f["cds"]) for f in r["frames"]],
                     [(False, False, 1), (False, True, 1), (True, False, 0), (False, False, 1)])

  def test_line_delay_compensation(self):
    for d in (0, 7, 22):
      with self.subTest(delay=d):
        run(pb.scn_biss, frames=FRAMES[:2], delay=d)

  def test_other_widths(self):
    run(pb.scn_biss, frames=[dict(pos=0x5A), dict(pos=0xFF)], nbits=8)
    run(pb.scn_biss, frames=[dict(pos=0x1ABCDE), dict(pos=1)], nbits=21)

  def test_slow_clock_and_long_delay(self):
    run(pb.scn_biss, frames=FRAMES[:2], h=30, delay=58)

  def test_10mhz(self):
    for d in (0, 10):
      run(pb.scn_biss, frames=FRAMES[:2], h=6, delay=d)

  def test_15mhz(self):
    run(pb.scn_biss, frames=FRAMES[:2], h=2, delay=0)

  def test_crc_error(self):
    r = run(pb.scn_biss, frames=[dict(pos=0x0ABC), dict(pos=0x0ABC, crc_bad=True), dict(pos=0x0ABC)])
    self.assertEqual([f["crc_ok"] for f in r["frames"]], [True, False, True])
    self.assertEqual([f["crc_residue_ok"] for f in r["frames"]], [True, False, True])

  def test_missing_start_bit(self):
    r = run(pb.scn_biss, frames=[dict(pos=0x0ABC, start=False), dict(pos=0x0ABC)])
    self.assertEqual([f["start"] for f in r["frames"]], [False, True])

  def test_error_bit_set(self):
    r = run(pb.scn_biss, frames=[dict(pos=0x0ABC, err=True)])
    self.assertTrue(r["frames"][0]["error"] and r["frames"][0]["crc_ok"])

  def test_no_ack_timeout(self):
    r = run(pb.scn_biss, frames=[dict(pos=1, ack=False), dict(pos=2)])
    self.assertEqual([f["lct_state"] for f in r["frames"]], [0, 2])

  def test_absent_encoder(self):
    r = run(pb.scn_biss, frames=[dict(pos=1)] * 2, present=False)
    self.assertEqual([f["lct_state"] for f in r["frames"]], [0, 0])


if __name__ == "__main__":
  unittest.main()
