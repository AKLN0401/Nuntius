"""Scenarios of protocols_ltc.py on the ISS: SMPTE linear timecode generator and reader at 25 and 30 fps. The same
scenarios run on the RTL in test/test_protocols_ltc.py. Each example assembles to the firmware the scenarios run.

Run: cd sw && python3 -m unittest -v test_protocols_ltc
A scenario simulates three frames (about 0.7 to 0.8 million clocks).
"""

import asyncio
import os
import unittest

import asm
import protocols_ltc as lt
from rig import IssRig

EXAMPLES = os.path.join(os.path.dirname(os.path.abspath(__file__)), "examples")


def run(scn, **kw):
  return asyncio.run(scn(IssRig(), **kw))


def statuses(r):
  return [f["status"] for f in r["frames"]]


def flip(frame, *bits):
  for b in bits:
    frame ^= 1 << b
  return frame


class TestOracles(unittest.TestCase):
  def test_field_positions(self):
    f = lt.ltc_pack(12, 34, 56, 18, fps=30, user=0x76543210)
    self.assertEqual([(f >> k) & 1 for k in (0, 1, 2, 3)], [0, 0, 0, 1])  # frame units 8
    self.assertEqual((f >> 8) & 3, 1)  # frame tens
    self.assertEqual((f >> 16) & 15, 6)
    self.assertEqual((f >> 24) & 7, 5)
    self.assertEqual((f >> 32) & 15, 4)
    self.assertEqual((f >> 40) & 7, 3)
    self.assertEqual((f >> 48) & 15, 2)
    self.assertEqual((f >> 56) & 3, 1)
    self.assertEqual((f >> 4) & 15, 0)
    self.assertEqual((f >> 60) & 15, 7)

  def test_sync_word_at_the_end(self):
    f = lt.ltc_pack(0, 0, 0, 0)
    self.assertEqual("".join(str((f >> k) & 1) for k in range(64, 80)), "0011111111111101")
    self.assertEqual(int("0011111111111101", 2), 0x3FFD)

  def test_polarity_bit_makes_zeros_even(self):
    for fps in (25, 30):
      for t in ((0, 0, 0, 0), (1, 2, 3, 4), (23, 59, 59, fps - 1)):
        f = lt.ltc_pack(*t, fps=fps)
        self.assertEqual((80 - bin(f).count("1")) % 2, 0)

  def test_polarity_bit_position(self):
    # frame units 0 and 1 differ by one 1 bit, so exactly one of the two frames needs the correction bit
    for fps, pos, other in ((30, 27, 59), (25, 59, 27)):
      f = [lt.ltc_pack(0, 0, 0, u, fps=fps) for u in (0, 1)]
      self.assertEqual(sorted((x >> pos) & 1 for x in f), [0, 1])
      self.assertEqual([(x >> other) & 1 for x in f], [0, 0])

  def test_round_trip(self):
    r = lt.ltc_decode(lt.ltc_pack(23, 59, 58, 24, fps=25, color=True, user=0xDEADBEEF), 25)
    self.assertEqual(r, {"status": "ok", "time": (23, 59, 58, 24), "drop": False, "color": True, "user": 0xDEADBEEF})

  def test_next_frame(self):
    self.assertEqual(lt.ltc_next((0, 0, 0, 29), 30), (0, 0, 1, 0))
    self.assertEqual(lt.ltc_next((0, 0, 59, 24), 25), (0, 1, 0, 0))
    self.assertEqual(lt.ltc_next((23, 59, 59, 29), 30), (0, 0, 0, 0))
    self.assertEqual(lt.ltc_next((0, 0, 59, 29), 30, drop=True), (0, 1, 0, 2))
    self.assertEqual(lt.ltc_next((0, 9, 59, 29), 30, drop=True), (0, 10, 0, 0))

  def test_decode_rejects(self):
    f = lt.ltc_pack(1, 2, 3, 4)
    self.assertEqual(lt.ltc_decode(flip(f, 70, 71))["status"], "sync_error")
    self.assertEqual(lt.ltc_decode(flip(f, 5))["status"], "polarity_error")
    bad = lt.fix_polarity(lt.put(f & ~0xF, 0, 4, 12), 30)  # frame units 12
    self.assertEqual(lt.ltc_decode(bad)["status"], "bcd_error")
    bad = lt.fix_polarity(lt.put(f & ~(7 << 24), 24, 3, 6), 30)  # seconds tens 6
    self.assertEqual(lt.ltc_decode(bad)["status"], "range_error")
    self.assertEqual(lt.ltc_decode(lt.ltc_pack(0, 0, 0, 27, fps=30), 25)["status"], "range_error")
    self.assertEqual(lt.ltc_decode(lt.ltc_pack(0, 0, 0, 1, fps=25, drop=True), 25)["status"], "drop_error")
    self.assertEqual(lt.ltc_decode(lt.ltc_pack(0, 1, 0, 1, fps=30, drop=True), 30)["status"], "drop_error")
    self.assertEqual(lt.ltc_decode(lt.ltc_pack(0, 10, 0, 1, fps=30, drop=True), 30)["status"], "ok")

  def test_scan_frames(self):
    bits = [b for f in lt.FRAMES_30 for b in lt.frame_bits(f)]
    self.assertEqual(lt.scan_frames(bits), lt.FRAMES_30)
    self.assertEqual(lt.scan_frames(bits[3:]), lt.FRAMES_30[1:])  # the first frame lost its first bits
    self.assertEqual(lt.scan_frames([0] * 100), [])


class TestExamples(unittest.TestCase):
  def test_examples_assemble_to_firmware(self):
    for name, words in (("ltc_tx_25.asm", lt.ltc_tx_prog(lt.CELL[25] // lt.DIV)),
                        ("ltc_tx_30.asm", lt.ltc_tx_prog(lt.CELL[30] // lt.DIV)),
                        ("ltc_rx_25.asm", lt.ltc_rx_prog(lt.rx_threshold(lt.CELL[25] // lt.DIV))),
                        ("ltc_rx_30.asm", lt.ltc_rx_prog(lt.rx_threshold(lt.CELL[30] // lt.DIV)))):
      with self.subTest(name=name), open(os.path.join(EXAMPLES, name)) as f:
        self.assertEqual(asm.assemble(f.read()), words)


class TestTransmit(unittest.TestCase):
  def test_30fps(self):
    r = run(lt.scn_ltc_tx)
    self.assertEqual(statuses(r), ["ok"] * 3)
    self.assertEqual([f["time"] for f in r["frames"]], [(1, 23, 59, 28), (1, 23, 59, 29), (1, 24, 0, 0)])
    self.assertEqual(r["gaps"], [1250, 2500])
    self.assertEqual(r["frames"][0]["user"], 0x12345678)

  def test_25fps(self):
    r = run(lt.scn_ltc_tx, frames=lt.FRAMES_25, fps=25)
    self.assertEqual(statuses(r), ["ok"] * 3)
    self.assertEqual(r["gaps"], [1500, 3000])
    self.assertEqual([f["time"] for f in r["frames"]], [(10, 0, 59, 22), (10, 0, 59, 23), (10, 0, 59, 24)])

  def test_drop_frame(self):
    r = run(lt.scn_ltc_tx, frames=lt.FRAMES_DROP)
    self.assertEqual([f["time"] for f in r["frames"]], [(0, 9, 59, 28), (0, 9, 59, 29), (0, 10, 0, 0)])
    self.assertTrue(all(f["drop"] for f in r["frames"]))
    r = run(lt.scn_ltc_tx, frames=lt.FRAMES_DROP_SKIP)
    self.assertEqual([f["time"] for f in r["frames"]], [(0, 0, 59, 29), (0, 1, 0, 2)])

  def test_frame_time_is_80_cells(self):
    r = run(lt.scn_ltc_tx, frames=lt.FRAMES_30[:2])
    # first edge to last edge: 160 cells less the last half cell or cell with no edge after it
    self.assertGreaterEqual(r["frame_time"], 159 * 2500 - 2500)
    self.assertLessEqual(r["frame_time"], 160 * 2500)


class TestReceive(unittest.TestCase):
  def test_30fps(self):
    r = run(lt.scn_ltc_rx)
    self.assertEqual(statuses(r), ["ok"] * 3)
    self.assertEqual([f["time"] for f in r["frames"]], [(1, 23, 59, 28), (1, 23, 59, 29), (1, 24, 0, 0)])

  def test_25fps(self):
    r = run(lt.scn_ltc_rx, frames=lt.FRAMES_25, fps=25)
    self.assertEqual(statuses(r), ["ok"] * 3)
    self.assertEqual(r["frames"][2]["user"], 0x9ABCDEF0)

  def test_bad_sync_frame_is_not_found(self):
    f = list(lt.FRAMES_30)
    f[1] = flip(f[1], 72, 73)
    r = run(lt.scn_ltc_rx, frames=f)
    self.assertEqual([x["time"] for x in r["frames"]], [(1, 23, 59, 28), (1, 24, 0, 0)])

  def test_invalid_bcd_and_polarity(self):
    f = list(lt.FRAMES_30)
    f[0] = lt.fix_polarity(lt.put(f[0] & ~0xF, 0, 4, 11), 30)
    f[1] = flip(f[1], 12)
    r = run(lt.scn_ltc_rx, frames=f)
    self.assertEqual(statuses(r), ["bcd_error", "polarity_error", "ok"])

  def test_drop_frame_error(self):
    f = [lt.ltc_pack(0, 1, 0, 1, fps=30, drop=True)] + lt.FRAMES_DROP_SKIP
    r = run(lt.scn_ltc_rx, frames=f)
    self.assertEqual(statuses(r), ["drop_error", "ok", "ok"])


if __name__ == "__main__":
  unittest.main()
