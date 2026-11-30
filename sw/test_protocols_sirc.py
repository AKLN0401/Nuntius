"""Scenarios of protocols_sirc.py on the ISS: Sony SIRC infrared transmitter and receiver. The same scenarios run on
the RTL in test/test_protocols_sirc.py. Each example assembles to the firmware the scenarios run.

Run: cd sw && python3 -m unittest -v test_protocols_sirc
A transmit scenario simulates four frames (about 18 ms), a receive scenario about 1 ms per frame.
"""

import asyncio
import os
import unittest

import asm
import protocols_sirc as sc
from rig import IssRig

EXAMPLES = os.path.join(os.path.dirname(os.path.abspath(__file__)), "examples")
R = sc.rx_frame
GOOD = R(12, 0x15, 0x0F)
GOOD_RESULT = {"status": "ok", "bits": 12, "cmd": 0x15, "addr": 0x0F}
ERR = {"status": "error"}


def run(scn, **kw):
  return asyncio.run(scn(IssRig(), **kw))


def line(n, data, **kw):
  """Edge list of one frame as the oracle sees it."""
  segs = [(lv, round(sc.UNIT * w)) for lv, w in sc.sirc_units(n, data, **kw)]
  return sc.segment_edges(segs + [(0, 9 * sc.UNIT)], 0)


def raw(n, data, scale=1.0, **kw):
  return (sc.sirc_units(n, data, **kw), scale, 8 * sc.UNIT)


def two(frame):
  return run(sc.scn_sirc_rx, frames=(frame, GOOD))["frames"]


class TestOracles(unittest.TestCase):
  def test_data_bit_order(self):
    # command bits first, then address, then the extended bits, each least significant bit first
    self.assertEqual(sc.sirc_data(12, 0x01, 0x00), 0x001)
    self.assertEqual(sc.sirc_data(12, 0x00, 0x01), 0x080)
    self.assertEqual(sc.sirc_data(15, 0x00, 0x80), 0x4000)
    self.assertEqual(sc.sirc_data(20, 0x00, 0x00, 0x01), 0x1000)
    self.assertEqual(sc.sirc_fields(20, 0xFFFFF), {"bits": 20, "cmd": 127, "addr": 31, "ext": 255})

  def test_decode_round_trip(self):
    for n, f in ((12, (0x15, 0x0F, 0)), (15, (0x7F, 0xFF, 0)), (20, (0x41, 0x11, 0xC3)), (12, (0, 0, 0))):
      want = dict(status="ok", **sc.sirc_fields(n, sc.sirc_data(n, *f)))
      self.assertEqual(sc.sirc_decode(line(n, sc.sirc_data(n, *f))), want)

  def test_decode_rejects(self):
    d = sc.sirc_data(12, 0x15, 0x0F)
    self.assertEqual(sc.sirc_decode(line(12, d, start=2.0))["status"], "bad_start")
    self.assertEqual(sc.sirc_decode(line(12, d, marks=[1, 1, 3.5] + [1] * 9))["status"], "timing")
    self.assertEqual(sc.sirc_decode(line(12, d, marks=[1, 1, 1.4] + [1] * 9))["status"], "timing")
    self.assertEqual(sc.sirc_decode(line(13, d)), {"status": "length", "bits": 13})
    self.assertEqual(sc.sirc_decode([])["status"], "bad_start")

  def test_word_result(self):
    self.assertEqual(sc.sirc_word_result(12 << 24 | 0x0795), {"status": "ok", "bits": 12, "cmd": 0x15, "addr": 0x0F})
    self.assertEqual(sc.sirc_word_result(13 << 24), {"status": "length", "bits": 13})
    self.assertEqual(sc.sirc_word_result(sc.ERROR_WORD), ERR)

  def test_timing_constants(self):
    self.assertEqual(sc.UNIT, 3600)  # 600 us / 10 at 60 MHz
    self.assertEqual(sc.PERIOD_TICKS * sc.DIV, 270000)  # 45 ms / 10


class TestExamples(unittest.TestCase):
  def test_examples_assemble_to_firmware(self):
    for name, words in (("sirc_tx.asm", sc.sirc_tx_prog()), ("sirc_rx.asm", sc.sirc_rx_prog())):
      with self.subTest(name=name), open(os.path.join(EXAMPLES, name)) as f:
        self.assertEqual(asm.assemble(f.read()), words)


class TestTransmit(unittest.TestCase):
  def test_12_15_20_bit_frames_and_repeat(self):
    r = run(sc.scn_sirc_tx)
    self.assertEqual([f["bits"] for f in r["frames"]], [12, 12, 15, 20])
    self.assertEqual(r["frames"][3], {"status": "ok", "bits": 20, "cmd": 0x41, "addr": 0x11, "ext": 0xC3})
    self.assertEqual((r["unit"], r["start_mark"]), (3600, 14400))
    self.assertEqual(r["frame_period"], [270000])
    self.assertEqual(r["frame_time"], [126000, 126000, 147600, 187200])

  def test_extremes(self):
    r = run(sc.scn_sirc_tx, frames=sc.TX_EXTREMES)
    self.assertEqual(r["frames"][0], {"status": "ok", "bits": 20, "cmd": 127, "addr": 31, "ext": 255})
    self.assertEqual(r["frames"][1], {"status": "ok", "bits": 12, "cmd": 0, "addr": 0})
    self.assertEqual(r["frame_period"], [270000])


class TestReceive(unittest.TestCase):
  def test_12_15_20_bit_frames(self):
    r = run(sc.scn_sirc_rx)
    self.assertEqual([f["bits"] for f in r["frames"]], [12, 15, 20])
    self.assertEqual(r["frames"][2], {"status": "ok", "bits": 20, "cmd": 0x41, "addr": 0x11, "ext": 0xC3})

  def test_timing_tolerance(self):
    r = run(sc.scn_sirc_rx, frames=(R(12, 0x15, 0x0F, scale=0.85), R(15, 0x7F, 0xFF, scale=1.15), GOOD))
    self.assertEqual([f["status"] for f in r["frames"]], ["ok"] * 3)
    self.assertEqual(r["frames"][1]["addr"], 0xFF)

  def test_wrong_bit_count(self):
    for n in (11, 13, 16, 22):
      with self.subTest(n=n):
        self.assertEqual(two(raw(n, 0x2AA))[0], {"status": "length", "bits": n})

  def test_start_mark_out_of_tolerance(self):
    for start in (2.0, 6.0):
      with self.subTest(start=start):
        self.assertEqual(two(R(12, 0x15, 0x0F, start=start)), [ERR, GOOD_RESULT])

  def test_data_mark_too_long(self):
    for marks in ([1, 1, 3.5] + [1] * 9, [1] * 3 + [4] + [1] * 8):
      with self.subTest(marks=marks):
        self.assertEqual(two(R(12, 0x15, 0x0F, marks=marks)), [ERR, GOOD_RESULT])


if __name__ == "__main__":
  unittest.main()
