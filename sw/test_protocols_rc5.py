"""Scenarios of protocols_rc5.py on the ISS: Philips RC-5 infrared transmitter and receiver. The same scenarios run on
the RTL in test/test_protocols_rc5.py. Each example assembles to the firmware the scenarios run.

Run: cd sw && python3 -m unittest -v test_protocols_rc5
A transmit scenario simulates three frames (about 34 ms), a receive scenario about 2 ms per frame.
"""

import asyncio
import os
import unittest

import asm
import protocols_rc5 as rc
from rig import IssRig

EXAMPLES = os.path.join(os.path.dirname(os.path.abspath(__file__)), "examples")
F = rc.rx_frame
OK = {"status": "ok"}


def run(scn, **kw):
  return asyncio.run(scn(IssRig(), **kw))


def line(f, scale=1.0):
  """Edge list of one frame as the oracle sees it."""
  halves = rc.rc5_halves(*f)
  return rc.segment_edges([(h, round(rc.HALF * scale)) for h in halves] + [(0, 9 * rc.HALF)], 0)


def ok(toggle, addr, cmd):
  return {"status": "ok", "toggle": toggle, "addr": addr, "cmd": cmd}


class TestOracles(unittest.TestCase):
  def test_halves(self):
    # S1 S2 T = 1 1 0, address 00101, command 110101: a 1 is low-high, a 0 is high-low
    bits = [1, 1, 0, 0, 0, 1, 0, 1, 1, 1, 0, 1, 0, 1]
    want = [h for b in bits for h in ((0, 1) if b else (1, 0))]
    self.assertEqual(rc.rc5_halves(0, 5, 53), want)

  def test_decode_round_trip(self):
    for f in ((0, 0, 0), (1, 31, 63), (0, 5, 53), (1, 16, 1)):
      self.assertEqual(rc.rc5_decode(line(f)), ok(*f))

  def test_decode_rejects(self):
    self.assertEqual(rc.rc5_decode(line((1, 5, 53), 1.4))["status"], "timing")
    self.assertEqual(rc.rc5_decode(line((1, 5, 53), 0.5))["status"], "timing")
    self.assertEqual(rc.rc5_decode(line((1, 5, 53), 1.2)), ok(1, 5, 53))
    self.assertEqual(rc.rc5_decode(line((1, 5, 53))[:-3])["status"], "length")
    self.assertEqual(rc.rc5_decode([])["status"], "bad_start")

  def test_word_result(self):
    self.assertEqual(rc.rc5_word_result(rc.tx_word(1, 5, 53) | 3 << 12), ok(1, 5, 53))
    self.assertEqual(rc.rc5_word_result(rc.ERROR_WORD), {"status": "error"})
    self.assertEqual(rc.rc5_word_result(2 << 12)["status"], "bad_start")

  def test_timing_constants(self):
    self.assertEqual(rc.HALF, 5334)
    self.assertEqual(rc.HALF * 10, 53340)  # 889 us at 60 MHz
    self.assertEqual(rc.PERIOD_TICKS * rc.DIV, 684022)


class TestExamples(unittest.TestCase):
  def test_examples_assemble_to_firmware(self):
    for name, words in (("rc5_tx.asm", rc.rc5_tx_prog()), ("rc5_rx.asm", rc.rc5_rx_prog())):
      with self.subTest(name=name), open(os.path.join(EXAMPLES, name)) as f:
        self.assertEqual(asm.assemble(f.read()), words)


class TestTransmit(unittest.TestCase):
  def test_press_repeat_press(self):
    r = run(rc.scn_rc5_tx)
    self.assertEqual(r["frames"], [ok(0, 5, 53), ok(0, 5, 53), ok(1, 5, 53)])
    self.assertEqual((r["half"], r["wide"]), (5334, 10668))
    self.assertEqual(r["frame_period"], [684022])

  def test_extremes(self):
    r = run(rc.scn_rc5_tx, frames=rc.TX_EXTREMES)
    self.assertEqual(r["frames"], [ok(1, 31, 63), ok(0, 0, 0)])


class TestReceive(unittest.TestCase):
  def test_frames(self):
    r = run(rc.scn_rc5_rx)
    self.assertEqual(r["frames"], [ok(0, 21, 42), ok(1, 31, 63), ok(0, 0, 0)])

  def test_half_bit_tolerance(self):
    r = run(rc.scn_rc5_rx, frames=(F((1, 10, 20), 0.85), F((0, 31, 1), 1.2), F((1, 3, 33), 1.0)))
    self.assertEqual(r["frames"], [ok(1, 10, 20), ok(0, 31, 1), ok(1, 3, 33)])

  def test_half_bit_out_of_tolerance(self):
    for scale in (1.4, 0.5, 0.7):
      with self.subTest(scale=scale):
        r = run(rc.scn_rc5_rx, frames=(F((1, 10, 20), scale), F((0, 21, 42))))
        self.assertEqual(r["frames"], [{"status": "error"}, ok(0, 21, 42)])

  def test_truncated_frames(self):
    for keep in (24, 26):
      with self.subTest(keep=keep):
        r = run(rc.scn_rc5_rx, frames=(F((1, 10, 20), keep=keep), F((0, 21, 42))))
        self.assertEqual(r["frames"], [{"status": "error"}, ok(0, 21, 42)])

  def test_bad_start_bit(self):
    halves = rc.rc5_halves(0, 5, 53)
    halves[2:4] = [1, 0]  # S2 = 0
    r = run(rc.scn_rc5_rx, frames=((halves, None, 8 * rc.HALF), F((0, 21, 42))))
    self.assertEqual([x["status"] for x in r["frames"]], ["bad_start", "ok"])


if __name__ == "__main__":
  unittest.main()
