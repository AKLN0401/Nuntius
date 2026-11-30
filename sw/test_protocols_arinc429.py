"""Scenarios of protocols_arinc429.py on the ISS: the word and rail model, a transmitter on engine 0 looped back
to a receiver on engine 1, and the receiver against a rail source. The same scenarios run on the RTL in
test/test_protocols_arinc429.py.

Run: cd sw && python3 -m unittest -v test_protocols_arinc429
"""

import asyncio
import os
import unittest

import protocols_arinc429 as pm
from protocols_arinc429 import A, arinc_bits
from rig import IssRig

EXAMPLES = os.path.join(os.path.dirname(os.path.abspath(__file__)), "examples")


def run(scn, *a, **kw):
  return asyncio.run(scn(IssRig(), *a, **kw))


def levels_of(words, b_clk=600, lead=300, gaps=None):
  """Per-clock (HI, LO) rail levels of words (bit lists) with 4 bit times of NULL between them."""
  segs = []
  for i, w in enumerate(words):
    segs += pm.rail_segments(w, b_clk, lead if i == 0 else int((gaps[i - 1] if gaps else 4) * b_clk))
  hi, lo = [], []
  for h, l, n in segs:
    hi += [h] * n
    lo += [l] * n
  return hi + [0] * 50, lo + [0] * 50


class TestModel(unittest.TestCase):
  def test_label_is_sent_most_significant_bit_first(self):
    self.assertEqual(arinc_bits(0o001)[:8], [0, 0, 0, 0, 0, 0, 0, 1])
    self.assertEqual(arinc_bits(0o200)[:8], [1, 0, 0, 0, 0, 0, 0, 0])
    self.assertEqual(arinc_bits(0o310)[:8], [1, 1, 0, 0, 1, 0, 0, 0])

  def test_other_fields_are_sent_least_significant_bit_first(self):
    b = arinc_bits(0, sdi=1, data=1, ssm=1)
    self.assertEqual(b[8:10], [1, 0])
    self.assertEqual(b[10:13], [1, 0, 0])
    self.assertEqual(b[29:31], [1, 0])
    b = arinc_bits(0, sdi=2, data=0x40000, ssm=2)
    self.assertEqual((b[8:10], b[28], b[29:31]), ([0, 1], 1, [0, 1]))

  def test_odd_parity(self):
    for w in (arinc_bits(0o310, 1, 0x12345, 3), arinc_bits(0), arinc_bits(0o377, 3, 0x7FFFF, 3)):
      self.assertEqual(sum(w) % 2, 1)
    self.assertEqual(arinc_bits(0)[31], 1)
    self.assertEqual(arinc_bits(0o377, 3, 0x7FFFF, 3)[31], 0)
    self.assertEqual(sum(arinc_bits(0o310, bad_parity=True)) % 2, 0)

  def test_fields_round_trip(self):
    f = pm.fields(arinc_bits(0o252, 2, 0x5A5A5, 1))
    self.assertEqual((f["label"], f["sdi"], f["data"], f["ssm"], f["parity_ok"]), (0o252, 2, 0x5A5A5, 1, True))

  def test_decoder_words_and_gap(self):
    words = [arinc_bits(0o310, 0, 5, 1), arinc_bits(0o125, 1, 6, 2)]
    hi, lo = levels_of(words, gaps=[4.5])
    d = pm.decode_rails(hi, lo, 600)
    self.assertEqual([x["bits"] for x in d], words)
    self.assertEqual(d[1]["gap"], 2700)
    self.assertEqual(set(d[0]["widths"]), {300})

  def test_decoder_sees_a_short_word(self):
    hi, lo = levels_of([arinc_bits(0o310)[:20]])
    self.assertEqual(len(pm.decode_rails(hi, lo, 600)[0]["bits"]), 20)

  def test_decoder_rejects_both_rails_high(self):
    with self.assertRaises(AssertionError):
      pm.decode_rails([0, 1, 0], [0, 1, 0], 600)


class TestFirmware(unittest.TestCase):
  def test_examples_assemble_to_firmware(self):
    for name, make in pm.EXAMPLE_FIRMWARE.items():
      with self.subTest(name=name):
        self.assertEqual(pm.assemble_file(os.path.join(EXAMPLES, name)), make())

  def test_fits_instruction_memory(self):
    for name, make in pm.EXAMPLE_FIRMWARE.items():
      self.assertLessEqual(len(make()), 256, name)


class TestLoopback(unittest.TestCase):
  def test_high_speed_words_and_edge_values(self):
    r = run(pm.scn_arinc_loopback, pm.LOOP_WORDS)
    self.assertEqual([s for _, s in r["reports"]], [0, 0, 0, 0, 0, pm.ST_PARITY, 0])
    self.assertEqual(r["words"][3], 0x7FFFFFFF)  # all ones with the parity bit 0
    self.assertEqual(r["words"][4], 0x80000000)  # all zeros with the parity bit 1

  def test_timing_at_100_kbit(self):
    run(pm.scn_arinc_loopback, pm.LOOP_WORDS[:3])
    m = pm.MEASURED["loopback", pm.HS_B]
    self.assertEqual((m["bit_clocks"], m["pulse"], m["min_gap"]), (600, 300, 2400))

  def test_low_speed(self):
    r = run(pm.scn_arinc_loopback, pm.LOOP_WORDS_LS, b=pm.LS_B)
    self.assertEqual([s for _, s in r["reports"]], [0, pm.ST_PARITY])
    m = pm.MEASURED["loopback", pm.LS_B]
    self.assertEqual((m["bit_clocks"], m["pulse"]), (4800, 2400))
    self.assertGreaterEqual(m["min_gap"], 4 * 4800)


class TestReceiver(unittest.TestCase):
  def test_good_words_and_label_order(self):
    r = run(pm.scn_arinc_rx, pm.RX_GOOD)
    self.assertEqual([s for _, s in r["reports"]], [0] * 5)
    f = pm.fields(pm.bits_of(r["reports"][0][0]))
    self.assertEqual((f["label"], f["data"]), (0o001, 1))
    self.assertEqual(r["reports"][0][0] & 0xFF, 0x80)  # label 0o001 arrives last of the eight label bits

  def test_bad_parity_is_rejected_and_the_next_word_is_taken(self):
    r = run(pm.scn_arinc_rx, pm.RX_PARITY)
    self.assertEqual([s for _, s in r["reports"]], [0, pm.ST_PARITY, 0])

  def test_all_zero_and_all_one_bit_patterns_fail_parity(self):
    words = [A(0o125), {"bits": [0] * 32, "gap": 4, "cut": None}, {"bits": [1] * 32, "gap": 4, "cut": None}]
    r = run(pm.scn_arinc_rx, words)
    self.assertEqual([s for _, s in r["reports"]], [0, pm.ST_PARITY, pm.ST_PARITY])
    self.assertEqual([d for d, _ in r["reports"]][1:], [0, 0xFFFFFFFF])

  def test_gaps(self):
    r = run(pm.scn_arinc_rx, pm.RX_GAP)
    self.assertEqual([s for _, s in r["reports"]], [0, 0, pm.ST_GAP, pm.ST_GAP, 0])

  def test_gap_threshold(self):
    for t in (-10, -6, 0, 4):
      with self.subTest(ticks_from_4_bit_times=t):
        r = run(pm.scn_arinc_rx, pm.gap_probe_words(4 + t / pm.HS_B))
        self.assertEqual(r["reports"][1][1], pm.ST_GAP if t < -4 else 0)

  def test_truncated_word(self):
    r = run(pm.scn_arinc_rx, pm.RX_CUT)
    self.assertEqual([s for _, s in r["reports"]], [0, pm.ST_FRAMING, 0])

  def test_low_speed(self):
    r = run(pm.scn_arinc_rx, [A(0o310, 1, 0x1A5A5, 3), A(0o310, 1, 0x1A5A5, 3, bad=True), A(0o125, gap=2.0)], b=pm.LS_B)
    self.assertEqual([s for _, s in r["reports"]], [0, pm.ST_PARITY, pm.ST_GAP])


if __name__ == "__main__":
  unittest.main()
