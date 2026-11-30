"""Tests for the LCT certificate tool: the library certifies, broken tables are caught, and the
tool's step model agrees with the ISS lane (so the proofs are about what the chip does).

Run: cd sw && python3 -m unittest -v
"""

import random
import unittest

import lct
from iss import Chip, Fifo


class TestLibrary(unittest.TestCase):

  def test_library_round_trip_and_liveness(self):
    for make in lct.LIBRARY:
      code = make()
      cert = lct.certify(code)
      self.assertTrue(cert["round_trip"].ok, code.name + ": " + cert["round_trip"].detail)
      self.assertTrue(cert["liveness"].ok, code.name)

  def test_known_run_lengths_and_overheads(self):
    expected = {"usb_nrzi": (7, lct.Fraction(1, 6)), "can_stuff": (5, lct.Fraction(1, 4)),
                "manchester": (2, lct.Fraction(1)), "biphase_mark": (2, lct.Fraction(1))}
    for make in lct.LIBRARY:
      code = make()
      if code.name not in expected:
        continue
      run, overhead = expected[code.name]
      self.assertEqual(lct.run_length(code).values["run"], run, code.name)
      self.assertEqual(lct.liveness(code).values["overhead"], overhead, code.name)

  def test_nrz_has_no_transition_bound(self):
    self.assertFalse(lct.run_length(lct.nrz()).ok)


class TestBrokenTablesAreCaught(unittest.TestCase):

  def test_mismatched_stuff_count(self):
    code = lct.usb_nrzi()
    code.rx.k = 5
    rt = lct.round_trip(code)
    self.assertFalse(rt.ok)
    self.assertTrue(rt.trace, "a counterexample trace is reported")

  def test_unstuffed_nrzi_has_unbounded_run(self):
    code = lct.usb_nrzi()
    code.tx.sels = (lct.SEL_ZERO, lct.SEL_ZERO)  # counter hit never seen: no stuffing
    self.assertFalse(lct.run_length(code).ok)

  def test_counter_saturation_at_255(self):
    code = lct.usb_nrzi()
    code.tx.k = 255
    code.rx.k = 255
    self.assertEqual(lct.run_length(code).values["run"], 256)

  def test_stuck_transmitter(self):
    code = lct.usb_nrzi()
    t = code.tx.table
    for level in (0, 1):
      for b in (0, 1):
        t[lct.index(level, 0, 1, b)] = lct.entry(1 - level, 1 - level, 0, lct.CNT_HOLD)  # counter never cleared
    self.assertFalse(lct.liveness(code).ok)

  def test_unwritten_entry(self):
    code = lct.can_stuff()
    code.rx.table[lct.index(1, 0, 0, 0)] = 0
    self.assertFalse(lct.round_trip(code).ok)


def lane_for(side, mode):
  chip = Chip()
  lane = chip.lanes[0]
  lane.table = list(side.table)
  lane.timer_reg = 1
  lane.lctcfg = (side.sels[0] << 8) | (side.sels[1] << 10) | (side.k << 16) | (1 << 4)
  lane.lsrcfg = 0
  lane.state = side.start
  lane.mode = mode
  return chip, lane


class TestModelMatchesIss(unittest.TestCase):
  """Step the ISS lane at P = 1 next to the tool's abstract step on random data."""

  def test_tx_and_rx_agree(self):
    rng = random.Random(1)
    for make in lct.LIBRARY:
      code = make()
      for _ in range(20):
        word = rng.getrandbits(32)
        chip, lane = lane_for(code.tx, "tx")
        lane.lsr, lane.lsr_cnt = word, 0
        s, c, pend = code.tx.start, 0, None
        bit_i = 0
        line = []
        while lane.lsr_cnt < 31:
          b = (word >> bit_i) & 1
          s, c, sym, adv, _, _ = code.tx.step(s, c, b, tx=True)
          lane.cycle(chip, 0, 0, Fifo(4), Fifo(4), [])
          self.assertEqual(lane.out_sym, sym, code.name + " TX symbol")
          self.assertEqual(lane.state, s, code.name + " TX state")
          bit_i += adv
          line.append(code.outmap[sym])

        chip, lane = lane_for(code.rx, "rx")
        lane.lsr_cnt = 0  # enabling RX clears the count (R25)
        s, c = code.rx.start, 0
        for a, b in line:
          s, c, sym, adv, ev, _ = code.rx.step(s, c, a, b, tx=False)
          before = lane.lsr_cnt
          lane.cycle(chip, a, b, Fifo(4), Fifo(4), [])
          self.assertEqual(lane.state, s, code.name + " RX state")
          self.assertEqual(lane.lsr_cnt - before, adv, code.name + " RX advance")
          if adv:
            self.assertEqual(lane.lsr >> 31, sym & 1, code.name + " RX bit")
          self.assertEqual(lane.event, ev or lane.event, code.name + " RX event")


if __name__ == "__main__":
  unittest.main()
