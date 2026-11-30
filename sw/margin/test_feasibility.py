"""Feasibility results for fine USB bit-rate control (F1) and on-chip PRBS (F2), measured on the ISS.

Run: cd sw && python3 -m unittest margin.test_feasibility
"""

import asyncio
import unittest

import protocols as pr
from margin import f1_sweep, method_a, method_b, method_c, prbs, prbs_ref as ref, usbwave as u
from margin.f1_sweep import measure, summary, sweep


class TestWaveTools(unittest.TestCase):
  def test_packet_needs_stuffing(self):
    self.assertEqual(u.stuffed_extra_bits(u.PAYLOAD), 4)
    self.assertEqual(u.stuffed_extra_bits(u.PAYLOAD_NOSTUFF), 0)

  def test_integer_periods_match_existing_decoder(self):
    for method, period in ((method_c, 40), (method_c, 41), (method_a, 40)):
      trace = method.trace_for(float(period), u.PAYLOAD)
      data, extra, se0, j = pr.usb_decode(trace, period)
      self.assertEqual((data, extra), (u.packet_bytes(u.PAYLOAD), 0))
      self.assertEqual(u.decode_runs(u.runs_of(trace), period)[0], data)
      self.assertEqual(se0, 2 * period)


class TestMethodC(unittest.TestCase):
  @classmethod
  def setUpClass(cls):
    cls.rows = sweep(method_c)
    cls.sum = summary(cls.rows)

  def test_every_point_decodes(self):
    self.assertEqual(self.sum["points"], 65)
    self.assertEqual(self.sum["decoded"], 65)

  def test_resolution_and_range(self):
    self.assertLess(self.sum["max_period_err"], 0.02)
    self.assertGreater(self.sum["min_step"], 0.085)
    self.assertLess(self.sum["max_step"], 0.13)
    self.assertEqual(self.rows[0][0], 36.8)
    self.assertEqual(self.rows[-1][0], 43.2)

  def test_jitter_at_most_one_clock(self):
    self.assertLess(self.sum["max_edge_dev"], 0.6)
    self.assertLess(self.sum["max_interval_err"], 1.0)

  def test_range_limit_is_p_to_2p_minus_1(self):
    for period, ok in ((30.0, True), (59.0, True), (59.5, False)):
      trace = method_c.trace_for(period, u.PAYLOAD)
      runs = u.runs_of(trace)
      good = u.decode_runs(runs, period)[0] == u.packet_bytes(u.PAYLOAD)
      self.assertEqual(good, ok, period)

  def test_jump_penalty_one(self):
    for period in (37.0, 40.5, 43.2):
      stats = measure(method_c.trace_for(period, u.PAYLOAD, jp=1), period, u.PAYLOAD)
      self.assertTrue(stats["ok"])
      self.assertLess(abs(stats["period"] - period), 0.02)


class TestMethodA(unittest.TestCase):
  @classmethod
  def setUpClass(cls):
    cls.rows = sweep(method_a)
    cls.sum = summary(cls.rows)

  def test_every_point_decodes(self):
    self.assertEqual(self.sum["decoded"], 65)

  def test_resolution_and_jitter(self):
    self.assertLess(self.sum["max_period_err"], 0.02)
    self.assertLess(self.sum["max_edge_dev"], 0.6)
    self.assertLess(self.sum["max_interval_err"], 1.0)

  def test_jump_penalty_one(self):
    for period in (37.0, 40.5, 43.2):
      stats = measure(method_a.trace_for(period, u.PAYLOAD, jp=1), period, u.PAYLOAD)
      self.assertTrue(stats["ok"])
      self.assertLess(abs(stats["period"] - period), 0.02)

  def test_engine_budget_is_eleven_ticks_per_bit(self):
    exact = measure(method_a.trace_for(11.0, u.PAYLOAD), 11.0, u.PAYLOAD)
    self.assertTrue(exact["ok"])
    self.assertLess(exact["interval_err"], 0.01)
    late = measure(method_a.trace_for(10.0, u.PAYLOAD), 10.0, u.PAYLOAD)
    self.assertGreater(late["interval_err"], 2.0)  # the longest bit path outlasts the slot


class TestMethodB(unittest.TestCase):
  def test_stretch_tables_decode_without_stuffing(self):
    for m, p, k in ((4, 10, 10), (4, 10, 3), (3, 13, 5), (4, 9, 2)):
      avg = m * p + p / k
      stats = measure(method_b.trace_for(m, p, k, u.PAYLOAD_NOSTUFF), avg, u.PAYLOAD_NOSTUFF)
      self.assertTrue(stats["ok"], (m, p, k))
      self.assertLess(abs(stats["period"] - avg), 0.1)
      self.assertGreater(stats["interval_err"], 0.45 * p)  # the stretched bit is P clocks long
      self.assertLess(stats["interval_err"], 1.1 * p)

  def test_stuffing_is_not_possible_with_the_one_counter(self):
    runs = u.runs_of(method_b.trace_for(4, 10, 10, u.PAYLOAD))
    with self.assertRaisesRegex(AssertionError, "stuff bit missing"):
      u.decode_runs(runs, 41.0)

  def test_state_limit(self):
    method_b.stretch_table(4)
    with self.assertRaises(AssertionError):
      method_b.stretch_table(5)

  def test_resolution_coverage(self):
    self.assertEqual(len(f1_sweep.method_b_coverage()[0]), 2)
    miss, worst = f1_sweep.method_b_coverage(max_p=14)
    self.assertEqual((len(miss), worst), (11, 14))
    miss, worst = f1_sweep.method_b_coverage(max_p=10)
    self.assertEqual((len(miss), worst), (37, 10))
    self.assertEqual(f1_sweep.method_b_coverage()[1], 20)


class TestPrbsReference(unittest.TestCase):
  def test_prbs7_and_prbs15_are_maximal(self):
    for n in (7, 15):
      m = (1 << n) - 1
      bits = ref.sequence(n, 3 * m)
      self.assertTrue(ref.satisfies(bits, n, ref.PRBS[n]))
      self.assertEqual(ref.period(bits[:2 * m]), m)
      self.assertEqual(ref.distinct_windows(bits, n, m), m)

  def test_prbs31_is_primitive(self):
    self.assertTrue(ref.primitive_mersenne(31))
    self.assertTrue(ref.primitive_mersenne(7))


class TestPrbsGenerator(unittest.TestCase):
  CASES = ((7, 6, 1, 30), (15, 8, 1, 32), (31, 16, 1, 32))  # n, bits per read, P, word width

  def test_rate_and_sequence(self):
    for n, r, p, width in self.CASES:
      words, stamps, chip = prbs.run(n, "reciprocal", r, p, 20000, thr=width)
      bits = prbs.words_to_bits(words, width)
      self.assertEqual(chip.err, 0)
      self.assertEqual({b - a for a, b in zip(stamps, stamps[1:])}, {width})  # one bit per clock
      self.assertTrue(ref.satisfies(bits, n, ref.PRBS[n]), n)
      self.assertTrue(ref.replays(bits, n, ref.PRBS[n]), n)

  def test_jump_penalty_one(self):
    words, stamps, _ = prbs.run(31, "reciprocal", 16, 1, 5000, jp=1)
    self.assertEqual({b - a for a, b in zip(stamps, stamps[1:])}, {32})
    self.assertTrue(ref.satisfies(prbs.words_to_bits(words), 31, 28))

  def test_full_period_prbs7(self):
    words, _, _ = prbs.run(7, "reciprocal", 6, 1, 3000, thr=30)
    self.assert_full_period(prbs.words_to_bits(words, 30), 7)

  def test_full_period_prbs15(self):
    words, _, _ = prbs.run(15, "reciprocal", 8, 1, 70000)
    self.assert_full_period(prbs.words_to_bits(words), 15)

  def assert_full_period(self, bits, n):
    m = (1 << n) - 1
    self.assertGreaterEqual(len(bits), 2 * m)
    self.assertEqual(ref.period(bits[:2 * m]), m)
    self.assertEqual(ref.distinct_windows(bits, n, m), m)
    golden = ref.sequence(n, m + len(bits))
    offset = next(o for o in range(m) if golden[o:o + n + 8] == bits[:n + 8])
    self.assertEqual(golden[offset:offset + len(bits)], bits)

  def test_literal_polynomial_gives_the_time_reversed_sequence(self):
    for n, r, p, width in ((7, 4, 2, 32), (15, 8, 1, 32), (31, 16, 1, 32)):
      words, _, _ = prbs.run(n, "literal", r, p, 20000)
      bits = prbs.words_to_bits(words)
      self.assertFalse(ref.satisfies(bits, n, ref.PRBS[n]))
      self.assertTrue(ref.satisfies(bits, n, n - ref.PRBS[n]))
      self.assertTrue(ref.satisfies(bits[::-1], n, ref.PRBS[n]))


class TestPrbsComparator(unittest.TestCase):
  CASES = ((31, 16, 1, 2), (15, 14, 1, 2), (7, 6, 3, 5))  # n, bits per read, P, reads per word

  def errors(self, n, r, p, reads, every, words):
    cycles = words * reads * r * p + 200
    return asyncio.run(prbs.compare(n, "reciprocal", r, p, reads, every, cycles))["errors"]

  def test_counts_every_corrupted_word(self):
    for n, r, p, reads in self.CASES:
      self.assertEqual(self.errors(n, r, p, reads, 60000, 400), 0, n)
      self.assertEqual(self.errors(n, r, p, reads, 4, 800) - self.errors(n, r, p, reads, 4, 400), 100, n)


if __name__ == "__main__":
  unittest.main()
