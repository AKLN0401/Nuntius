"""Fine-step rate, drift, and PRBS error counting on the ISS.

Run: cd sw && python3 -m unittest margin.test_m5
"""

import math
import unittest

from margin import driver, fine, loopback as lb, m5, method_c, usbwave as u
from margin.driver import solve
from rig import IssRig

CASES = (("usb_nrzi", 40), ("can_stuff", 60), ("manchester", 60))


def first_fail(rig, trial, plan, p, sign):
  n = len(plan.symbols)
  t32 = 32 * p
  for d in range(0, 200):
    lengths = fine.slot_lengths(n, t32, sign * d)
    if max(lengths) > 95 or max(lengths) // 2 >= min(lengths):
      return None
    if not solve(driver.run_trial(rig, trial, t32, sign * d)):
      return sign * d
  return None


class TestSchedule(unittest.TestCase):
  def test_constant_rate_equals_method_c_pattern(self):
    plan = fine.usb_plan()
    for t32 in (1280, 1296, 1313, 1359):
      want = [t32 // 32 + ((i + 1) * (t32 % 32) // 32 - i * (t32 % 32) // 32) for i in range(103)]
      self.assertEqual(fine.slot_lengths(103, t32), want)

  def test_tx_runs_equal_method_c_runs(self):
    plan = fine.usb_plan()
    mine = solve(fine.tx_only(IssRig(), plan, fine.slot_lengths(len(plan.symbols), 1296)))
    ref = u.runs_of(method_c.trace_for(40.5, u.PAYLOAD))
    self.assertEqual([(s, d) for s, _, d in mine[1:-1]], [(s, d) for s, _, d in ref[1:-1]])

  def test_ramp_slots(self):
    lengths = fine.slot_lengths(103, 1280, 4)
    self.assertEqual(sum(lengths), 103 * 40)
    self.assertLess(lengths[0], lengths[-1])
    self.assertEqual((lengths[0], lengths[-1]), (33, 47))


class TestFineUsb(unittest.TestCase):
  """Loopback and device-decoder boundaries at 1/32 clock steps around 40 clocks."""

  @classmethod
  def setUpClass(cls):
    cls.plan = fine.usb_plan()
    cls.n = len(cls.plan.symbols)
    cls.rig = IssRig()

  def predicted_interval(self, predict):
    ok = [t for t in range(1100, 1460) if predict(fine.slot_lengths(self.n, t))]
    self.assertEqual(len(ok), ok[-1] - ok[0] + 1)
    return ok[0], ok[-1]

  def test_loopback_boundary_equals_rule_model(self):
    want = self.predicted_interval(lambda L: fine.predict_loopback(self.plan, L, 40))
    (lo, lo_bad), (hi, hi_bad) = solve(fine.boundaries(self.rig, fine.fine_trial(self.plan, 40), 1280, 140))
    self.assertEqual((lo, hi), want)
    self.assertEqual((lo_bad, hi_bad), (lo - 1, hi + 1))
    limits = lb.limits(lb.lct.usb_nrzi(), 40, 20)
    self.assertEqual((lo, hi), (1204, 1368))
    cont_hi = 32 * (40 + 20 / limits["run"])
    cont_lo = 32 * (40 - 19 / limits["gap"])
    self.assertLessEqual(abs(hi - cont_hi), 32 / limits["run"] + 1)
    self.assertLessEqual(abs(lo - cont_lo), 32 / limits["gap"] + 1)

  def test_decoder_boundary_equals_programmed_edges(self):
    want = self.predicted_interval(lambda L: fine.predict_decoder(self.plan, L))
    (lo, _), (hi, _) = solve(fine.boundaries(self.rig, fine.decoder_trial(self.plan), 1280, 140))
    self.assertEqual((lo, hi), want)
    self.assertEqual((lo, hi), (1193, 1372))
    self.assertLessEqual(abs(hi - 32 * (40 + 20 / 7)), 32 / 7 + 1)
    self.assertLessEqual(abs(lo - 32 * (40 - 20 / 7)), 32 / 7 + 1)

  def test_decoder_matches_integer_decoder_at_integer_period(self):
    runs = solve(fine.tx_only(IssRig(), self.plan, fine.slot_lengths(self.n, 1280)))
    self.assertEqual(fine.edge_decode(runs), (u.packet_bytes(u.PAYLOAD), 0))
    self.assertEqual(u.decode_runs(runs, 40, nominal=40)[0], u.packet_bytes(u.PAYLOAD))


class TestDrift(unittest.TestCase):
  def test_first_failing_drift_equals_rule_model(self):
    for name, p in CASES:
      plan = fine.plan_for(name)
      trial = fine.fine_trial(plan, p)
      rig = IssRig()
      t32 = 32 * p
      for sign in (1, -1):
        with self.subTest(code=name, sign=sign):
          got = first_fail(rig, trial, plan, p, sign)
          self.assertIsNotNone(got)
          n = len(plan.symbols)
          for d in (got, got - sign):
            quantized = fine.predict_loopback(plan, fine.slot_lengths(n, t32, d), p)
            self.assertEqual(quantized, fine.predict_loopback_exact(plan, t32, d, p))
          self.assertFalse(fine.predict_loopback_exact(plan, t32, got, p))
          self.assertTrue(fine.predict_loopback_exact(plan, t32, got - sign, p))
          lim = lb.limits(plan.code, p, p // 2)
          form = fine.drift_closed_form(plan, p, lim["run"], lim["gap"])
          bound = min(d for (sg, _), d in form.items() if sg == sign)
          self.assertLessEqual(abs(abs(got) - math.ceil(bound)), 1)

  def test_usb_failing_drift_is_four_steps(self):
    plan = fine.usb_plan()
    trial = fine.fine_trial(plan, 40)
    rig = IssRig()
    self.assertEqual([first_fail(rig, trial, plan, 40, s) for s in (1, -1)], [4, -4])


class TestPrbsCounter(unittest.TestCase):
  WORDS = 10100

  def run_case(self, n, every):
    rig = IssRig()
    top = m5.checker_top(n, every, 24)
    probe = m5.WordProbe(rig, top)
    errors, flags = solve(m5.count_run(rig, n, every, self.WORDS * m5.CASES[n][0] * m5.CASES[n][2] * m5.CASES[n][1]))
    return errors, flags, probe.words - 1

  def test_injected_equals_counted(self):
    for n in (31, 15):
      for every in (97, 1000):
        with self.subTest(n=n, every=every):
          errors, flags, compared = self.run_case(n, every)
          self.assertGreaterEqual(compared, 10000)
          self.assertEqual((errors, flags), (compared // every, 0))

  def test_no_injection_counts_zero(self):
    for n in (31, 15):
      errors, flags, compared = self.run_case(n, 65535)
      self.assertEqual((errors, flags), (0, 0))
      self.assertGreaterEqual(compared, 10000)

  def test_word_rates(self):
    self.assertEqual(m5.words_per_second(31), (60e6 / 32, 32))
    self.assertEqual(m5.words_per_second(15), (60e6 / 28, 28))


class TestPrbsStream(unittest.TestCase):
  def test_reference_stream_is_o150(self):
    from margin import prbs_ref as ref
    for n in (15, 31):
      bits = ref.sequence(n, 64)
      words = m5.prbs_words(n, 2)
      self.assertEqual([(w >> i) & 1 for w in words for i in range(32)], bits)

  def test_error_rate_rises_past_the_loopback_limit(self):
    words = m5.prbs_words(15, 100)
    plan = fine.lct_plan("usb_nrzi", [m5.PREAMBLE] + words)
    n = len(plan.symbols)
    rows = {}
    for t32 in (1204, 1280, 1366, 1200, 1369, 1150, 1450):
      got, want = solve(m5.stream_run(IssRig(), words, t32 / 32))
      rows[t32] = m5.score(got, want)
      self.assertEqual(rows[t32][0] == 0, fine.predict_loopback(plan, fine.slot_lengths(n, t32), 40), t32)
    self.assertEqual([rows[t][0] for t in (1204, 1280, 1366)], [0, 0, 0])
    self.assertGreater(rows[1369][1], 1000)
    self.assertGreater(rows[1150][1], 1000)


if __name__ == "__main__":
  unittest.main()
