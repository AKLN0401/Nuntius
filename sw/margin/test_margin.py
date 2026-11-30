"""Margin tester on the ISS: driver, calibrated UART models (M1, M2, 2-D shmoo), and loopback self-calibration (M4).

Run: cd sw && python3 -m unittest margin.test_margin margin.test_feasibility
"""

import unittest

import lct
from margin import driver, loopback as lb, uart
from margin.driver import solve
from rig import IssRig

MODEL_A = dict(oversample=16, centre=8, tick=32)
MODEL_B = dict(oversample=16, centre=6, tick=32)
MODEL_C = dict(oversample=8, centre=4, tick=64)
PD = 512


def measure_m1(rig, kw):
  """(T_min, T_max, delta): last passing chip bit period on each side of PD."""
  trial = uart.m1_trial(kw)
  delta = solve(uart.m1_run_safe(IssRig(), PD, kw, uart.M1_BYTE)).deltas[0]
  hi = solve(driver.bisect(rig, trial, PD, PD + 150))[0]
  lo = solve(driver.bisect(rig, trial, PD, PD - 150))[0]
  return lo, hi, delta


class TestDriver(unittest.TestCase):
  def test_grid_and_text(self):
    async def trial(rig, x, y):
      return x + y < 4
    rig = IssRig()
    m = solve(driver.sweep_grid(rig, trial, [0, 1, 2, 3], [0, 1, 2]))
    self.assertEqual(m, [[True, True, True, True], [True, True, True, False], [True, True, False, False]])
    text = driver.shmoo_text(m, [0, 1, 2, 3], [0, 1, 2], "x", "y", "%d")
    self.assertEqual(text.splitlines()[-3:], ["0 ####", "1 ###.", "2 ##.."])

  def test_bisect(self):
    async def trial(rig, x, y):
      return 30 <= x <= 70
    rig = IssRig()
    self.assertEqual(solve(driver.bisect(rig, trial, 50, 200)), (70, 71))
    self.assertEqual(solve(driver.bisect(rig, trial, 50, 0)), (30, 29))
    self.assertEqual(solve(driver.walk(rig, trial, 50, 1, 40)), (70, 71))
    self.assertEqual(solve(driver.walk(rig, trial, 50, -1, 40)), (30, 29))


class TestUartRxModels(unittest.TestCase):
  """M1: the shmoo boundary equals the derived tolerance to the clock, for three models and several grid phases."""

  def test_models_reproduce_derived_limits(self):
    rig = IssRig()
    for name, kw, phases in (("A", MODEL_A, (0, 13, 31)), ("B", MODEL_B, (0, 13, 31)), ("C", MODEL_C, (0, 21, 63))):
      for phase in phases:
        with self.subTest(model=name, phase=phase):
          lo, hi, delta = measure_m1(rig, dict(kw, phase=phase))
          want = uart.rx_limits(kw["oversample"], kw["centre"], kw["tick"], delta)
          self.assertEqual((lo, hi), want)

  def test_models_differ(self):
    rig = IssRig()
    a = measure_m1(rig, dict(MODEL_A, phase=0))
    b = measure_m1(rig, dict(MODEL_B, phase=0))
    self.assertGreaterEqual(a[1] - b[1], 6)
    self.assertGreaterEqual(a[0] - b[0], 6)


class TestUartEye(unittest.TestCase):
  """M2: the passing set of the chip sample offset equals the derived eye, except one hole."""

  def scan(self, p, t, skew, shift=0):
    rig = IssRig()
    trial = uart.m2_trial(p, t, skew, shift=shift)
    return [s for s in range(p) if solve(driver.run_trial(rig, trial, s))]

  def test_eye_matches_derivation(self):
    for p, t, skew in ((64, 64, 0), (64, 64, 7), (64, 62, 3), (64, 66, 5)):
      with self.subTest(p=p, t=t, skew=skew):
        lo, hi = uart.eye_limits(p, t, skew)
        ok = self.scan(p, t, skew)
        inside = [s for s in ok if lo <= s <= hi]
        self.assertEqual([s for s in ok if s > 0 and not lo <= s <= hi], [])
        holes = [s for s in range(lo, hi + 1) if s not in ok]
        self.assertLessEqual(len(holes), 1)
        self.assertEqual(len(inside), hi - lo + 1 - len(holes))

  def test_hole_follows_lane_phase(self):
    holes = []
    for shift in (0, 9):
      ok = self.scan(64, 64, 0, shift)
      holes.append([s for s in range(1, 64) if s not in ok])
    self.assertEqual(len(holes[0]), 1)
    self.assertEqual(len(holes[1]), 1)
    self.assertEqual((holes[1][0] - holes[0][0]) % 64, 9)


class TestAnswerShmoo(unittest.TestCase):
  def test_rectangle_from_two_derived_tolerances(self):
    p, skew = 256, 12
    kw = dict(oversample=16, centre=8, tick=16, phase=0)
    delta = solve(uart.answer_run(IssRig(), p, 100, kw, p, skew))[2][0]
    t_min, t_max = uart.rx_limits(16, 8, 16, delta)
    s_min, s_max = uart.eye_limits(p, p, skew)
    xs = [t_min - 2, t_min - 1, t_min, p, t_max, t_max + 1, t_max + 2]
    ys = [1, skew - 1, skew, 100, 200, s_max, s_max + 1 if s_max < p - 1 else s_max]
    ys = sorted(set(ys))
    m = solve(driver.sweep_grid(IssRig(), uart.answer_trial(kw, p, skew), xs, ys))
    for y, row in zip(ys, m):
      want = [t_min <= x <= t_max and s_min <= y <= s_max for x in xs]
      if want[3] and not row[3]:
        self.assertEqual(row, [False] * len(xs), "hole row %d" % y)
      else:
        self.assertEqual(row, want, "row S=%d" % y)


class TestLoopback(unittest.TestCase):
  def boundaries(self, name, p):
    rig = IssRig()
    trial = lb.loop_trial(name, p)
    hi = solve(driver.walk(rig, trial, p, 1, p // 2))[0]
    lo = solve(driver.walk(rig, trial, p, -1, p // 2))[0]
    return lo, hi

  def test_boundaries_equal_prediction(self):
    for name, p in (("usb_nrzi", 100), ("can_stuff", 100), ("manchester", 60)):
      with self.subTest(code=name, p=p):
        code = next(mk() for mk in lct.LIBRARY if mk().name == name)
        want = lb.limits(code, p, p // 2)
        self.assertEqual(self.boundaries(name, p), (want["t_min"], want["t_max"]))

  def test_usb_real_period_brackets_continuous_tolerance(self):
    code = lct.usb_nrzi()
    want = lb.limits(code, 40, 20)
    self.assertEqual(self.boundaries("usb_nrzi", 40), (want["t_min"], want["t_max"]))
    self.assertEqual((want["t_min"], want["t_max"]), (38, 42))
    self.assertTrue(0.05 < want["slow"] < 0.075 and 0.05 < want["fast"] < 0.075)

  def test_run_length_estimate_is_not_the_fast_limit(self):
    code = lct.usb_nrzi()
    want = lb.limits(code, 200, 100)
    self.assertEqual(want["gap"], want["run"] + 1)
    self.assertLess(want["fast"], want["plan"])


if __name__ == "__main__":
  unittest.main()
