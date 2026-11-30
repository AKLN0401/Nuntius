"""Full ISS sweeps: UART model tolerances, the two-axis shmoo, and loopback boundaries.

Run: cd sw && python3 -m margin.report
"""

import lct
from margin import driver, loopback as lb, uart
from margin.driver import solve
from rig import IssRig

MODELS = (("A 16x centre", dict(oversample=16, centre=8, tick=32), (0, 13, 31)),
          ("B 16x off-centre", dict(oversample=16, centre=6, tick=32), (0, 13, 31)),
          ("C 8x centre", dict(oversample=8, centre=4, tick=64), (0, 21, 63)))
PD = 512


def uart_tolerances():
  rig = IssRig()
  print("M1: chip bit period T (clocks, nominal %d) at which the device receiver still decodes" % PD)
  print("model              phase delta  derived Tmin..Tmax   measured Tmin..Tmax   tolerance %")
  for name, kw, phases in MODELS:
    for phase in phases:
      kw2 = dict(kw, phase=phase)
      trial = uart.m1_trial(kw2)
      delta = solve(uart.m1_run_safe(IssRig(), PD, kw2, uart.M1_BYTE)).deltas[0]
      want = uart.rx_limits(kw["oversample"], kw["centre"], kw["tick"], delta)
      lo = solve(driver.bisect(rig, trial, PD, PD - 150))[0]
      hi = solve(driver.bisect(rig, trial, PD, PD + 150))[0]
      print("%-18s %5d %5d  %8d..%-8d  %8d..%-8d   %+.2f / %+.2f" % (
        name, phase, delta, want[0], want[1], lo, hi, 100 * (lo - PD) / PD, 100 * (hi - PD) / PD))


def two_axis():
  skew = 16
  kw = dict(oversample=16, centre=8, tick=32, phase=0)
  rig = IssRig()
  xs = list(range(476, 552, 4))
  ys = list(range(0, PD, 32)) + [PD - 1]
  m = solve(driver.sweep_grid(rig, uart.answer_trial(kw, PD, skew), xs, ys))
  delta = solve(uart.answer_run(IssRig(), PD, 100, kw, PD, skew))[2][0]
  print("\nTwo axes: chip TX period T (columns) against chip sample offset S (rows); device = model A + echo with")
  print("rising edges %d clocks late. Derived: T in %s, S in %s" % (
    skew, uart.rx_limits(16, 8, 32, delta), uart.eye_limits(PD, PD, skew)))
  print(driver.shmoo_text(m, xs, ys, "T", "S", "%d"))


def loopback():
  print("\nM4: lane 0 -> lane 1 loopback, transmit period T against receive period P (S = P/2)")
  print("code        P   N  G   predicted Tmin..Tmax  measured Tmin..Tmax   plan formula (P/2-2)/(N*P)")
  rig = IssRig()
  for name, p in (("usb_nrzi", 40), ("usb_nrzi", 200), ("can_stuff", 200), ("manchester", 100)):
    code = next(mk() for mk in lct.LIBRARY if mk().name == name)
    want = lb.limits(code, p, p // 2)
    trial = lb.loop_trial(name, p)
    hi = solve(driver.walk(rig, trial, p, 1, p // 2))[0]
    lo = solve(driver.walk(rig, trial, p, -1, p // 2))[0]
    print("%-10s %4d %3d %2d   %8d..%-8d  %8d..%-8d   +-%.2f %%; derived -%.2f / +%.2f %%" % (
      name, p, want["run"], want["gap"], want["t_min"], want["t_max"], lo, hi, 100 * want["plan"],
      100 * want["fast"], 100 * want["slow"]))


if __name__ == "__main__":
  uart_tolerances()
  two_axis()
  loopback()
