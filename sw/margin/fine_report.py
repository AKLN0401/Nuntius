"""Fine-step USB, drift, and PRBS results on the ISS.

Run: cd sw && python3 -m margin.fine_report
"""

import math

from margin import driver, fine, loopback as lb, m5
from margin.driver import solve
from rig import IssRig


def usb_fine():
  plan = fine.usb_plan()
  n = len(plan.symbols)
  lim = lb.limits(plan.code, 40, 20)
  rig = IssRig()
  print("USB low speed, bit period in 1/32 clock (40 clocks = 1280)")
  print("continuous derivation: loopback %.3f..%.3f clocks (P + S/N, P - (P-S-1)/G), device decoder %.3f..%.3f" % (
    40 - 19 / lim["gap"], 40 + 20 / lim["run"], 40 - 20 / 7, 40 + 20 / 7))
  print("dither shifts a boundary by less than 1/N clock (%.1f steps) in either direction" % (32 / lim["run"]))
  for label, trial, predict in (
      ("loopback P=40", fine.fine_trial(plan, 40), lambda t: fine.predict_loopback(plan, fine.slot_lengths(n, t), 40)),
      ("device decoder", fine.decoder_trial(plan), lambda t: fine.predict_decoder(plan, fine.slot_lengths(n, t)))):
    (lo, lo_bad), (hi, hi_bad) = solve(fine.boundaries(rig, trial, 1280, 140))
    ok = [t for t in range(1100, 1460) if predict(t)]
    print("%-15s last pass / first fail  low %d/%d  high %d/%d  = %.3f..%.3f clocks (%+.2f%% / %+.2f%%); rule model %d..%d"
          % (label, lo, lo_bad, hi, hi_bad, lo / 32, hi / 32, 100 * (lo / 32 - 40) / 40, 100 * (hi / 32 - 40) / 40,
             ok[0], ok[-1]))


def drift():
  print("\nDrift (bit period changes by d/32 clock per bit, centred on the nominal period); first failing d")
  print("code        P   symbols  d>0: meas / model / closed form   d<0: meas / model / closed form")
  for name, p in (("usb_nrzi", 40), ("can_stuff", 60), ("manchester", 60)):
    plan = fine.plan_for(name)
    n = len(plan.symbols)
    trial = fine.fine_trial(plan, p)
    lim = lb.limits(plan.code, p, p // 2)
    form = fine.drift_closed_form(plan, p, lim["run"], lim["gap"])
    rig = IssRig()
    cells = []
    for sign in (1, -1):
      meas = model = None
      for d in range(1, 200):
        lengths = fine.slot_lengths(n, 32 * p, sign * d)
        if max(lengths) > 95 or max(lengths) // 2 >= min(lengths):
          break
        if model is None and not fine.predict_loopback(plan, lengths, p):
          model = d
        if meas is None and not solve(driver.run_trial(rig, trial, 32 * p, sign * d)):
          meas = d
        if meas is not None:
          break
      bound = min(v for (sg, _), v in form.items() if sg == sign)
      cells.append("%d / %d / %.2f -> %d" % (meas, model, bound, math.ceil(bound)))
    print("%-10s %3d  %5d   %-30s %s" % (name, p, n, cells[0], cells[1]))


def prbs():
  print("\nPRBS word-error counter (engine 0 generates and injects, engine 1 regenerates and counts)")
  print("PRBS  bits/word  words/s at 60 MHz  every  compared  injected  counted")
  for n in (31, 15):
    wps, bits = m5.words_per_second(n)
    for every in (65535, 97, 1000):
      rig = IssRig()
      probe = m5.WordProbe(rig, m5.checker_top(n, every, 24))
      cyc = 10100 * bits
      errors, flags = solve(m5.count_run(rig, n, every, cyc))
      compared = probe.words - 1
      print("%-5d %5d  %12.3f M  %6s  %8d  %8d  %7d  flags %d" % (
        n, bits, wps / 1e6, "none" if every == 65535 else every, compared, 0 if every == 65535 else compared // every,
        errors, flags))


def shmoo():
  words = m5.prbs_words(15, 100)
  plan = fine.lct_plan("usb_nrzi", [m5.PREAMBLE] + words)
  n = len(plan.symbols)
  print("\nPRBS15 stream through the USB loopback (P=40), 100 words = 3200 bits: errors against bit period")
  print("period (clocks)  word errors  bit errors  rule model")
  for t32 in (1150, 1190, 1198, 1200, 1202, 1204, 1280, 1366, 1368, 1369, 1372, 1420):
    got, want = solve(m5.stream_run(IssRig(), words, t32 / 32))
    werr, berr = m5.score(got, want)
    print("%8.3f %12d %11d %10s" % (t32 / 32, werr, berr, "pass" if fine.predict_loopback(
      plan, fine.slot_lengths(n, t32), 40) else "fail"))


if __name__ == "__main__":
  usb_fine()
  drift()
  prbs()
  shmoo()
