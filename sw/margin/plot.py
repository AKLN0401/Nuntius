"""Two-axis shmoo of a UART link measured on the ISS, drawn as an SVG with the derived boundary on top.

The chip transmits at period T, a UART receiver model (16x, centre sampling) echoes with rising edges 16
clocks late, and the chip samples the echo at offset S. Each cell is one run; the dashed rectangle is the
pass region derived from the models before measuring (uart.rx_limits, uart.eye_limits).

Run: cd sw && python3 -m margin.plot [--out ../docs/img/shmoo_uart.svg]
"""

import argparse

from margin import driver, uart
from margin.driver import solve
from rig import IssRig

PD = 512
SKEW = 16
KW = dict(oversample=16, centre=8, tick=32, phase=0)
XS = list(range(468, 558, 3))
YS = list(range(0, PD, 16)) + [PD - 1]
CELL_W, CELL_H = 16, 10
LEFT, TOP, RIGHT, BOTTOM = 64, 40, 20, 56
PASS_FILL, FAIL_FILL, LINE = "#2a9d8f", "#e9ecef", "#1d3557"


def measure():
  m = solve(driver.sweep_grid(IssRig(), uart.answer_trial(KW, PD, SKEW), XS, YS))
  delta = solve(uart.answer_run(IssRig(), PD, 100, KW, PD, SKEW))[2][0]
  return m, uart.rx_limits(16, 8, 32, delta), uart.eye_limits(PD, PD, SKEW)


def svg(m, t_lim, s_lim):
  w = LEFT + CELL_W * len(XS) + RIGHT
  h = TOP + CELL_H * len(YS) + BOTTOM
  out = ['<svg xmlns="http://www.w3.org/2000/svg" width="%d" height="%d" viewBox="0 0 %d %d" '
         'font-family="Helvetica, Arial, sans-serif" font-size="11">' % (w, h, w, h),
         '<rect width="%d" height="%d" fill="#ffffff"/>' % (w, h),
         '<text x="%d" y="18" font-size="13" fill="#212529">UART link shmoo, measured cell by cell; dashed: derived '
         'pass region</text>' % LEFT]
  for r, row in enumerate(m):
    for c, ok in enumerate(row):
      out.append('<rect x="%d" y="%d" width="%d" height="%d" fill="%s" stroke="#ffffff" stroke-width="1"/>' % (
        LEFT + c * CELL_W, TOP + r * CELL_H, CELL_W, CELL_H, PASS_FILL if ok else FAIL_FILL))
  c0 = next(i for i, x in enumerate(XS) if x >= t_lim[0])
  c1 = max(i for i, x in enumerate(XS) if x <= t_lim[1])
  r0 = next(i for i, y in enumerate(YS) if y >= s_lim[0])
  r1 = max(i for i, y in enumerate(YS) if y <= s_lim[1])
  out.append('<rect x="%d" y="%d" width="%d" height="%d" fill="none" stroke="%s" stroke-width="2" '
             'stroke-dasharray="6 3"/>' % (LEFT + c0 * CELL_W, TOP + r0 * CELL_H, (c1 - c0 + 1) * CELL_W,
                                           (r1 - r0 + 1) * CELL_H, LINE))
  y_axis = TOP + CELL_H * len(YS)
  for c, x in enumerate(XS):
    if c % 3 == 0:
      out.append('<text x="%d" y="%d" text-anchor="middle" fill="#495057">%d</text>' % (
        LEFT + c * CELL_W + CELL_W // 2, y_axis + 14, x))
  out.append('<text x="%d" y="%d" text-anchor="middle" fill="#212529">chip transmit bit period T (clocks at 60 MHz; '
             'nominal %d)</text>' % (LEFT + CELL_W * len(XS) // 2, y_axis + 34, PD))
  for r, y in enumerate(YS):
    if r % 4 == 0 or r == len(YS) - 1:
      out.append('<text x="%d" y="%d" text-anchor="end" fill="#495057">%d</text>' % (
        LEFT - 6, TOP + r * CELL_H + CELL_H - 1, y))
  out.append('<text transform="translate(16 %d) rotate(-90)" text-anchor="middle" fill="#212529">sample offset S '
             '(clocks)</text>' % (TOP + CELL_H * len(YS) // 2))
  out.append('<rect x="%d" y="%d" width="10" height="10" fill="%s"/><text x="%d" y="%d" fill="#212529">decodes</text>'
             % (w - 170, y_axis + 40, PASS_FILL, w - 156, y_axis + 49))
  out.append('<rect x="%d" y="%d" width="10" height="10" fill="%s"/><text x="%d" y="%d" fill="#212529">fails</text>'
             % (w - 90, y_axis + 40, FAIL_FILL, w - 76, y_axis + 49))
  out.append("</svg>")
  return "\n".join(out) + "\n"


def main():
  ap = argparse.ArgumentParser()
  ap.add_argument("--out", default="../docs/img/shmoo_uart.svg")
  out = ap.parse_args().out
  m, t_lim, s_lim = measure()
  derived = [[t_lim[0] <= x <= t_lim[1] and s_lim[0] <= y <= s_lim[1] for x in XS] for y in YS]
  diff = sum(a != b for ra, rb in zip(m, derived) for a, b in zip(ra, rb))
  print("cells %d, passing %d, differing from derived %d; derived T %s, S %s" % (
    len(XS) * len(YS), sum(map(sum, m)), diff, t_lim, s_lim))
  with open(out, "w") as f:
    f.write(svg(m, t_lim, s_lim))


if __name__ == "__main__":
  main()
