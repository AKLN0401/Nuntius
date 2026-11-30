"""One interface for margin sweeps on the ISS and on the cocotb RTL.

A trial is `async def trial(rig, x, y) -> bool` written against the scenario rig (rig.py), so the
same sweep runs on IssRig and on CocotbRig. `solve` runs a coroutine to completion on the ISS, whose
rig never suspends. Every trial starts from a fresh chip (`rig.fresh`).
"""

from rig import IssRig


def solve(coro):
  try:
    coro.send(None)
  except StopIteration as stop:
    return stop.value
  raise RuntimeError("coroutine suspended on the ISS")


def iss_rig():
  return IssRig()


async def run_trial(rig, trial, x=None, y=None):
  await rig.fresh()
  return bool(await trial(rig, x, y))


async def sweep_grid(rig, trial, xs, ys):
  """Pass/fail matrix m[row][col] = trial(rig, xs[col], ys[row])."""
  matrix = []
  for y in ys:
    row = []
    for x in xs:
      row.append(await run_trial(rig, trial, x, y))
    matrix.append(row)
  return matrix


async def bisect(rig, trial, good, bad, y=None):
  """Monotone boundary on an integer axis: trial passes at `good`, fails at `bad`. Returns the adjacent pair
  (last passing value, first failing value), tried in trial(rig, value, y)."""
  while abs(bad - good) > 1:
    mid = (good + bad) // 2
    if await run_trial(rig, trial, mid, y):
      good = mid
    else:
      bad = mid
  return good, bad


async def walk(rig, trial, start, step, limit, y=None):
  """First failure met when stepping from `start` (which passes) by `step` clocks, at most `limit` steps.
  Unlike bisect it does not assume the passing set is one interval (a decoder can pass again far outside its
  tolerance). Returns (last passing value, first failing value)."""
  good = start
  for _ in range(limit):
    if not await run_trial(rig, trial, good + step, y):
      return good, good + step
    good += step
  raise RuntimeError("no failure within %d steps of %d" % (limit, start))


def shmoo_text(matrix, xs, ys, xlabel="x", ylabel="y", fmt="%g"):
  """Rows are ys (first row printed first), columns xs; '#' pass, '.' fail. Axis values are printed
  vertically above the columns and at the left of each row."""
  head = [fmt % x for x in xs]
  width = max(len(h) for h in head)
  lines = ["%s (columns) by %s (rows)" % (xlabel, ylabel)]
  rowlab = [fmt % y for y in ys]
  lw = max(len(s) for s in rowlab)
  for r in range(width):
    lines.append(" " * (lw + 1) + "".join(h.rjust(width)[r] for h in head))
  for lab, row in zip(rowlab, matrix):
    lines.append(lab.rjust(lw) + " " + "".join("#" if ok else "." for ok in row))
  return "\n".join(lines)
