"""F1 sweeps: transmit a USB packet at each target bit period and measure the pad trace.

Run: cd sw && python3 -m margin.f1_sweep
"""

import protocols as pr
from margin import method_a, method_b, method_c, usbwave as u

TARGETS = [round(36.8 + 0.1 * i, 1) for i in range(65)]  # 40 clocks +- 8 %, 0.1 clock = 0.25 % steps


def measure(trace, period, payload):
  runs = u.runs_of(trace)
  data, extra, se0, jafter = u.decode_runs(runs, period)
  stats = u.edge_stats(runs, period)
  stats.update(ok=(data == u.packet_bytes(payload) and extra == 0), se0=se0, jafter=jafter)
  try:
    nominal = u.decode_runs(runs, period, nominal=40)
    stats["nominal_ok"] = nominal[0] == u.packet_bytes(payload)
  except AssertionError:
    stats["nominal_ok"] = False
  return stats


def sweep(method, targets=TARGETS, payload=u.PAYLOAD, **kw):
  return [(t, measure(method.trace_for(t, payload, **kw), t, payload)) for t in targets]


def summary(rows):
  err = [abs(s["period"] - t) for t, s in rows]
  steps = [b[1]["period"] - a[1]["period"] for a, b in zip(rows, rows[1:])]
  return {
    "points": len(rows),
    "decoded": sum(s["ok"] for _, s in rows),
    "max_period_err": max(err),
    "max_edge_dev": max(s["edge_dev"] for _, s in rows),
    "max_interval_err": max(s["interval_err"] for _, s in rows),
    "min_step": min(steps),
    "max_step": max(steps),
    "nominal40_pass": [t for t, s in rows if s["nominal_ok"]],
  }


def method_b_coverage(step=0.1, lo=36.8, hi=43.2, max_p=None):
  """Targets on the grid that no (m, P, K) table reaches within half a step; max_p limits the stretch size."""
  cands = [c for c in method_b.candidates() if max_p is None or c[1] <= max_p]
  miss = []
  for t in TARGETS:
    near = [c for c in cands if abs(c[0] - t) <= step / 2 + 1e-9]
    if not near:
      miss.append(t)
  worst_p = max(min(c[1] for c in cands if abs(c[0] - t) <= step / 2 + 1e-9) for t in TARGETS if t not in miss)
  return miss, worst_p


if __name__ == "__main__":
  for name, method in (("c lane restart", method_c), ("a bit-bang + pacer", method_a)):
    s = summary(sweep(method))
    print(name, {k: (round(v, 3) if isinstance(v, float) else v) for k, v in s.items() if k != "nominal40_pass"},
          "nominal-40 receiver passes", s["nominal40_pass"][0], "..", s["nominal40_pass"][-1])
  for max_p in (None, 14, 10):
    miss, worst_p = method_b_coverage(max_p=max_p)
    print("b coverage max_p", max_p, "missed", len(miss), "of", len(TARGETS), "worst stretch", worst_p)
