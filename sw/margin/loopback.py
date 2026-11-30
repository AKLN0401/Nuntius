"""M4: lane 0 transmits a line code into lane 1 on chip; the transmit period is swept against a fixed receive period.

Tolerance derivation (spec R21, R22; run length from lct.py)
------------------------------------------------------------
Receive lane: period P, sample offset S, hard resync on either edge of pin A. An edge is detected in the
cycle e in which synchronized A differs from its previous value; the phase is 1 in cycle e + 1, so the
strobe is at e + S and reads the pin S clocks after the edge (the synchronizer delay cancels). Strobes
then follow every P clocks. The transmitter sends symbol j of a run during [j*T, (j+1)*T - 1] after the
run's first edge, T the transmit period.

An edge is taken only if the phase is not 0 and the once-per-period flag is clear (R22). The flag is
set by a resync and cleared in the cycle with phase P - 1, so an edge that arrives k clocks after the
last taken one is taken when k >= P + 1 and ignored when k <= P (at k = P the phase is 0).
  Slow transmitter (T > P): every edge is at least T >= P + 1 after the previous, so every edge is taken
  and the anchor gap is the longest run N of the code (lct.run_length). Strobe j reads symbol j when
  j*T <= S + j*P. A strobe in the cycle that detects the next edge still happens and reads the new level,
  so the run has exactly N strobes only when S + N*P > N*T. The binding limit is N*(T - P) < S, that is
  T <= P + floor((S - 1) / N).
  Fast transmitter (T < P): an edge one symbol after a taken edge (distance T <= P - 1) is ignored. The
  next edge is 2 symbols after the last taken one and is taken. The longest span between taken edges is
  G = N + 1 if the code can send a one-symbol run followed by a run of N, else N. The last strobe of the
  span, j = G - 1, must read symbol G - 1: S + (G-1)*P <= G*T - 1, that is G*(P - T) <= P - S - 1,
  T >= P - floor((P - S - 1) / G).
The lct.py estimate (P/2 - 2) / (N*P) assumes every edge resyncs and a 2-clock allowance.
"""

import isa
import lct
import protocols as pr

WORDS = (0xFCFCFCFC, 0xFFFFFFFF, 0x00000000, 0x3F3F3F3F)


def fast_gap(code, limit=40):
  """Longest span, in symbols, between taken edges when an edge less than two symbols after a taken edge is
  ignored. The first edge after the idle level is taken (R22)."""
  edges = lct.tx_graph(code)
  start = (next(iter(edges)), code.outmap[0][0], None)
  seen, todo, best = set(), [start], 0
  while todo:
    node, level, dist = todo.pop()
    if (node, level, dist) in seen:
      continue
    seen.add((node, level, dist))
    for nxt, a, _ in edges[node]:
      d = None if dist is None else min(dist + 1, limit)
      if a != level:
        if d is None:
          d = 0
        elif d >= 2:
          best = max(best, d)
          d = 0
      todo.append((nxt, a, d))
  return best


def limits(code, p, s):
  n = lct.run_length(code).values["run"]
  g = fast_gap(code)
  return {"run": n, "gap": g, "t_max": p + (s - 1) // n, "t_min": p - (p - s - 1) // g,
          "slow": s / (n * p), "fast": (p - s - 1) / (g * p), "plan": (p / 2 - 2) / (n * p)}


async def loop_run(rig, name, p_tx, p_rx, words=WORDS, s=None, sync=pr.SYNC_HARD):
  """Returns the words lane 1 received."""
  code = next(make() for make in lct.LIBRARY if make().name == name)
  s = p_rx // 2 if s is None else s
  pr.PadLoopback(rig)
  await rig.owner(7, 0, 0)
  await rig.owner(8, 0, 1)
  await rig.insel(1, 0, 5)
  await rig.insel(1, 1, 6)
  tx_sel1, tx_sel2 = code.tx.sels
  rx_sel1, rx_sel2 = code.rx.sels
  await pr.lane_setup(rig, 0, code.tx.table, code.outmap, p=p_tx, sel1=tx_sel1, sel2=tx_sel2,
                      k=code.tx.k, lsr_t=32, attach=True)
  await pr.lane_setup(rig, 1, code.rx.table, code.outmap, p=p_rx, s=s, sync=(sync, pr.EDGE_EITHER, 1),
                      sel1=rx_sel1, sel2=rx_sel2, k=code.rx.k, lsr_t=32, attach=True)
  await rig.engine_cfg(0, 1)
  await rig.engine_cfg(1, 1)
  tx = pr.Prog()
  tx.lane("state", code.tx.start)
  tx.lane("tx")
  tx.irq("set", 0)
  tx.wait(1, "lane", isa.LANE_FLAGS["underrun"])
  tx.lane("disable")
  tx.label("end").jmp("always", "end")
  rx = pr.Prog()
  rx.lane("state", code.rx.start)
  rx.wait(1, "irq", 0)
  wait = max(0, p_tx + p_tx // 2 - s - 1 - 2)
  rx.set("y", wait)
  rx.label("w").jmp("y--", "w")
  rx.lane("rx")
  rx.label("end").jmp("always", "end")
  await rig.load(0, tx.words())
  await rig.load(1, rx.words())
  for w in words[:rig.fifo_depth]:
    await rig.tx_put(0, w)
  await rig.start(1)
  await rig.start(0)
  limit = int((3 * 32 * len(words) + 40) * max(p_tx, p_rx))
  await rig.run_until(lambda: any(o for _, _, o in rig.trace) and rig.uio_oe == 0, limit)
  await rig.cycle(6 * p_rx)
  return await rig.rx_drain(1)


def loop_trial(name, p_rx, words=WORDS, s=None):
  """trial(rig, p_tx, y): true when lane 1 returns exactly the transmitted words."""
  async def trial(rig, p_tx, y=None):
    got = await loop_run(rig, name, p_tx, p_rx, words, s)
    return got == list(words[:rig.fifo_depth])
  return trial
