"""Line-code transducer (LCT) tables: a library of line codes and their machine-checked certificates.

A lane's LCT (spec.md R23) is a table indexed by {state, sel2, sel1, sel0}. Because a table is a
finite transducer, its properties can be decided exhaustively rather than tested:

  round trip   the receive table decodes exactly the bits the transmit table consumed, for every
               input sequence, with bounded lag, and raises no error event on a valid line;
  run length   the longest run of equal line levels the transmitter can produce, which bounds how
               long the receiver's clock recovery runs without an edge, hence its frequency tolerance;
  liveness     the transmitter can never stop consuming data (no cycle of inserted symbols);
  overhead     the worst-case ratio of inserted symbols to data bits over any cycle.

Model assumptions, stated in every certificate:
  - the transmitter always has data (LSR never empty), so a sel source "LSR empty" reads 0 in TX;
  - the channel is ideal and the receiver takes one sample per transmitted symbol, starting aligned
    with the transmitter in the code's start states;
  - the counter is tracked exactly up to min(K + 1, 255): values above K never equal K again until
    cleared, and the hardware saturates at 255, so the abstraction preserves "counter hit".

Run: python3 lct.py    (certifies the built-in library; exit status 1 if any proof fails)
"""

import sys
from collections import deque
from fractions import Fraction

SEL_ZERO, SEL_PIN_B, SEL_HIT, SEL_LSR_EMPTY = 0, 1, 2, 3
CNT_HOLD, CNT_INC, CNT_CLEAR, CNT_ONE = 0, 1, 2, 3


def entry(next_state, out_sym, adv, cnt_op=CNT_HOLD, event=0):
  return (next_state << 6) | (out_sym << 4) | (adv << 3) | (cnt_op << 1) | event


def unpack(e):
  return (e >> 6) & 15, (e >> 4) & 3, (e >> 3) & 1, (e >> 1) & 3, e & 1


def index(state, sel2, sel1, sel0):
  return (state << 3) | (sel2 << 2) | (sel1 << 1) | sel0


def build(n_states, rule):
  """rule(state, sel2, sel1, sel0) -> (next, out_sym, adv[, cnt_op[, event]]) or None (entry stays 0)."""
  table = [0] * 128
  for s in range(n_states):
    for sym in range(8):
      r = rule(s, (sym >> 2) & 1, (sym >> 1) & 1, sym & 1)
      if r is not None:
        table[index(s, (sym >> 2) & 1, (sym >> 1) & 1, sym & 1)] = entry(*r)
  return table


class Side:
  """One lane's table and the configuration the step depends on (R6 LCTCFG, R23)."""

  def __init__(self, table, start, sel1=SEL_ZERO, sel2=SEL_ZERO, k=0, states=16):
    self.table = table
    self.start = start
    self.sels = (sel1, sel2)
    self.k = k
    self.mask = states - 1

  def count(self, c, op):
    # Exact up to K + 1; the hardware counter saturates at 255 (R23), which matters when K = 255.
    cap = min(self.k + 1, 255)
    if op == CNT_INC:
      return min(cap, c + 1)
    if op == CNT_CLEAR:
      return 0
    if op == CNT_ONE:
      return min(cap, 1)
    return c

  def sel_value(self, src, c, pin_b, tx):
    if src == SEL_ZERO:
      return 0
    if src == SEL_HIT:
      return int(c == self.k)
    if src == SEL_PIN_B and not tx:
      return pin_b
    if src == SEL_LSR_EMPTY and tx:
      return 0
    raise ValueError("sel source %d is outside the certificate model on the %s side" % (src, "TX" if tx else "RX"))

  def step(self, state, c, sel0, pin_b=0, tx=True):
    s1 = self.sel_value(self.sels[0], c, pin_b, tx)
    s2 = self.sel_value(self.sels[1], c, pin_b, tx)
    j = index(state & self.mask, s2, s1, sel0)
    nxt, sym, adv, op, event = unpack(self.table[j])
    return nxt & self.mask, self.count(c, op), sym, adv, event, j


class Code:
  def __init__(self, name, tx, rx, outmap, symbol_cycles, note):
    self.name = name
    self.tx = tx
    self.rx = rx
    self.outmap = outmap  # out_sym -> (line A, line B)
    self.symbol_cycles = symbol_cycles
    self.note = note


class Result:
  def __init__(self, ok, detail, trace=None, **values):
    self.ok = ok
    self.detail = detail
    self.trace = trace or []
    self.values = values


def round_trip(code, max_lag=16):
  """Breadth-first search of the TX x channel x RX product with a queue of bits in flight."""
  tx, rx = code.tx, code.rx
  start = (tx.start, 0, None, rx.start, 0, ())
  parent = {start: None}
  todo = deque([start])
  worst = 0
  tx_used = set()
  rx_used = set()
  while todo:
    st = todo.popleft()
    ts, tc, pend, rs, rc, queue = st
    for b in ((0, 1) if pend is None else (pend,)):
      tn, tc2, sym, adv, _, tj = tx.step(ts, tc, b, tx=True)
      a, lb = code.outmap[sym]
      rn, rc2, rsym, radv, rev, rj = rx.step(rs, rc, a, lb, tx=False)
      tx_used.add(tj)
      rx_used.add(rj)
      q = queue + (b,) if adv else queue
      fail = None
      if rev:
        fail = "receiver raised an event on a valid line"
      elif radv:
        if not q:
          fail = "receiver emitted a bit the transmitter never sent"
        elif q[0] != rsym & 1:
          fail = "receiver decoded %d where the transmitter sent %d" % (rsym & 1, q[0])
        else:
          q = q[1:]
      if fail is None and len(q) > max_lag:
        fail = "receiver lags the transmitter by more than %d bits" % max_lag
      if fail:
        return Result(False, fail, trace_to(parent, st) + [(b, sym)])
      worst = max(worst, len(q))
      ns = (tn, tc2, None if adv else b, rn, rc2, q)
      if ns not in parent:
        parent[ns] = (st, (b, sym))
        todo.append(ns)
  return Result(True, "proved", states=len(parent), max_lag=worst,
                tx_entries=len(tx_used), rx_entries=len(rx_used))


def trace_to(parent, st):
  steps = []
  while parent[st] is not None:
    st, step = parent[st]
    steps.append(step)
  return steps[::-1]


def tx_graph(code):
  """Reachable TX nodes (state, counter, pending bit) and edges (next node, line A level, adv)."""
  tx = code.tx
  start = (tx.start, 0, None)
  edges = {}
  todo = [start]
  while todo:
    node = todo.pop()
    if node in edges:
      continue
    s, c, pend = node
    out = []
    for b in ((0, 1) if pend is None else (pend,)):
      n, c2, sym, adv, _, _ = tx.step(s, c, b, tx=True)
      nxt = (n, c2, None if adv else b)
      out.append((nxt, code.outmap[sym][0], adv))
      todo.append(nxt)
    edges[node] = out
  return edges


def longest_path(nodes, succ):
  """Longest path length (in edges) from each node through succ(node); None if a cycle is reachable."""
  sys.setrecursionlimit(10000)
  memo = {}
  on_stack = set()

  def f(n):
    if n in memo:
      return memo[n]
    if n in on_stack:
      raise RecursionError
    on_stack.add(n)
    best = 0
    for m in succ(n):
      best = max(best, 1 + f(m))
    on_stack.discard(n)
    memo[n] = best
    return best

  try:
    return max((f(n) for n in nodes), default=0)
  except RecursionError:
    return None


def run_length(code):
  edges = tx_graph(code)
  nodes = [(n, lv) for n in edges for lv in (0, 1)]

  def succ(nl):
    n, lv = nl
    return [(m, lv) for m, a, _ in edges[n] if a == lv]

  longest = longest_path(nodes, succ)
  if longest is None:
    return Result(False, "unbounded: the transmitter can hold one level forever", run=None)
  tol = None
  p = code.symbol_cycles
  if p:
    # Hard sync on every edge, sample at mid-symbol; allow 2 cycles for synchronizer and phase quantization.
    margin = Fraction(p, 2) - 2
    tol = margin / (longest * p) if margin > 0 else Fraction(0)
  return Result(True, "bounded", run=longest, tolerance=tol)


def liveness(code):
  edges = tx_graph(code)

  def succ_stall(n):
    return [m for m, _, adv in edges[n] if adv == 0]

  burst = longest_path(list(edges), succ_stall)
  if burst is None:
    return Result(False, "the transmitter can insert symbols forever without consuming data", overhead=None)
  overhead = max_cycle_ratio(edges)
  return Result(True, "proved", burst=burst, overhead=overhead)


def max_cycle_ratio(edges):
  """Maximum over cycles of (inserted symbols) / (data bits), by bisection on Bellman-Ford."""
  nodes = list(edges)
  arcs = [(n, m, adv) for n in nodes for m, _, adv in edges[n]]

  def positive_cycle(lam):
    dist = {n: 0.0 for n in nodes}
    for _ in range(len(nodes)):
      changed = False
      for n, m, adv in arcs:
        w = (1 - adv) - lam * adv
        if dist[n] + w > dist[m] + 1e-12:
          dist[m] = dist[n] + w
          changed = True
      if not changed:
        return False
    return True

  lo, hi = 0.0, 64.0
  if not positive_cycle(lo):
    return Fraction(0)
  for _ in range(40):
    mid = (lo + hi) / 2
    if positive_cycle(mid):
      lo = mid
    else:
      hi = mid
  return Fraction(hi).limit_denominator(64)


def certify(code):
  return {"round_trip": round_trip(code), "run_length": run_length(code), "liveness": liveness(code)}


# ---- Library ---------------------------------------------------------------------------------

def usb_nrzi():
  """USB NRZI with a stuffed 0 after six 1s. TX state = line level; counter counts 1s, K = 6."""
  def tx(level, _s2, hit, b):
    if hit:
      return 1 - level, 1 - level, 0, CNT_CLEAR
    if b == 1:
      return level, level, 1, CNT_INC
    return 1 - level, 1 - level, 1, CNT_CLEAR

  def rx(level, _s2, hit, a):
    if hit:
      return a, 0, 0, CNT_CLEAR, int(a == level)  # stuff bit must be a transition
    if a == level:
      return level, 1, 1, CNT_INC
    return a, 0, 1, CNT_CLEAR

  return Code("usb_nrzi", Side(build(2, tx), 0, sel1=SEL_HIT, k=6), Side(build(2, rx), 0, sel1=SEL_HIT, k=6),
              outmap=[(0, 1), (1, 0), (0, 0), (0, 0)], symbol_cycles=40,
              note="USB low speed: 1.5 Mbit/s, 40 clocks per bit at 60 MHz; differential pair on A and B")


def can_stuff():
  """CAN NRZ with a complementary stuff bit after five equal bits. State 0/1 = last bit, 2 = start of frame."""
  START = 2

  def tx(last, _s2, hit, b):
    if last == START:
      return b, b, 1, CNT_ONE
    if hit:
      return 1 - last, 1 - last, 0, CNT_ONE
    if b == last:
      return b, b, 1, CNT_INC
    return b, b, 1, CNT_ONE

  def rx(last, _s2, hit, a):
    if last == START:
      return a, a, 1, CNT_ONE
    if hit:
      return a, 0, 0, CNT_ONE, int(a == last)  # stuff error: six equal bits
    if a == last:
      return a, a, 1, CNT_INC
    return a, a, 1, CNT_ONE

  return Code("can_stuff", Side(build(3, tx), START, sel1=SEL_HIT, k=5), Side(build(3, rx), START, sel1=SEL_HIT, k=5),
              outmap=[(0, 0), (1, 0), (0, 0), (0, 0)], symbol_cycles=60,
              note="CAN 1 Mbit/s, 60 clocks per bit at 60 MHz; stuffing region only (SOF to CRC)")


def manchester():
  """IEEE 802.3 Manchester: symbol = half bit; first half is the complement, second half the bit."""
  def tx(half, _s2, _s1, b):
    if half == 0:
      return 1, 1 - b, 0
    return 0, b, 1

  def rx(state, _s2, _s1, a):
    if state == 0:
      return 1 + a, 0, 0
    first = state - 1
    if a != first:
      return 0, a, 1
    return 1 + a, 0, 0, CNT_HOLD, 1  # no mid-bit transition: code violation, slip

  return Code("manchester", Side(build(2, tx), 0), Side(build(3, rx), 0),
              outmap=[(0, 0), (1, 0), (0, 0), (0, 0)], symbol_cycles=30,
              note="1 Mbit/s, 30 clocks per half bit at 60 MHz (10BASE-T TX uses 3)")


def biphase_mark():
  """Biphase mark (S/PDIF, AES3): a transition at every bit start, plus one mid-bit for a 1.
  State = 2 * line level + half."""
  def tx(state, _s2, _s1, b):
    level, half = state >> 1, state & 1
    if half == 0:
      return 2 * (1 - level) + 1, 1 - level, 0
    out = level ^ b
    return 2 * out, out, 1

  def rx(state, _s2, _s1, a):
    prev, half = state >> 1, state & 1
    if half == 0:
      return 2 * a + 1, 0, 0, CNT_HOLD, int(a == prev)  # missing bit-start transition
    return 2 * a, int(a != prev), 1

  return Code("biphase_mark", Side(build(4, tx), 0), Side(build(4, rx), 0),
              outmap=[(0, 0), (1, 0), (0, 0), (0, 0)], symbol_cycles=30,
              note="1 Mbit/s, 30 clocks per half bit at 60 MHz")


def nrz():
  """Plain NRZ, for contrast: no transition guarantee, so framing (UART start/stop) must supply edges."""
  return Code("nrz", Side(build(1, lambda s, s2, s1, b: (0, b, 1)), 0),
              Side(build(1, lambda s, s2, s1, a: (0, a, 1)), 0),
              outmap=[(0, 0), (1, 0), (0, 0), (0, 0)], symbol_cycles=60, note="reference case")


LIBRARY = [usb_nrzi, can_stuff, manchester, biphase_mark, nrz]


def report(code, cert):
  rt, rl, lv = cert["round_trip"], cert["run_length"], cert["liveness"]
  lines = [code.name + ": " + code.note]
  if rt.ok:
    lines.append("  round trip   proved over %d product states; max lag %d bits; TX uses %d entries, RX %d"
                 % (rt.values["states"], rt.values["max_lag"], rt.values["tx_entries"], rt.values["rx_entries"]))
  else:
    lines.append("  round trip   FAILED: %s" % rt.detail)
    lines.append("               trace (input bit, symbol): %s" % rt.trace)
  if rl.ok:
    tol = rl.values["tolerance"]
    tol_txt = "±%.2f %% clock tolerance at %d clocks per symbol" % (float(tol) * 100, code.symbol_cycles) if tol else ""
    lines.append("  run length   at most %d equal symbols; %s" % (rl.values["run"], tol_txt))
  else:
    lines.append("  run length   %s" % rl.detail)
  if lv.ok:
    lines.append("  liveness     proved; worst-case overhead %s inserted per data bit, at most %d in a row"
                 % (lv.values["overhead"], lv.values["burst"]))
  else:
    lines.append("  liveness     FAILED: %s" % lv.detail)
  return "\n".join(lines)


def main():
  failed = False
  for make in LIBRARY:
    code = make()
    cert = certify(code)
    print(report(code, cert))
    failed |= not (cert["round_trip"].ok and cert["liveness"].ok)
  return 1 if failed else 0


if __name__ == "__main__":
  sys.exit(main())
