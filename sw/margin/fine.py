"""M1/M4 with fine bit-rate steps and linear drift: lane restart per symbol (method c), loopback, device decoder.

The engine restarts the transmit lane once per symbol (R20), so symbol j starts at a fixed offset after restart j
and the symbol spacing is the engine's slot length L_j. Slot lengths come from a rational schedule of the bit
period in 1/32 clock: p_j = (t32 + d * (j - (n - 1) / 2)) / 32, with L_j = floor(cum_{j+1}) - floor(cum_j) of its
cumulative sum. With d = 0 this is the 32-bit dither pattern of method_c (same sequence, checked in test_m5).
A slot is LANE tx with a delay field plus padding SETs (up to 32 clocks each).
"""

import lct
import protocols as pr
from margin import method_c, usbwave as u
from margin.loopback import WORDS


def slot_lengths(n, t32, drift=0):
  """Integer slot lengths for n symbols; t32 is the centre bit period in 1/32 clock, drift the change per bit
  in 1/32 clock (positive: the period grows along the packet)."""
  cum, out, prev = 0, [], 0
  for j in range(n):
    cum += 2 * t32 + drift * (2 * j - (n - 1))
    out.append(cum // 64 - prev)
    prev = cum // 64
  return out


class Plan:
  """What is transmitted: words, per-symbol (A, B) levels, and the transmit table."""

  def __init__(self, name, words, symbols, tx_table, tx_cfg, start, code):
    self.name, self.words, self.symbols = name, list(words), symbols
    self.tx_table, self.tx_cfg, self.start, self.code = tx_table, tx_cfg, start, code
    self.levels = [a for a, _ in symbols]


def usb_plan(payload=u.PAYLOAD):
  data = bytes(u.packet_bytes(payload))
  return Plan("usb_nrzi", u.packet_words(payload), pr.usb_line_symbols(data), method_c.usb_table(),
              (lct.SEL_HIT, lct.SEL_LSR_EMPTY, 6), 0, lct.usb_nrzi())


def lct_plan(name, words):
  """Symbols the code's transmit table emits for the words (no end marker)."""
  code = next(mk() for mk in lct.LIBRARY if mk().name == name)
  tx = code.tx
  bits = [(w >> i) & 1 for w in words for i in range(32)]
  state, cnt, syms, pos = tx.start, 0, [], 0
  while pos < len(bits):
    state, cnt, sym, adv, _, _ = tx.step(state, cnt, bits[pos], tx=True)
    syms.append(code.outmap[sym])
    pos += adv
  return Plan(name, words, syms, tx.table, (tx.sels[0], tx.sels[1], tx.k), tx.start, code)


def plan_for(name):
  if name == "usb_nrzi":
    return usb_plan()
  return lct_plan(name, WORDS[:2] if name == "can_stuff" else WORDS[:1])


def wait_ticks(prog, ticks):
  while ticks > 0:
    d = min(32, ticks)
    prog.set("x", 0, delay=d - 1)
    ticks -= d


def firmware(plan, lengths, p_tx, p_rx):
  prog = pr.Prog()
  prog.lane("state", plan.start)
  for j, length in enumerate(lengths):
    if j == 0:
      prog.lane("tx")
      d = min(31, length - 3)
      prog.irq("set", 0, delay=d)
      wait_ticks(prog, length - 2 - d)
    elif j < len(lengths) - 1:
      d = min(31, length - 1)
      prog.lane("tx", delay=d)
      wait_ticks(prog, length - 1 - d)
    else:
      prog.lane("tx")
      wait_ticks(prog, p_tx + p_rx + 8 - 1)
  prog.lane("disable")
  prog.label("end").jmp("always", "end")
  return prog.words()


def p_tx_for(p_rx):
  return 3 * p_rx // 4


async def loop_run(rig, plan, lengths, p_rx, s=None):
  """Lane 0 sends the plan to lane 1 over the pad loopback; returns the words lane 1 received."""
  s = p_rx // 2 if s is None else s
  p_tx = min(p_tx_for(p_rx), min(lengths[:-1]))
  assert max(lengths[:-1]) // 2 < p_tx, "slot range %d..%d needs the lane period in (max/2, min]" % (min(lengths), max(lengths))
  code = plan.code
  pr.PadLoopback(rig)
  await rig.owner(7, 0, 0)
  await rig.owner(8, 0, 1)
  await rig.insel(1, 0, 5)
  await rig.insel(1, 1, 6)
  sel1, sel2, k = plan.tx_cfg
  rx_sel1, rx_sel2 = code.rx.sels
  await pr.lane_setup(rig, 0, plan.tx_table, code.outmap, p=p_tx, sel1=sel1, sel2=sel2, k=k, lsr_t=32, attach=True)
  await pr.lane_setup(rig, 1, code.rx.table, code.outmap, p=p_rx, s=s, sync=(pr.SYNC_HARD, pr.EDGE_EITHER, 1),
                      sel1=rx_sel1, sel2=rx_sel2, k=code.rx.k, lsr_t=32, attach=True)
  await rig.engine_cfg(0, 1)
  await rig.engine_cfg(1, 1)
  rx = pr.Prog()
  rx.lane("state", code.rx.start)
  rx.wait(1, "irq", 0)
  rx.set("y", max(0, p_tx + p_tx // 2 - s - 1 - 2))
  rx.label("w").jmp("y--", "w")
  rx.lane("rx")
  rx.label("end").jmp("always", "end")
  await rig.load(0, firmware(plan, lengths, p_tx, p_rx))
  await rig.load(1, rx.words())
  for w in plan.words[:rig.fifo_depth]:
    await rig.tx_put(0, w)
  await rig.start(1)
  await rig.start(0)
  await rig.run_until(lambda: any(o for _, _, o in rig.trace) and rig.uio_oe == 0, sum(lengths) + 600)
  await rig.cycle(6 * p_rx)
  return await rig.rx_drain(1)


def fine_trial(plan, p_rx, s=None):
  """trial(rig, t32, drift): lane 1 returns exactly the words sent at centre period t32/32 clocks."""
  async def trial(rig, t32, drift=0):
    lengths = slot_lengths(len(plan.symbols), t32, drift)
    return await loop_run(rig, plan, lengths, p_rx, s) == plan.words
  return trial


# ---- Receive lane rules applied to programmed edge times (loopback.py derivation) -----------------

def edge_times(levels, lengths):
  """(time, level) of every change of pin A when symbol j starts at the sum of the first j slots; idle level 0.
  The first entry is a virtual edge at the first symbol: the receive lane is enabled just before it (the first
  strobe falls in symbol 0) so its phase starts there when the first level equals idle (CAN)."""
  edges, t, prev = [(0, 0)], 0, 0
  for lv, length in zip(levels, lengths):
    if lv != prev:
      edges.append((t, lv))
      prev = lv
    t += length
  return edges, t


def lane_strobes(edges, end, p, s):
  """Levels read by a hard-resync lane (R21, R22): an edge is taken when at least p + 1 clocks follow the last
  taken one, strobes follow at anchor + s + j * p, and a strobe in the clock of the next taken edge reads the
  new level."""
  anchors = []
  for t, _ in edges:
    if not anchors or t - anchors[-1] >= p + 1:
      anchors.append(t)

  def level_at(t):
    lv = 0
    for e, l in edges:
      if e > t:
        break
      lv = l
    return lv

  out = []
  for i, a in enumerate(anchors):
    stop = anchors[i + 1] if i + 1 < len(anchors) else end
    t = a + s
    while t <= stop:
      out.append(level_at(t))
      t += p
  return out


def exact_times(n, t32, drift):
  """Symbol start times of the ideal ramp (no dither rounding), in clocks, as fractions."""
  from fractions import Fraction
  out, cum = [], 0
  for j in range(n):
    out.append(Fraction(cum, 64))
    cum += 2 * t32 + drift * (2 * j - (n - 1))
  return out, Fraction(cum, 64)


def predict_loopback_exact(plan, t32, drift, p_rx, s=None):
  s = p_rx // 2 if s is None else s
  starts, end = exact_times(len(plan.levels), t32, drift)
  edges, prev = [(0, 0)], 0
  for lv, t in zip(plan.levels, starts):
    if lv != prev:
      edges.append((t, lv))
      prev = lv
  n = len(plan.levels) - (3 if plan.name == "usb_nrzi" else 0)
  return lane_strobes(edges, end, p_rx, s)[:n] == plan.levels[:n]


def predict_loopback(plan, lengths, p_rx, s=None):
  """True when the rules say lane 1 reads every data symbol correctly."""
  s = p_rx // 2 if s is None else s
  edges, end = edge_times(plan.levels, lengths)
  n = len(plan.levels) - (3 if plan.name == "usb_nrzi" else 0)
  return lane_strobes(edges, end, p_rx, s)[:n] == plan.levels[:n]


# ---- Device-side decoder for the USB low-speed packet ---------------------------------------------

def edge_decode(runs, pn=40, s=None):
  """Receiver that resynchronizes on every line-state change. After an edge it samples S = pn / 2 clocks later
  and every pn clocks, and a sample in the clock of the next edge belongs to the new run, so a run of d clocks
  holds ceil((d - S) / pn) bits (none when d <= S). SE0 ends the packet; runs[0] is the idle level before the
  first symbol. Returns (bytes, leftover bits), or None on a stuff-rule violation or a missing SE0."""
  s = pn // 2 if s is None else s
  bits, seen_se0 = [], False
  for state, _, d in runs[1:]:
    if state == u.SE0:
      seen_se0 = True
      break
    n = -(-(d - s) // pn) if d > s else 0
    if n:
      bits += [0] + [1] * (n - 1)
  if not seen_se0:
    return None
  out, ones = [], 0
  for b in bits:
    if ones == 6:
      if b:
        return None
      ones = 0
      continue
    ones = ones + 1 if b else 0
    out.append(b)
  data = [sum(out[8 * n + m] << m for m in range(8)) for n in range(len(out) // 8)]
  return data, len(out) % 8


async def tx_only(rig, plan, lengths, p_tx=30, p_rx=40):
  """Transmit without the receive lane; returns the pad runs for the device-side decoder."""
  sel1, sel2, k = plan.tx_cfg
  await rig.owner(7, 0, 0)
  await rig.owner(8, 0, 1)
  await pr.lane_setup(rig, 0, plan.tx_table, plan.code.outmap, p=p_tx, sel1=sel1, sel2=sel2, k=k, lsr_t=32,
                      attach=True)
  await rig.engine_cfg(0, 1)
  await rig.load(0, firmware(plan, lengths, p_tx, p_rx))
  for w in plan.words[:rig.fifo_depth]:
    await rig.tx_put(0, w)
  await rig.start(0)
  await rig.run_until(lambda: any(o for _, _, o in rig.trace) and rig.uio_oe == 0, sum(lengths) + 600)
  return u.runs_of(rig.trace)


def packet_ok(got):
  return got is not None and got == (u.packet_bytes(u.PAYLOAD), 0)


def decoder_trial(plan, pn=40):
  async def trial(rig, t32, drift=0):
    lengths = slot_lengths(len(plan.symbols), t32, drift)
    return packet_ok(edge_decode(await tx_only(rig, plan, lengths), pn))
  return trial


def predict_decoder(plan, lengths, pn=40):
  """The same decode applied to the programmed run lengths."""
  runs = []
  for sym, length in zip(plan.symbols, lengths):
    if runs and runs[-1][0] == sym:
      runs[-1][2] += length
    else:
      runs.append([sym, 0, length])
  return packet_ok(edge_decode([[u.J, 0, 0]] + runs, pn))


# ---- Boundaries and closed forms ---------------------------------------------------------------------

async def boundaries(rig, trial, centre, span, drift=0):
  """(last passing, first failing) on each side of `centre` (t32 units, passes), searched within span."""
  from margin import driver
  hi = await driver.bisect(rig, trial, centre, centre + span, drift)
  lo = await driver.bisect(rig, trial, centre, centre - span, drift)
  return lo, hi


def level_runs(levels):
  runs = []
  for i, lv in enumerate(levels):
    if runs and runs[-1][0] == lv:
      runs[-1][2] += 1
    else:
      runs.append([lv, i, 1])
  return runs


def drift_closed_form(plan, p_rx, n_run, gap, s=None):
  """Smallest drift (1/32 clock per bit, real number) at which the constant-rate limit is reached locally:
  slow side, a longest run (n_run symbols) whose mean period reaches P + S / N, with the period at symbol j equal to
  P + d * (j - (n - 1) / 2) / 32; fast side, a one-symbol run followed by a longest run (a span of `gap`
  symbols) whose mean period falls to P - (P - S) / G. Returns {(sign, side): d}."""
  from fractions import Fraction as F
  s = p_rx // 2 if s is None else s
  n = len(plan.levels)
  nd = n - (3 if plan.name == "usb_nrzi" else 0)
  runs = level_runs(plan.levels[:nd])
  c0 = F(n - 1, 2)
  out = {}
  for r in runs:
    if r[2] != n_run:
      continue
    x = F(2 * r[1] + r[2] - 1, 2) - c0
    if x == 0:
      continue
    key = (1 if x > 0 else -1, "slow")
    d = 32 * F(s, n_run) / abs(x)
    out[key] = min(out.get(key, d), d)
  for a, b in zip(runs, runs[1:]):
    if a[2] == 1 and b[2] == n_run:
      x = F(2 * a[1] + gap - 1, 2) - c0
      if x == 0:
        continue
      key = (1 if x < 0 else -1, "fast")
      d = 32 * F(p_rx - s, gap) / abs(x)
      out[key] = min(out.get(key, d), d)
  return out
