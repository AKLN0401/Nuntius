"""Incremental quadrature encoder (A, B, index Z) as firmware: a decoder and a move generator.

Same structure as protocols.py: firmware, external device models, scenarios. Each scenario is
`async def name(rig)` and returns a dict of observables; the RTL test requires the same dict from the
ISS. The encoder model and the reference decoder are written from the quadrature definition, not from
the firmware. Observables never contain absolute times.

Quadrature definition: A and B are square waves 90 degrees apart. Moving forward, A leads B: the (A, B)
sequence is 00, 10, 11, 01, 00. Each of the four states is one count (x4 counting); a step to a
neighbouring state is valid; a change of both A and B between two samples is illegal. The index Z is
modelled as gated, high exactly while A = B = 1.

Decoder split. The lane (engine 0, RX, line-code table of quad_table) classifies each sample: it tracks
the previous (A, B), shifts one direction bit into the LSR for a valid step, counts an illegal step in
the lane counter, and sets the event flag for a valid step that finds the LSR still full. The LSR is a
one-word mailbox: the engine empties it only after it has read Z, so a step that arrives earlier is
flagged instead of being miscounted. The engine adds the direction bit to the position (Y), counts
direction changes (OSR) and index pulses (T), and on each Z rising edge pushes the position to the RX
FIFO and resets it. A table cannot do the counting: the lane counter only increments and saturates at
255, so the engine keeps the signed position.
"""

import lct
from protocols import Prog, lane_setup

GRAY = [(0, 0), (1, 0), (1, 1), (0, 1)]  # (A, B) in forward order
FORWARD = {0: 1, 1: 3, 3: 2, 2: 0}  # v = A | B << 1 to the next forward v
SHIFTCFG_QUAD = 1 << 13  # ISR shifts left: IN pins, 2 yields the two pin bits unshifted
PIN_A, PIN_B, PIN_Z = 0, 1, 2  # logical inputs of engine 0, from ui_in[3], ui_in[4], ui_in[5]
ENGINE_Y, ENGINE_T, ENGINE_OSR = 0x4024, 0x4028, 0x402C
LANE_COUNTER, LANE_FLAGS = 0x5024, 0x5028
MASK32 = 0xFFFFFFFF


def s32(v):
  return v - (1 << 32) if v & 0x80000000 else v


# ---- Decoder firmware ------------------------------------------------------------------------------

def quad_table():
  """State = previous (A, B) as v = A | B << 1. Index {state, sel2 = LSR empty, sel1 = B, sel0 = A}. A valid step
  shifts 1 (forward) or 0 (backward) into the LSR; if the LSR is full it only sets the event flag. A step of two
  states counts in the lane counter. Output symbols are unused in RX apart from bit 0 of the symbol."""
  t = [0] * 128
  for s in range(4):
    for empty in (0, 1):
      for b in (0, 1):
        for a in (0, 1):
          v = a | (b << 1)
          j = lct.index(s, empty, b, a)
          if v == s:
            t[j] = lct.entry(s, 0, 0)
          elif v == (s ^ 3):
            t[j] = lct.entry(v, 0, 0, lct.CNT_INC)
          elif not empty:
            t[j] = lct.entry(v, 0, 0, lct.CNT_HOLD, 1)
          else:
            t[j] = lct.entry(v, int(FORWARD[s] == v), 1)
  return t


class Labels:
  def __init__(self):
    self.n = 0

  def new(self, prefix):
    self.n += 1
    return "%s%d" % (prefix, self.n)


def clear_mailbox(p):
  p.mov("lsr", "none", "isr")  # ISR is always 0 between instructions that use it


def count_direction_change(p):
  p.mov("x", "none", "osr")
  p.add("x", 1)
  p.mov("osr", "none", "x")


def count_index(p):
  p.mov("isr", "none", "y")
  p.push(block=False)  # a full FIFO drops the word and sets rx_overflow
  p.set("y", 0)
  p.mov("x", "none", "t")
  p.add("x", 1)
  p.mov("t", "none", "x")


def read_z_and_clear(p, labels, d, z, after=None):
  """After the position is updated: read Z, empty the mailbox, then do the bookkeeping. d is the direction of
  this count (loop to continue in), z the Z level seen at the previous count."""
  rise_or_hold = labels.new("zh")
  p.jmp("pin", rise_or_hold, pin=PIN_Z)
  clear_mailbox(p)
  if after:
    after(p)
  p.jmp("always", "L%s0" % d)
  p.label(rise_or_hold)
  clear_mailbox(p)
  if after:
    after(p)
  if z == 0:
    count_index(p)
  p.jmp("always", "L%s1" % d)


def quad_rx_prog():
  """Decoder on engine 0 and lane 0. Loops L<d><z>: d is the direction of the previous count (F, B, or U before the
  first), z whether Z was high at the previous count. A change of d is counted as a direction change."""
  p = Prog()
  labels = Labels()
  p.set("y", 0)
  p.set("t", 0)
  p.set("x", 0)
  p.mov("osr", "none", "x")
  p.mov("isr", "none", "x")
  p.in_("pins", 2)
  p.mov("lstate", "none", "isr")
  p.set("x", 0)
  p.mov("isr", "none", "x")
  p.lane("rx")
  for d, z in (("U", 0), ("F", 0), ("F", 1), ("B", 0), ("B", 1)):
    back = labels.new("bk")
    p.label("L%s%d" % (d, z)).wait(0, "lane", 1)
    p.mov("x", "none", "lsr")
    p.jmp("!x", back)
    turn = count_direction_change if d == "B" else None
    p.add("y", 1)
    read_z_and_clear(p, labels, "F", z, turn)
    p.label(back)
    turn = count_direction_change if d == "F" else None
    p.add("y", -1)
    read_z_and_clear(p, labels, "B", z, turn)
  return p.words()


# ---- Generator firmware ----------------------------------------------------------------------------

GEN_PINS = [0b000, 0b001, 0b111, 0b010]  # A in bit 0, B in bit 1, Z in bit 2, by forward state index


def quad_gen_prog(period=4):
  """Engine 1. TX FIFO words: N, then M (each at least 1). Drives logical 0, 1, 2 (A, B, Z) through N forward
  counts, then M backward counts, one count every `period` ticks (2 to 33); the count after the reversal comes
  2 ticks later. Every state is an instruction pair (SET pins, JMP x--), so the state index is the program counter."""
  p = Prog()
  p.set("pins", GEN_PINS[0])
  p.pull()
  p.out("x", 32)
  p.pull()
  p.out("y", 32)
  p.add("x", -1)
  p.add("y", -1)
  p.jmp("always", "f1")
  for k in range(4):
    p.label("f%d" % k).set("pins", GEN_PINS[k], delay=period - 2)
    p.jmp("x--", "f%d" % ((k + 1) % 4))
    p.mov("x", "none", "y")
    p.jmp("always", "r%d" % ((k - 1) % 4))
  for k in range(4):
    p.label("r%d" % k).set("pins", GEN_PINS[k], delay=period - 2)
    p.jmp("x--", "r%d" % ((k - 1) % 4))
    p.jmp("always", "end")
  p.label("end").jmp("always", "end")
  return p.words()


# ---- Encoder model and reference decoder ------------------------------------------------------------

def quad_state(i):
  a, b = GRAY[i % 4]
  return (a, b, int(a == 1 and b == 1))


def encoder_levels(moves, tau, lead=40, glitches=()):
  """Per-clock (A, B, Z) of an encoder that holds each state for tau clocks (or the move's own third element).
  moves: ("f", n), ("b", n), or ("x", n) for n jumps of two states (both A and B change at once). glitches:
  (start clock, width, "A" or "B") inversions of a line, for contact bounce. Returns (levels, ideal) where
  ideal is the glitch-free sequence of states."""
  idx = 0
  ideal = [quad_state(0)]
  levels = [quad_state(0)] * lead
  for mv in moves:
    hold = mv[2] if len(mv) > 2 else tau
    for _ in range(mv[1]):
      idx = (idx + {"f": 1, "b": -1, "x": 2}[mv[0]]) % 4
      ideal.append(quad_state(idx))
      levels += [quad_state(idx)] * hold
  for start, width, line in glitches:
    for k in range(start, start + width):
      a, b, z = levels[k]
      levels[k] = (1 - a, b, z) if line == "A" else (a, 1 - b, z)
  return levels, ideal


def quad_reference(states):
  """Decode a sequence of (A, B, Z) states, one per change, from the definition. Position resets at each
  rising edge of Z after the position is latched."""
  pos = dirchg = errors = 0
  last = None
  latched = []
  prev = states[0]
  for cur in states[1:]:
    d = (GRAY.index(cur[:2]) - GRAY.index(prev[:2])) % 4
    if d == 2:
      errors += 1
    elif d:
      step = 1 if d == 1 else -1
      pos += step
      if last is not None and step != last:
        dirchg += 1
      last = step
    if cur[2] and not prev[2]:
      latched.append(pos)
      pos = 0
    prev = cur
  return {"pos": pos, "dirchg": dirchg, "index": len(latched), "latched": latched, "illegal": errors}


class QuadEncoder:
  """Drives per-clock levels onto ui_in[3], ui_in[4], ui_in[5]; the first level is applied at once."""

  def __init__(self, rig, levels, bits=(3, 4, 5)):
    self.levels, self.bits, self.t0 = levels, bits, None
    self.set(rig, levels[0])
    rig.devices.append(self)

  def set(self, rig, level):
    for bit, v in zip(self.bits, level):
      rig.drive_ui(bit, v)

  def begin(self, rig):
    self.t0 = rig.t

  def step(self, rig):
    if self.t0 is not None:
      self.set(rig, self.levels[min(rig.t - self.t0, len(self.levels) - 1)])


class QuadMonitor:
  """Records the changes of three output pads as (time, (A, B, Z))."""

  def __init__(self, rig, pads=(0, 1, 2)):
    self.pads, self.prev, self.changes = pads, (0, 0, 0), []
    rig.devices.append(self)

  def step(self, rig):
    cur = tuple(rig.pad_out(p) for p in self.pads)
    if cur != self.prev:
      self.changes.append((rig.t, cur))
      self.prev = cur


class PadWire:
  """Connects output pads to the protocol inputs ui_in[3..5], as a cable would."""

  def __init__(self, rig, pads=(0, 1, 2), bits=(3, 4, 5)):
    self.pads, self.bits = pads, bits
    rig.devices.append(self)

  def step(self, rig):
    for pad, bit in zip(self.pads, self.bits):
      rig.drive_ui(bit, rig.pad_out(pad))


# ---- Scenarios -------------------------------------------------------------------------------------

MOVES_REVERSAL = [("f", 7), ("b", 3), ("f", 6), ("b", 10)]
MOVES_INDEX = [("f", 9), ("b", 11)]
# Illegal steps neither start nor end in state 11: the index is detected on a valid step into it.
MOVES_ILLEGAL = [("f", 5), ("x", 1), ("f", 2), ("x", 1), ("f", 3), ("x", 1), ("b", 4)]
# Reversal at every count around the index: the slowest path of the firmware, sustained.
MOVES_OSCILLATE = [("f", 1)] + [("f", 1), ("b", 1)] * 40
TAU_EXACT = 13  # clocks per count: every sequence is decoded exactly at this spacing and above
TAU_RUN = 10  # the same for a constant direction (the index every fourth count)

async def setup_decoder(rig, p):
  await rig.insel(0, PIN_A, 0)
  await rig.insel(0, PIN_B, 1)
  await rig.insel(0, PIN_Z, 2)
  await lane_setup(rig, 0, quad_table(), [(0, 0)] * 4, p=p, sel1=lct.SEL_PIN_B, sel2=lct.SEL_LSR_EMPTY,
                   pin_a=PIN_A, pin_b=PIN_B)
  await rig.engine_cfg(0, 1, SHIFTCFG_QUAD)
  await rig.load(0, quad_rx_prog())


async def run_decoder(rig, duration):
  """Run for duration clocks, halt, and read the report. Nothing consumes the RX FIFO during the run, so
  latched positions beyond the FIFO depth are dropped and set rx_overflow (bit 6 of ERR), the same on every
  backend."""
  await rig.cycle(duration)
  await rig.halt(0)
  words = await rig.rx_drain(0)
  flags = (await rig.read(LANE_FLAGS))[0]
  return {
    "pos": s32((await rig.read(ENGINE_Y))[0]),
    "dirchg": (await rig.read(ENGINE_OSR))[0],
    "index": (await rig.read(ENGINE_T))[0],
    "latched": [s32(w) for w in words],
    "illegal": (await rig.read(LANE_COUNTER))[0],
    "overrun": flags & 1,
    "err": await rig.err(),
  }


def report_matches(rig, got, want):
  """Whether the report equals the reference (latched positions up to the FIFO depth) with no error flagged
  other than the expected FIFO overflow."""
  depth = rig.fifo_depth
  expected_err = 0x40 if want["index"] > depth else 0
  keep = ("pos", "dirchg", "index", "illegal")
  return (all(got[k] == want[k] for k in keep) and got["latched"] == want["latched"][:depth]
          and got["err"] == expected_err and got["overrun"] == 0)


def report_flagged(rig, got, want):
  expected_err = 0x40 if want["index"] > rig.fifo_depth else 0
  return bool(got["overrun"] or got["err"] != expected_err or got["illegal"] != want["illegal"])


async def scn_decode(rig, moves, tau=16, p=1, glitches=(), check=True, skew=0):
  """The chip as decoder of an encoder model driving the moves, starting `skew` clocks later than the usual 100 after the
  engine runs (this moves the sampling phase against the encoder). With check, the report must equal the reference
  decoder's on the ideal state sequence and no error may be flagged."""
  await setup_decoder(rig, p)
  levels, ideal = encoder_levels(moves, tau, glitches=glitches)
  enc = QuadEncoder(rig, levels)
  await rig.start(0)
  await rig.cycle(100 + skew)
  enc.begin(rig)
  got = await run_decoder(rig, len(levels) + 300)
  want = quad_reference(ideal)
  if check:
    assert report_matches(rig, got, want), (got, want)
  return {"report": got, "reference": want}


async def scn_generate(rig, n, m, period=4, div=1, decode=False, p=1, check_decode=True):
  """Engine 1 emits n forward counts then m backward counts on uo_out[0..2] (A, B, Z), one count every period
  ticks at DIV div. Checked from the pads: every step is valid, all forward steps come before all backward ones,
  Z is high exactly in state 11, and each gap between changes is the commanded one (the reversal gap is 2 ticks
  longer). With decode, engine 0 decodes the pads as a cable would carry them and the report must match the reference
  on the observed states unless check_decode is off."""
  mon = QuadMonitor(rig)
  for pad in range(3):
    await rig.owner(pad, 1, pad)
  if decode:
    PadWire(rig)
    await setup_decoder(rig, p)
    await rig.start(0)
  await rig.engine_cfg(1, div)
  await rig.load(1, quad_gen_prog(period))
  await rig.tx_put(1, n)
  await rig.tx_put(1, m)
  await rig.start(1)
  await rig.run_until(lambda: len(mon.changes) == n + m, (n + m + 4) * period * div + 200)
  await rig.cycle(300)
  states = [(0, 0, 0)] + [c for _, c in mon.changes]
  assert all(z == (a & b) for a, b, z in states), states
  steps = [(GRAY.index(c[:2]) - GRAY.index(q[:2])) % 4 for q, c in zip(states, states[1:])]
  assert steps == [1] * n + [3] * m, steps
  times = [t for t, _ in mon.changes]
  gaps = [b - a for a, b in zip(times, times[1:])]
  want = [period * div] * (n - 1) + ([(period + 2) * div] if m else []) + [period * div] * (m - 1)
  assert gaps == want, (gaps, want)
  out = {"changes": len(mon.changes), "final": states[-1], "gap": period * div}
  if decode:
    out["decoded"] = await run_decoder(rig, 100)
    if check_decode:
      assert report_matches(rig, out["decoded"], quad_reference(states)), (out["decoded"], states)
  return out


async def scn_rate(rig, tau, moves=MOVES_OSCILLATE):
  """Decode the moves at tau clocks per count and report whether the result is exact and whether any error
  was flagged (event flag, lane counter, or an error register bit)."""
  r = await scn_decode(rig, moves, tau=tau, check=False)
  got, want = r["report"], r["reference"]
  exact = report_matches(rig, got, want)
  return {"exact": exact, "flagged": report_flagged(rig, got, want), "report": got if exact else None}


async def scn_glitch(rig, widths=(1, 3, 7), p=8, skew=0):
  """Contact bounce: one inversion of A or B, shorter than the sample period p, in the middle of each of a
  series of stable intervals, for every width and every start phase modulo p. A glitch that covers a sample
  instant appears as a step and its reversal (two direction changes) and cancels in the position; one that
  does not is invisible. The glitches sit at least three sample periods after a real count: a step, its
  reversal, and a real count at one sample period each would exceed what the engine can service. Sampling at period p covers an instant with exactly `width` of the p start phases,
  so the direction changes exceed the reference by 2 * sum(widths) whatever the sampling phase."""
  lead, hold = 40, 96
  cases = [(w, rho) for w in widths for rho in range(p)]
  base = lead + 3 * 17
  glitches = []
  for i, (w, rho) in enumerate(cases, 1):
    start = base + i * hold + 30
    start += (rho - (start - lead)) % p
    glitches.append((start, w, "AB"[i % 2]))
  moves = [("f", 3, 17), ("f", len(cases) + 2, hold)]
  r = await scn_decode(rig, moves, p=p, glitches=glitches, check=False, skew=skew)
  got, want = r["report"], r["reference"]
  assert got["overrun"] == 0 and got["illegal"] == 0 and got["err"] == (0x40 if want["index"] > rig.fifo_depth else 0), got
  assert got["pos"] == want["pos"] and got["latched"] == want["latched"][:rig.fifo_depth], (got, want)
  assert got["dirchg"] == want["dirchg"] + 2 * sum(widths), (got, want)
  return r
