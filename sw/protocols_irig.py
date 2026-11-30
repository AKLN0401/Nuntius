"""IRIG-B time code (IRIG Standard 200, unmodulated DC level shift, form B00x) as firmware: the chip as a time code
generator (transmit) and as a reader (receive).

Same structure as protocols_sbus.py: firmware, external models, scenarios. Each scenario is `async def name(rig)`
and returns a dict of observables; the RTL test requires the same dict from the ISS. The frame oracle, the frame
decoder and the line decoder are written from the description below, never from the firmware.

Source of the description: from memory of IRIG Standard 200 (the 2004 revision for the year field) and common
summaries, not checked against the standard document. Anything marked "recalled" is the part most likely to differ:
  line      level shift, 100 pulses per second, one pulse (high) at the start of every 10 ms position; pulse width
            2 ms = binary 0, 5 ms = binary 1, 8 ms = position marker
  frame     100 positions per second (index 0 to 99); the frame reference marker Pr is at index 0 and is preceded by
            the position identifier P0 at index 99, so a frame starts at the second of two consecutive markers.
            P1 to P9 are the markers at indexes 9, 19, ..., 89
  time      BCD, least significant bit first, weights 1 2 4 8 then 10 20 40 80: seconds units 1-4, index mark 5,
            seconds tens 6-8; minutes units 10-13, 14, tens 15-17; hours units 20-23, 24, tens 25-26; day of year
            units 30-33, 34, tens 35-38, hundreds 40-41. Index marks (5, 14, 24, 34, 54) and unused positions are 0
  year      two BCD digits in control-function positions: units 50-53, index 54, tens 55-58 (IRIG 200-04; recalled)
  control   positions 59-78 other than the markers are 0, so this is B00x without further control functions
  SBS       straight binary seconds of the day, 17 bits, least significant bit first, positions 80-88 and 90-97
            (recalled; position 98 is 0). Present in B000 and B003; the reader checks it against the time
Not covered: the IEEE 1344 parity and control bits, a leap-second flag, modulated codes (B12x), time quality.

Time scaling: the line runs 100 times faster than the standard: 10 000 positions per second, a position of 6000
clocks (100 us), pulses of 1200, 3000 and 4800 clocks, so a frame takes 10 ms of chip time instead of 1 s.

Choices that are this design's: the reader classifies a pulse by its width against 3.5, 6.5 and 9 ms (in scaled time);
a pulse longer than 9 ms is reported as width code 3 and the frame as `width_error`.
"""

from protocols import Prog
from protocols_serial import EdgeLog, Proc

DIV = 75
U = 8  # ticks per (unscaled) millisecond, 600 clocks
POS = 10 * U  # ticks per position
POS_CLOCKS = POS * DIV
WIDTH = (2 * U, 5 * U, 8 * U)  # ticks for symbol 0, 1, marker (2)
MARK = 2
FRAME_POS = 100
SYMS_PER_WORD = 10
MARKERS = [0] + [10 * k + 9 for k in range(10)]
INDEX_MARKS = (5, 14, 24, 34, 54)

SHIFTCFG_TX = 0x40 | 20  # OSR shifts right, autopull after 20 bits (10 symbols of 2 bits)
SHIFTCFG_RX = (20 << 8) | (1 << 13) | (1 << 14)  # ISR shifts left, autopush after 20 bits


# ---- Oracles from the description --------------------------------------------------------------------

def put_bcd(frame, pos, nbits, value):
  assert value < (1 << nbits)
  for k in range(nbits):
    frame[pos + k] = (value >> k) & 1


def irig_pack(year, day, h, m, s):
  """The 100 symbols (0, 1, 2 = marker) of one frame."""
  assert 0 <= year <= 99 and 1 <= day <= 366 and h < 24 and m < 60 and s < 60
  f = [0] * FRAME_POS
  for i in MARKERS:
    f[i] = MARK
  for pos, nbits, value in ((1, 4, s % 10), (6, 3, s // 10), (10, 4, m % 10), (15, 3, m // 10),
                            (20, 4, h % 10), (25, 2, h // 10), (30, 4, day % 10), (35, 4, day // 10 % 10),
                            (40, 2, day // 100), (50, 4, year % 10), (55, 4, year // 10)):
    put_bcd(f, pos, nbits, value)
  sbs = h * 3600 + m * 60 + s
  put_bcd(f, 80, 9, sbs & 0x1FF)
  put_bcd(f, 90, 8, sbs >> 9)
  return f


def value_at(sym, pos, nbits):
  return sum(sym[pos + k] << k for k in range(nbits))


def irig_decode(sym):
  """Verdict on one frame of 100 symbols (the frame reference marker first)."""
  if len(sym) != FRAME_POS:
    return {"status": "length_error", "length": len(sym)}
  if 3 in sym:
    return {"status": "width_error"}
  if [i for i in range(FRAME_POS) if sym[i] == MARK] != sorted(MARKERS):
    return {"status": "marker_error"}
  if any(sym[i] for i in INDEX_MARKS):
    return {"status": "index_error"}
  fields = [(1, 4), (6, 3), (10, 4), (15, 3), (20, 4), (25, 2), (30, 4), (35, 4), (40, 2), (50, 4), (55, 4)]
  v = [value_at(sym, pos, n) for pos, n in fields]
  if any(v[i] > 9 for i in (0, 2, 4, 6, 7, 9, 10)):
    return {"status": "bcd_error"}
  s, m, h = v[0] + 10 * v[1], v[2] + 10 * v[3], v[4] + 10 * v[5]
  day, year = v[6] + 10 * v[7] + 100 * v[8], v[9] + 10 * v[10]
  if s > 59 or m > 59 or h > 23 or not 1 <= day <= 366:
    return {"status": "range_error"}
  if value_at(sym, 80, 9) + (value_at(sym, 90, 8) << 9) != h * 3600 + m * 60 + s:
    return {"status": "sbs_error"}
  return {"status": "ok", "year": year, "day": day, "time": (h, m, s)}


def scan_frames(sym):
  """Frames of 100 symbols starting at the second of two consecutive markers; only complete frames are returned."""
  out, i = [], 1
  while i + FRAME_POS <= len(sym):
    if sym[i] == MARK and sym[i - 1] == MARK:
      out.append(sym[i:i + FRAME_POS])
      i += FRAME_POS
    else:
      i += 1
  return out


def irig_next(t):
  """(year, day, h, m, s) one second later; the year does not roll over in the tests."""
  year, day, h, m, s = t
  s += 1
  if s == 60:
    s, m = 0, m + 1
  if m == 60:
    m, h = 0, h + 1
  if h == 24:
    h, day = 0, day + 1
  return year, day, h, m, s


def irig_run(t, n):
  out = []
  for _ in range(n):
    out.append(irig_pack(*t))
    t = irig_next(t)
  return out


START = (26, 331, 23, 59, 58)  # 2026, day 331, 23:59:58
FRAMES = irig_run(START, 2)


def stream(frames):
  """Symbols of the frames back to back, preceded by the P0 marker of the frame before."""
  return [MARK] + [s for f in frames for s in f]


# ---- Transmit: firmware ------------------------------------------------------------------------------
# Engine 0 at DIV 75 (80 ticks per position, 8 ticks per unscaled millisecond). Logical pin 0 is pad 0 (uo_out[0], idle
# low). The host pushes the symbols two bits each, ten per word (symbol 0, 1 or 2), the OSR autopulls every 20 bits. A
# pulse is high for 16 + 24 x ticks, then low for the rest of the position. Y starts at 2: each pass of the high loop
# takes one off X and Y, so the low loop runs 2 - X passes and the position length does not depend on the symbol.

def irig_tx_prog():
  p = Prog()
  p.set("pins", 0)
  p.label("sym").out("x", 2)
  p.set("y", 2)
  p.set("pins", 1, delay=2 * U - 2)
  p.label("hi").jmp("!x", "lo")
  p.add("y", -1)
  p.add("x", -1, delay=3 * U - 4)
  p.jmp("always", "hi")
  p.label("lo").set("pins", 0, delay=2 * U - 4)
  p.label("lo_loop").jmp("!y", "sym")
  p.add("y", -1, delay=3 * U - 3)
  p.jmp("always", "lo_loop")
  return p.words()


# ---- Receive: firmware -------------------------------------------------------------------------------
# Engine 0 at DIV 75, logical input 0 = ui_in[3] (pulse high). After each rising edge the pulse width is classified
# with the timeout: under 3.5 ms is 0, under 6.5 ms is 1, under 9 ms is a marker (2), longer is 3. The symbol is shifted
# into the ISR, which autopushes ten symbols (20 bits) as one word, first symbol in bits 19:18.

def irig_rx_prog(t1=26, t2=22, t3=16):
  p = Prog()
  p.label("rise").wait(1, "pin", 0)
  p.set("t", t1)
  p.wait(0, "pin", 0, tmo=True)
  p.jmp("to", "s1")
  p.set("x", 0)
  p.jmp("always", "put")
  p.label("s1").set("t", t2)
  p.wait(0, "pin", 0, tmo=True)
  p.jmp("to", "s2")
  p.set("x", 1)
  p.jmp("always", "put")
  p.label("s2").set("t", t3)
  p.wait(0, "pin", 0, tmo=True)
  p.jmp("to", "bad")
  p.set("x", 2)
  p.jmp("always", "put")
  p.label("bad").set("x", 3)
  p.wait(0, "pin", 0)
  p.label("put").in_("x", 2)
  p.jmp("always", "rise")
  return p.words()


# ---- Line models -------------------------------------------------------------------------------------

BAD_WIDTH = 19 * U // 2  # ticks: 9.5 ms, over the 9 ms limit; a symbol code of 3 in a source frame


class IrigSource:
  """A time code source on ui_in[3]: one pulse per symbol (code 3 is the over-wide pulse), then idle low."""

  def __init__(self, rig, sym, lead=5 * POS_CLOCKS):
    self.sym, self.lead = sym, lead
    rig.drive_ui(3, 0)
    Proc(rig, self.run(rig))

  def run(self, rig):
    yield self.lead
    for s in self.sym:
      w = (WIDTH + (BAD_WIDTH,))[s] * DIV
      rig.drive_ui(3, 1)
      yield w
      rig.drive_ui(3, 0)
      yield POS_CLOCKS - w


def decode_line(edges):
  """Symbols and rise-to-rise periods from the edge list [(time, level)]: pulse width against 3.5, 6.5, 9 ms."""
  rises = [t for t, lv in edges if lv == 1]
  falls = [t for t, lv in edges if lv == 0]
  sym = []
  for r, f in zip(rises, falls):
    w = (f - r) / (U * DIV)
    sym.append(0 if w < 3.5 else 1 if w < 6.5 else 2 if w < 9 else 3)
  return sym, [b - a for a, b in zip(rises, rises[1:])], [f - r for r, f in zip(rises, falls)]


# ---- Transmit scenario -------------------------------------------------------------------------------

async def scn_irig_tx(rig, frames=FRAMES):
  """The chip as a generator: send the given frames (lists of 100 symbols) and decode them from pad 0 with a model
  written from the description. Returns the decoded frames and the measured pulse widths and period in clocks."""
  edges = EdgeLog(rig, lambda r: r.pad_out(0))
  await rig.owner(0, 0, 0)
  await rig.engine_cfg(0, DIV, SHIFTCFG_TX)
  await rig.load(0, irig_tx_prog())
  await rig.start(0)
  syms = [s for f in frames for s in f]
  pending = [sum(syms[i + k] << (2 * k) for k in range(SYMS_PER_WORD)) for i in range(0, len(syms), SYMS_PER_WORD)]
  for _ in range(len(pending) * 40 + 400):
    if not pending:
      break
    if (await rig.levels())["tx0"] < rig.fifo_depth:
      await rig.tx_put(0, pending.pop(0))
      continue
    await rig.cycle(POS_CLOCKS * 2)
  await rig.cycle(7 * SYMS_PER_WORD * POS_CLOCKS)  # the FIFO and OSR still hold up to five words
  got, periods, widths = decode_line(edges.edges)
  assert got == syms, (got, syms)
  assert await rig.err() == 0
  return {"frames": [irig_decode(f) for f in scan_frames([MARK] + got)], "period": sorted(set(periods)),
          "widths": sorted(set(widths)), "symbols": len(got)}


# ---- Receive scenario --------------------------------------------------------------------------------

async def scn_irig_rx(rig, frames=FRAMES):
  """The chip as a reader: the source model sends the frames (preceded by one P0 marker), the chip's words are
  turned into symbols, and the frames found by the two-marker rule are decoded. The frames the model finds in
  the symbols sent must equal the frames the chip delivered."""
  sym = stream(frames) + [0] * (2 * SYMS_PER_WORD)  # the zeros complete the last word
  want = scan_frames(sym)
  await rig.insel(0, 0, 0)
  await rig.engine_cfg(0, DIV, SHIFTCFG_RX)
  await rig.load(0, irig_rx_prog())
  await rig.start(0)
  IrigSource(rig, sym)
  words = []
  for _ in range(len(sym) * POS_CLOCKS // (POS_CLOCKS * 2) + 400):
    words += await rig.rx_drain(0)
    if len(words) * SYMS_PER_WORD >= len(sym) - SYMS_PER_WORD:
      break
    await rig.cycle(POS_CLOCKS * 2)
  got_sym = [(w >> (18 - 2 * k)) & 3 for w in words for k in range(SYMS_PER_WORD)]
  got = scan_frames(got_sym)
  assert got == want, (got, want)
  assert await rig.err() == 0
  return {"frames": [irig_decode(f) for f in got], "words": len(words)}
