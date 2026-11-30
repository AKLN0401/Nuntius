"""Pulse-coded and line-coded protocols as firmware: S/PDIF, NEC infrared, DShot600, SENT, DALI, Wiegand,
I2S, and differential Manchester. Firmware, line-code tables, device models, independent decoders, and
scenarios are shared by the ISS tests (test_protocols_pulse.py) and the RTL cocotb tests
(test/test_protocols_pulse.py). Conventions follow protocols_lane.py: each scenario is `async def
name(rig)`, checks the pads with models written from the cited standard, and returns a dict of observables
that the RTL run must reproduce exactly.
"""

import isa
import lct
from lct import CNT_CLEAR, CNT_HOLD, CNT_INC, CNT_ONE, SEL_HIT, SEL_LSR_EMPTY, Code, Side, build
from protocols import EDGE_EITHER, LANE_OUTMAP, SYNC_HARD, Prog, lane_setup

LSR_EMPTY = isa.LANE_FLAGS["lsr_empty"]
CNT_HIT = isa.LANE_FLAGS["cnt_hit"]
EVENT = isa.LANE_FLAGS["event"]
CLOCKS_PER_US = 60  # clk is 60 MHz (spec.md)


def nops(p, ticks, reg="t"):
  """Idle for exactly `ticks` engine ticks with no-op SETs (one tick per instruction plus its delay)."""
  while ticks > 0:
    d = min(ticks, 32)
    p.set(reg, 0, delay=d - 1)
    ticks -= d


def set_for(p, dst, imm, ticks):
  """SET that is followed by `ticks` engine ticks in total; the excess beyond the 5-bit delay field is idle."""
  p.set(dst, imm, delay=min(ticks, 32) - 1)
  nops(p, ticks - 32)


def bits_msb(value, n):
  return [(value >> i) & 1 for i in range(n - 1, -1, -1)]


def bits_lsb(value, n):
  return [(value >> i) & 1 for i in range(n)]


def edges(trace, pad):
  """Cycle indices of the transitions of an output pad (pads 0-6 are uo_out; the trace holds uo, uio_out,
  uio_oe per cycle). Level before the first cycle is 0."""
  prev, out = 0, []
  for i, (uo, _, _) in enumerate(trace):
    v = (uo >> pad) & 1
    if v != prev:
      out.append((i, v))
    prev = v
  return out


def od_levels(trace, bit):
  """Line level driven on an open-drain uio pad per cycle: 0 when pulled low, 1 when released."""
  return [0 if (oe >> bit) & 1 and not (out >> bit) & 1 else 1 for _, out, oe in trace]


def level_edges(levels, idle=1):
  prev, out = idle, []
  for i, v in enumerate(levels):
    if v != prev:
      out.append((i, v))
    prev = v
  return out


def crc_serial(bits, width, poly, init=0):
  """MSB-first shift register of spec.md R27, written out here so the checks do not use the lane."""
  reg, top, mask = init, 1 << (width - 1), (1 << width) - 1
  for b in bits:
    fb = b ^ (1 if reg & top else 0)
    reg = (reg << 1) & mask
    if fb:
      reg ^= poly
  return reg


# ---- S/PDIF (IEC 60958-1, IEC 60958-3) -----------------------------------------------------------------
# A subframe is 32 time slots of two cells (biphase mark); slots 0-3 are a preamble that breaks the biphase
# mark rule, slots 4-27 carry the audio word (least significant bit first), then V, U, C, and an even parity
# bit over slots 4-31. Cells of the preambles when the preceding cell is 0 (IEC 60958-1 section 4.3): B (block
# start, channel A), M (channel A), W (channel B); with a preceding 1 they are inverted.

SPDIF_P = 10  # clocks per cell: 6 MHz cells, a 46.875 kHz frame rate (60 MHz is not a multiple of 6.144 MHz)
SPDIF_PREAMBLE = {"B": "11101000", "M": "11100010", "W": "11100100"}
SPDIF_BITS = 28  # slots 4-31
SPDIF_RAW0 = 4  # first state of the preamble (raw cell) mode


def spdif_toggles(name, prev=0):
  """Preamble cells as a change-from-previous-cell sequence: polarity independent."""
  cells = [int(c) for c in SPDIF_PREAMBLE[name]]
  out, last = [], prev
  for c in cells:
    out.append(c ^ last)
    last = c
  return out


def spdif_table():
  """TX table. States 0-3: biphase mark, state = 2 * level + half. States 4, 5: preamble mode at line level 0
  or 1, where each LSR bit says whether the next cell toggles the line. After 28 data bits (counter hit, K =
  27) the table enters preamble mode; in preamble mode an empty LSR (sel2) makes the lane leave it, as the
  first cell of the next data bit, and raise the event flag. Index sel1 = counter hit, sel2 = LSR empty."""
  def rule(state, s2, s1, b):
    if state < SPDIF_RAW0:
      level, half = state >> 1, state & 1
      if half == 0:
        return 2 * (1 - level) + 1, 1 - level, 0
      out = level ^ b
      if s1:
        return SPDIF_RAW0 + out, out, 1, CNT_CLEAR
      return 2 * out, out, 1, CNT_INC
    level = state - SPDIF_RAW0
    if s2:
      return 2 * (1 - level) + 1, 1 - level, 0, CNT_HOLD, 1
    out = level ^ b
    return SPDIF_RAW0 + out, out, 1
  return build(6, rule)


def spdif_code():
  """The data entries (counter below K, LSR not empty) certified as biphase mark against the library receiver."""
  base = lct.biphase_mark()
  return Code("spdif_bmc", Side(spdif_table(), 0, states=8), base.rx, base.outmap, SPDIF_P,
              "S/PDIF 6 Mcells/s: biphase mark data entries of the transmit table with preamble mode")


def spdif_table_check():
  """Exhaustive walk of the preamble entries: from either line level, a subframe's 28 data bits end in preamble
  mode at the right level; each preamble sends the standard cells for either polarity; an empty LSR in
  preamble mode starts the first data bit. Returns the number of subframes checked."""
  table = spdif_table()
  k = 27

  def step(state, count, bit, empty):
    e = table[(state << 3) | (empty << 2) | (int(count == k) << 1) | (0 if empty else bit)]
    nxt, sym, adv, op, event = lct.unpack(e)
    count = {0: count, 1: count + 1, 2: 0, 3: 1}[op]
    return nxt, count, sym, adv, event
  checked = 0
  for level in (0, 1):
    for name, cells in SPDIF_PREAMBLE.items():
      for data in range(0, 1 << SPDIF_BITS, (1 << SPDIF_BITS) // 97 + 1):
        state, count, line = SPDIF_RAW0 + level, 0, []
        for t in spdif_toggles(name):
          state, count, sym, adv, event = step(state, count, t, 0)
          assert adv == 1 and not event
          line.append(sym)
        assert line == [int(c) ^ level for c in cells], (name, level, line)
        state, count, sym, adv, event = step(state, count, 0, 1)
        assert (adv, event, state & 1) == (0, 1, 1) and sym == 1 - line[-1]
        line.append(sym)
        cells_data = [sym]
        for i, b in enumerate(bits_lsb(data, SPDIF_BITS)):
          if i:
            state, count, sym, adv, event = step(state, count, b, 0)
            assert adv == 0 and not event
            cells_data.append(sym)
          state, count, sym, adv, event = step(state, count, b, 0)
          assert adv == 1 and not event
          cells_data.append(sym)
        assert state == SPDIF_RAW0 + cells_data[-1] and count == 0, (state, count)
        prev = line[7]
        for i, b in enumerate(bits_lsb(data, SPDIF_BITS)):
          c0, c1 = cells_data[2 * i], cells_data[2 * i + 1]
          assert c0 != prev and (c0 != c1) == bool(b)
          prev = c1
        checked += 1
  return checked


def spdif_decode(cells):
  """IEC 60958-1 subframe parser on a cell sequence starting at a subframe boundary with the line level 0
  before it. Returns subframes as dicts."""
  out, prev = [], 0
  for base in range(0, len(cells) - 63, 64):
    sub = cells[base:base + 64]
    name = next((n for n, pat in SPDIF_PREAMBLE.items() if [c ^ prev for c in sub[:8]] == [int(c) for c in pat]),
                None)
    assert name, "no preamble at cell %d" % base
    bits, last = [], sub[7]
    for slot in range(4, 32):
      c0, c1 = sub[2 * slot], sub[2 * slot + 1]
      assert c0 != last, "biphase mark violation in slot %d of the subframe at cell %d" % (slot, base)
      bits.append(int(c0 != c1))
      last = c1
    out.append({"pre": name, "audio": sum(b << i for i, b in enumerate(bits[:24])), "v": bits[24], "u": bits[25],
                "c": bits[26], "parity_ok": sum(bits) % 2 == 0})
    prev = last
  return out


SHIFTCFG_SPDIF = 0  # OSR and ISR shift right, no autopull or autopush
SPDIF_CS = 0x0485  # channel status bits 0-15 (consumer, audio, copy bit, 48 kHz code, ...), sent one per frame


def spdif_subframe(p, k, name, first, left):
  """One subframe. Registers: ISR channel status (shifted once per frame), OSR the sample word, X the bit in
  flight, Y a loop counter and then the corrupt-parity flag, T the channel status bit of the frame. The
  preamble bits are loaded one per cell; the LSR threshold is 1, so each load waits for the previous bit."""
  toggles = spdif_toggles(name)
  if first:
    p.set("x", toggles[0])
    p.mov("lsr", "none", "x")
    p.lane("tx")
  else:
    p.wait(1, "lane", LSR_EMPTY)
    p.set("x", toggles[0])
    p.mov("lsr", "none", "x")
  for i in range(1, 8):
    p.wait(1, "lane", LSR_EMPTY)
    p.set("x", toggles[i])
    p.mov("lsr", "none", "x")
    if i == 1:
      if left:
        p.mov("osr", "none", "isr")
        p.out("x", 1)
        p.mov("isr", "none", "osr")
        p.mov("t", "none", "x")
      p.pull()
  p.set("y", 24)
  p.lane("clrcrc")
  p.out("x", 1)
  p.wait(1, "lane", LSR_EMPTY)
  p.wait(1, "lane", EVENT)
  p.lane("clrevent")
  p.lane("crcon")
  p.mov("lsr", "none", "x")
  p.label("d%d" % k).out("x", 1)
  p.wait(1, "lane", LSR_EMPTY)
  p.mov("lsr", "none", "x")
  p.jmp("y--", "d%d" % k)
  p.out("x", 6)
  p.mov("y", "none", "x")
  p.mov("x", "none", "t")
  p.wait(1, "lane", LSR_EMPTY)
  p.mov("lsr", "none", "x")
  p.wait(1, "lane", LSR_EMPTY)
  p.jmp("!y", "p%d" % k)
  p.mov("x", "invert", "crc")
  p.jmp("always", "q%d" % k)
  p.label("p%d" % k).mov("x", "none", "crc")
  p.label("q%d" % k).mov("lsr", "none", "x")
  p.lane("crcoff")


def spdif_prog():
  p = Prog()
  p.set("x", SPDIF_CS)
  p.mov("isr", "none", "x")
  p.lane("state", SPDIF_RAW0)
  p.lane("clrcnt")
  p.lane("crcoff")
  p.lane("clrcrc")
  plan = [("B", True), ("W", False), ("M", True), ("W", False)]
  for k, (name, left) in enumerate(plan):
    spdif_subframe(p, k, name, k == 0, left)
  p.wait(1, "lane", LSR_EMPTY)
  p.set("x", 0, delay=SPDIF_P - 3)
  p.lane("disable")
  p.label("end").jmp("always", "end")
  return p.words()


def spdif_word(audio, v=0, u=0, corrupt=False):
  return audio | (v << 24) | (u << 25) | (int(corrupt) << 31)


SPDIF_SAMPLES = (
  (spdif_word(0x123456), spdif_word(0xFFFFFF, u=1)),
  (spdif_word(0x000001, v=1, corrupt=True), spdif_word(0x800000)),
)


async def scn_spdif_tx(rig, frames=SPDIF_SAMPLES):
  """Two frames (block start, then a second frame) of 24-bit stereo at 46.875 kHz on uo_out[0]. The independent
  parser reads every subframe from the pad; the parity bit is flipped on one subframe."""
  code = spdif_code()
  await rig.owner(0, 0, 0)
  await lane_setup(rig, 0, spdif_table(), code.outmap, p=SPDIF_P, sel1=SEL_HIT, sel2=SEL_LSR_EMPTY, k=27, lsr_t=1,
                   crc=(1, 1))
  await rig.engine_cfg(0, 1, SHIFTCFG_SPDIF)
  await rig.load(0, spdif_prog())
  words = [w for f in frames for w in f]
  for w in words:
    await rig.tx_put(0, w)
  await rig.start(0)
  await rig.cycle(SPDIF_P * 64 * len(words) + 400)
  trace = edges(rig.trace, 0)
  t0 = trace[0][0]
  assert all((t - t0) % SPDIF_P == 0 for t, _ in trace), "an edge is off the cell grid"
  n = 64 * len(words)
  level = lambda i: next((v for t, v in reversed(trace) if t <= t0 + SPDIF_P * i + SPDIF_P // 2), 0)
  cells = [level(i) for i in range(n)]
  assert trace[-1][0] <= t0 + SPDIF_P * n, "line activity after the last subframe"
  subs = spdif_decode(cells)
  assert [s["pre"] for s in subs] == ["B", "W", "M", "W"][:len(words)]
  for i, (w, s) in enumerate(zip(words, subs)):
    frame = i // 2
    assert (s["audio"], s["v"], s["u"]) == (w & 0xFFFFFF, (w >> 24) & 1, (w >> 25) & 1), (i, s)
    assert s["c"] == (SPDIF_CS >> frame) & 1, (i, s)
    assert s["parity_ok"] == (not w >> 31), (i, s)
  assert await rig.err() == 0
  return {"subframes": [(s["pre"], s["audio"], s["v"], s["u"], s["c"], s["parity_ok"]) for s in subs]}


# ---- NEC infrared remote (NEC transmission protocol, 562.5 us unit as documented by SB-Projects) -----------
# Frame: 16 units mark, 8 units space, 32 bits LSB first (address, inverted address, command, inverted
# command), each bit a 1-unit mark then a 1-unit (0) or 3-unit (1) space, then a 1-unit mark. A repeat code is a
# 16-unit mark, a 4-unit space, and a 1-unit mark, sent every 108 ms (192 units) from the start of the
# previous transmission. The pad carries the demodulated envelope (the 38 kHz carrier is not generated), and
# time is scaled: the unit T is 375 clocks (6.25 us, 1/90 of 562.5 us). NEC_T_REAL is the unscaled unit; both
# fit the 16-bit timer and divider.

NEC_T = 375
NEC_T_REAL = 33750
NEC_MARK, NEC_SPACE_FRAME, NEC_SPACE_REPEAT, NEC_PERIOD = 16, 8, 4, 192
NEC_IDLE, NEC_LEADH, NEC_LEADL, NEC_DM, NEC_S1, NEC_S2, NEC_S3, NEC_S4 = range(8)
NEC_K = 6


def nec_tx_table():
  def rule(state, s2, s1, b):
    if state == 0:
      return 1, 1, 0
    if state == 1:
      return (0, 0, 1) if b == 0 else (2, 0, 0)
    if state == 2:
      return 3, 0, 0
    return 0, 0, 1
  return build(4, rule)


def nec_rx_table():
  """Receiver. Cells are sampled once per unit with a hard sync on each edge. Leader: at least 6 mark cells, then
  a space of at least 6 cells (frame) or fewer (repeat code, reported as an event). Data: a mark cell then
  1 space cell and the next mark (bit 0), or 3 space cells and the next mark (bit 1). A fourth space cell ends
  the frame and any other pattern is a code violation; both raise the event flag. Sel1 = counter hit."""
  def rule(state, s2, hit, a):
    if state == NEC_IDLE:
      return (NEC_LEADH, 0, 0, CNT_ONE) if a else (NEC_IDLE, 0, 0, CNT_CLEAR)
    if state == NEC_LEADH:
      if a:
        return (NEC_LEADH, 0, 0, CNT_HOLD if hit else CNT_INC)
      return (NEC_LEADL, 0, 0, CNT_ONE) if hit else (NEC_IDLE, 0, 0, CNT_CLEAR)
    if state == NEC_LEADL:
      if not a:
        return (NEC_LEADL, 0, 0, CNT_HOLD if hit else CNT_INC)
      return (NEC_S1, 0, 0, CNT_CLEAR) if hit else (NEC_IDLE, 0, 0, CNT_CLEAR, 1)
    if state == NEC_DM:
      return (NEC_S1, 0, 0) if a else (NEC_IDLE, 0, 0, CNT_CLEAR, 1)
    if state == NEC_S1:
      return (NEC_S2, 0, 0) if not a else (NEC_IDLE, 0, 0, CNT_CLEAR, 1)
    if state == NEC_S2:
      return (NEC_S1, 0, 1) if a else (NEC_S3, 0, 0)
    if state == NEC_S3:
      return (NEC_S4, 0, 0) if not a else (NEC_IDLE, 0, 0, CNT_CLEAR, 1)
    return (NEC_S1, 1, 1) if a else (NEC_IDLE, 0, 0, CNT_CLEAR, 1)
  return build(8, rule)


def nec_code(t=NEC_T):
  return Code("nec_pdm", Side(nec_tx_table(), 0, states=8),
              Side(nec_rx_table(), NEC_DM, sel1=SEL_HIT, k=NEC_K, states=8),
              outmap=[(0, 0), (1, 0), (0, 0), (0, 0)], symbol_cycles=t,
              note="NEC pulse-distance code, 1 unit per cell; data entries (the leader states are outside the round trip)")


def nec_word(addr, cmd):
  return addr | (cmd << 8)


NEC_REPEAT = 1 << 16
SHIFTCFG_NEC = 0
NEC_TAIL_TICKS = 366  # engine ticks from the first instruction of a frame to its lane disable


def nec_tx_prog(t=NEC_T):
  """Engine divider T / 3: three engine ticks per unit, so the lane can be released between its steps. The FIFO word
  is the address in bits 7:0 and the command in 15:8 (the firmware appends the inverted bytes), or bit 16 for a
  repeat code. Frames and repeat codes start 192 units apart; the 33rd bit sent is a 0, whose mark is the
  final mark and whose space is idle."""
  u = 3  # engine ticks per unit
  p = Prog()
  p.set("pins", 0)
  p.label("cmd").pull()
  p.out("x", 8)
  p.in_("x", 8)
  p.mov("x", "invert", "x")
  p.in_("x", 8)
  p.out("x", 8)
  p.in_("x", 8)
  p.mov("x", "invert", "x")
  p.in_("x", 8)
  p.out("x", 1)
  p.jmp("!x", "frame")
  # repeat code: 48 + 12 + 3 ticks, then idle
  p.set("pins", 1, delay=31)
  nops(p, NEC_MARK * u - 32)
  p.set("pins", 0, delay=NEC_SPACE_REPEAT * u - 1)
  p.set("pins", 1, delay=u - 1)
  p.set("pins", 0)
  nops(p, NEC_PERIOD * u - (NEC_MARK + NEC_SPACE_REPEAT + 1) * u - 1 - 1 - 11)
  p.jmp("always", "cmd")
  p.label("frame").set("pins", 1, delay=31)
  nops(p, NEC_MARK * u - 32)
  p.set("pins", 0, delay=NEC_SPACE_FRAME * u - 4)
  p.lane("tx")
  p.mov("osr", "none", "isr")
  p.set("y", 31)
  p.out("x", 1)
  p.mov("lsr", "none", "x")
  p.label("bit").out("x", 1)
  p.wait(1, "lane", LSR_EMPTY)
  p.mov("lsr", "none", "x")
  p.jmp("y--", "bit")
  p.wait(1, "lane", LSR_EMPTY)
  p.lane("disable")
  nops(p, NEC_PERIOD * u - NEC_TAIL_TICKS - 1 - 11)
  p.jmp("always", "cmd")
  return p.words()


def nec_decode(trace, pad, t):
  """Independent receiver on the transmitted envelope. Returns a list of ("frame", address, command, start) and
  ("repeat", start), checking mark and space widths against the NEC unit within 6 percent."""
  ed = edges(trace, pad)
  segs = [(ed[i][1], ed[i + 1][0] - ed[i][0], ed[i][0]) for i in range(len(ed) - 1)]
  near = lambda w, n: abs(w - n * t) <= 0.06 * t * max(n, 1)
  out, i = [], 0
  while i < len(segs):
    lvl, w, start = segs[i]
    assert lvl == 1 and near(w, NEC_MARK), (i, segs[i])
    space = segs[i + 1][1]
    if near(space, NEC_SPACE_REPEAT):
      assert segs[i + 2][0] == 1 and near(segs[i + 2][1], 1)
      out.append(("repeat", start))
      i += 4
      continue
    assert near(space, NEC_SPACE_FRAME), space
    bits, i = [], i + 2
    for _ in range(32):
      assert segs[i][0] == 1 and near(segs[i][1], 1), segs[i]
      s = segs[i + 1][1]
      assert near(s, 1) or near(s, 3), s
      bits.append(1 if near(s, 3) else 0)
      i += 2
    assert segs[i][0] == 1 and near(segs[i][1], 1)
    byte = lambda k: sum(b << j for j, b in enumerate(bits[8 * k:8 * k + 8]))
    assert byte(0) ^ byte(1) == 0xFF and byte(2) ^ byte(3) == 0xFF, bits
    out.append(("frame", byte(0), byte(2), start))
    i += 2
  return out


NEC_FRAMES_TX = (("frame", 0x00, 0xFF), ("frame", 0xFF, 0x00), ("repeat",), ("repeat",), ("frame", 0x59, 0xA6))


async def scn_nec_tx(rig, t=NEC_T, items=NEC_FRAMES_TX):
  """Frames and repeat codes from the TX FIFO, checked on uo_out[0]: widths, the inverted bytes, and the
  192-unit start-to-start spacing."""
  code = nec_code(t)
  await rig.owner(0, 0, 0)
  await lane_setup(rig, 0, code.tx.table, code.outmap, p=t, lsr_t=1)
  await rig.engine_cfg(0, t // 3, SHIFTCFG_NEC)
  await rig.load(0, nec_tx_prog(t))
  words = [NEC_REPEAT if it[0] == "repeat" else nec_word(it[1], it[2]) for it in items]
  for w in words[:rig.fifo_depth]:
    await rig.tx_put(0, w)
  await rig.start(0)
  for w in words[rig.fifo_depth:]:
    await rig.cycle(NEC_PERIOD * t // 2)
    await rig.tx_put(0, w)
  await rig.cycle(NEC_PERIOD * t * len(items) + 40 * t)
  got = nec_decode(rig.trace, 0, t)
  assert len(got) == len(items), got
  prev = None
  for g, it in zip(got, items):
    assert g[0] == it[0] and (g[0] == "repeat" or g[1:3] == it[1:3]), (g, it)
    if prev is not None:
      assert g[-1] - prev == NEC_PERIOD * t, (g[-1] - prev) / t
    prev = g[-1]
  assert await rig.err() == 0
  return {"items": [g[:-1] for g in got]}


class WaveSource:
  """Drives an input from a list of (level, clocks) segments, then holds the last level. begin() starts the clock."""

  def __init__(self, rig, drive, segs):
    self.drive, self.segs, self.t0 = drive, segs, None
    self.ends, total = [], 0
    for _, d in segs:
      total += d
      self.ends.append(total)
    self.k = 0
    drive(rig, segs[0][0])
    rig.devices.append(self)

  def begin(self, rig):
    self.t0 = rig.t

  @property
  def length(self):
    return self.ends[-1]

  def step(self, rig):
    if self.t0 is None:
      return
    el = rig.t - self.t0
    while self.k < len(self.segs) - 1 and el >= self.ends[self.k]:
      self.k += 1
    self.drive(rig, self.segs[self.k][0])


def nec_segments(t, items, gap=30):
  """Envelope of frames, repeat codes, and a short leader, from the NEC description. Item options: scale
  (unit length factor), corrupt (flip one bit of the inverted address after the frame is formed)."""
  segs = [(0, 10 * t)]
  for it in items:
    scale = it[-1] if isinstance(it[-1], float) else 1.0
    u = int(round(t * scale))
    if it[0] == "short_leader":
      segs += [(1, 4 * u), (0, 4 * u)]
    elif it[0] == "repeat":
      segs += [(1, NEC_MARK * u), (0, NEC_SPACE_REPEAT * u), (1, u)]
    else:
      a, c = it[1], it[2]
      byts = [a, a ^ 0xFF, c, c ^ 0xFF]
      if "corrupt" in it:
        byts[1] ^= 0x04
      segs += [(1, NEC_MARK * u), (0, NEC_SPACE_FRAME * u)]
      for byte in byts:
        for i in range(8):
          segs += [(1, u), (0, (3 if (byte >> i) & 1 else 1) * u)]
      segs += [(1, u)]
    segs += [(0, gap * u)]
  return segs


def nec_rx_prog():
  """Receiver on logical input 0. The lane decodes the leader and data bits and raises the event flag at the end of
  a frame or on a repeat code or a violation. The firmware checks both inverted bytes and pushes the word
  command << 8 | address, 0x80000000 for a repeat code (no bits decoded), or 0xFFFFFFFF for a bad frame."""
  p = Prog()
  p.lane("state", NEC_IDLE)
  p.lane("clrcnt")
  p.lane("clrevent")
  p.set("x", 0)
  p.mov("lsr", "none", "x")
  p.lane("rx")
  p.label("idle").wait(1, "lane", EVENT)
  p.lane("clrevent")
  p.set("t", 0)
  p.wait(1, "lane", LSR_EMPTY, tmo=True)
  p.jmp("to", "frame")
  p.in_("null", 32)
  p.set("x", 1)
  p.in_("x", 1)
  p.push()
  p.jmp("always", "done")
  p.label("frame").mov("osr", "none", "lsr")
  for _ in range(2):
    p.out("x", 8)
    p.in_("x", 8)
    p.mov("x", "invert", "x")
    p.out("y", 8)
    p.add("y", -256)
    p.jmp("x!=y", "bad")
  p.in_("null", 16)
  p.push()
  p.jmp("always", "done")
  p.label("bad").set("x", 0)
  p.mov("isr", "invert", "x")
  p.push()
  p.label("done").set("x", 0)
  p.mov("lsr", "none", "x")
  p.jmp("always", "idle")
  return p.words()


NEC_ITEMS_RX = (
  ("frame", 0x00, 0xFF), ("frame", 0xA5, 0x5A), ("repeat",), ("short_leader",), ("frame", 0x12, 0x34, "corrupt"),
  ("frame", 0xC3, 0x3C, 0.92), ("frame", 0x81, 0x7E, 1.08), ("repeat", 0.92),
)


async def scn_nec_rx(rig, t=NEC_T, items=NEC_ITEMS_RX):
  """Frames, repeat codes, a bad inverted byte, a leader too short to start a frame, and units 8 percent short
  and long, on ui_in[3]. The pushed words are compared with the words the standard defines."""
  code = nec_code(t)
  await rig.insel(0, 0, 0)
  await lane_setup(rig, 0, code.rx.table, code.outmap, p=t, s=t // 2, sync=(SYNC_HARD, EDGE_EITHER, 1), sel1=SEL_HIT,
                   k=NEC_K, lsr_t=32)
  await rig.engine_cfg(0, 1, SHIFTCFG_NEC)
  await rig.load(0, nec_rx_prog())
  segs = nec_segments(t, items)
  src = WaveSource(rig, lambda r, v: r.drive_ui(3, v), segs)
  await rig.start(0)
  src.begin(rig)
  want = []
  for it in items:
    if it[0] == "frame":
      want.append(0xFFFFFFFF if "corrupt" in it else nec_word(it[1], it[2]))
    elif it[0] == "repeat":
      want.append(0x80000000)
  words = []
  for _ in range(src.length // (50 * t) + 3):
    await rig.cycle(50 * t)
    words += await rig.rx_drain(0)
  assert words == want, [hex(w) for w in words]
  assert await rig.err() == 0
  return {"words": words}


# ---- DShot600 (DShot description in the Betaflight and BLHeli_32 documentation) -----------------------------
# 16-bit frame, most significant bit first: 11-bit throttle, telemetry request bit, 4-bit checksum
# crc = (v ^ v >> 4 ^ v >> 8) & 0xF over v = throttle << 1 | telemetry. Bit period 1.67 us (100 clocks); a 1 is
# high for 75 percent, a 0 for 37.5 percent (37 clocks here, 0.6 clock below nominal).

DSHOT_BIT, DSHOT_H1, DSHOT_H0 = 100, 75, 37
SHIFTCFG_DSHOT = 1 << 5  # OSR shifts left


def dshot_crc(v):
  return (v ^ (v >> 4) ^ (v >> 8)) & 0xF


def dshot_word(throttle, telemetry, bad_crc=False):
  v = (throttle << 1) | telemetry
  return (v << 20) | (int(bad_crc) << 19)


def dshot_prog():
  """The lane is used as a checksum calculator: a 4-bit register with polynomial x^4 + 1 (so it folds the three
  nibbles together) fed the 12 bits most significant first by a lane whose table shifts one bit per clock; its
  pins are logical pins 6 and 7, which no pad owns. FIFO word: bits 31:20 the 12-bit value, bit 19 inverts the
  checksum (error injection). The frame goes out on logical pin 0 with a divider of 1: one tick per clock."""
  p = Prog()
  p.set("pins", 0)
  p.lane("crcon")
  p.lane("tx")
  p.label("frame").pull()
  p.out("x", 12)
  p.out("y", 1)
  p.in_("null", 32)
  p.in_("x", 12)
  p.lane("clrcrc")
  p.mov("lsr", "none", "isr")
  p.wait(1, "lane", LSR_EMPTY)
  p.mov("isr", "none", "crc")
  p.jmp("!y", "good")
  p.mov("y", "invert", "isr")
  p.jmp("always", "join")
  p.label("good").mov("y", "none", "isr")
  p.label("join").in_("y", 4)
  p.in_("x", 12)
  p.mov("osr", "none", "isr")
  p.set("y", 15)
  p.out("x", 1)
  p.label("bit").jmp("!x", "zero", side=(1, 0))
  nops(p, DSHOT_H1 - 1)
  set_for(p, "pins", 0, DSHOT_BIT - DSHOT_H1 - 2)
  p.out("x", 1)
  p.jmp("y--", "bit")
  p.jmp("always", "end")
  p.label("zero")
  nops(p, DSHOT_H0 - 1)
  set_for(p, "pins", 0, DSHOT_BIT - DSHOT_H0 - 2)
  p.out("x", 1)
  p.jmp("y--", "bit")
  p.label("end").jmp("always", "frame")
  return p.words()


def dshot_decode(trace, pad):
  """ESC-side receiver: each rising edge starts a bit; the high time against half the bit period gives the bit.
  A period over 120 clocks ends the frame. Returns frames of (throttle, telemetry, crc ok) and the width sets."""
  ed = edges(trace, pad)
  rises = [t for t, v in ed if v == 1]
  falls = [t for t, v in ed if v == 0]
  bits, widths, frames = [], {0: set(), 1: set()}, []
  for i, r in enumerate(rises):
    f = next(t for t in falls if t > r)
    h = f - r
    period = rises[i + 1] - r if i + 1 < len(rises) else None
    b = 1 if 2 * h > DSHOT_BIT else 0
    widths[b].add(h)
    bits.append(b)
    if period is None or period > 120:
      assert len(bits) == 16, len(bits)
      v = sum(x << (11 - j) for j, x in enumerate(bits[:12]))
      frames.append((v >> 1, v & 1, dshot_crc(v) == sum(x << (3 - j) for j, x in enumerate(bits[12:]))))
      bits = []
    else:
      assert period == DSHOT_BIT, period
  return frames, widths


DSHOT_FRAMES = ((48, 0, False), (2047, 1, False), (0, 0, False), (1000, 0, True), (1024, 1, False))


async def scn_dshot_tx(rig, frames=DSHOT_FRAMES):
  """DShot600 frames on uo_out[0], decoded by an ESC-side model: the checksum, the throttle limits (0, 48, 2047),
  the telemetry bit, one deliberately wrong checksum, and the 75 and 37.5 percent duty."""
  code = lct.nrz()
  await rig.owner(0, 0, 0)
  await lane_setup(rig, 0, code.tx.table, code.outmap, p=1, lsr_t=12, lsb_first=False, crc=(1, 4), pin_a=6, pin_b=7)
  await rig.engine_cfg(0, 1, SHIFTCFG_DSHOT)
  await rig.load(0, dshot_prog())
  words = [dshot_word(*f) for f in frames]
  for w in words[:rig.fifo_depth]:
    await rig.tx_put(0, w)
  await rig.start(0)
  for w in words[rig.fifo_depth:]:
    await rig.cycle(2500)
    await rig.tx_put(0, w)
  await rig.cycle(16 * DSHOT_BIT * len(frames) + 4000)
  got, widths = dshot_decode(rig.trace, 0)
  assert got == [(t, tel, not bad) for t, tel, bad in frames], got
  assert widths[1] == {DSHOT_H1} and widths[0] == {DSHOT_H0}, widths
  assert await rig.err() == 0
  return {"frames": got, "widths": {k: sorted(v) for k, v in widths.items()}}


# ---- SENT (SAE J2716) -------------------------------------------------------------------------------------
# Tick 3 us (180 clocks). A frame is a 56-tick synchronization pulse, a status nibble, six data nibbles, a
# checksum nibble, and an optional pause pulse; a nibble n is a pulse of 12 + n ticks, and every pulse starts
# with 5 ticks low. The checksum is the CRC-4 of the six data nibbles (not the status nibble) with generator
# x^4 + x^3 + x^2 + 1, seed 0101b, and one extra step with a zero nibble (the recommended implementation, J2716
# appendix on the 4-bit checksum, a 16-entry table).

SENT_TICK = 180
SENT_SYNC, SENT_LOW, SENT_NIBBLE = 56, 5, 12
SENT_LUT = (0, 13, 7, 10, 14, 3, 9, 4, 1, 12, 6, 11, 15, 2, 8, 5)
SHIFTCFG_SENT_TX = (1 << 5) | (1 << 13)  # OSR and ISR shift left


def sent_crc(nibbles):
  crc = 5
  for n in nibbles:
    crc = SENT_LUT[crc ^ n]
  return SENT_LUT[crc]


def sent_word(status, data, corrupt=False):
  w = status << 28
  for i, n in enumerate(data):
    w |= n << (24 - 4 * i)
  return w | (int(corrupt) << 3)


def sent_pulse(p, k, nxt):
  """One pulse whose value is in X: 5 ticks low, 7 + X ticks high. The next value is fetched into Y while the line
  is low and moved to X as the last high tick."""
  p.set("pins", 0)
  if nxt == "osr":
    p.out("y", 4, delay=3)
  elif nxt == "crc":
    p.mov("y", "none", "isr", delay=3)
  else:
    p.set("t", 0, delay=3)
  p.set("pins", 1, delay=4)
  p.label("n%d" % k).jmp("x--", "n%d" % k)
  p.mov("x", "none", "y")


def sent_prep(p, tag):
  """Next frame: status in T and X, the data nibbles in OSR, the checksum (inverted when the flag nibble is set)
  in ISR. The lane runs the CRC register over 28 bits, the six nibbles and a zero nibble, at one bit per clock."""
  p.pull()
  p.out("x", 4)
  p.mov("t", "none", "x")
  p.out("y", 24)
  p.out("x", 4)
  p.in_("null", 32)
  p.in_("y", 24)
  p.in_("null", 8)
  p.mov("osr", "none", "isr")
  p.set("y", 5)
  p.mov("crc", "none", "y")
  p.mov("lsr", "none", "isr")
  p.wait(1, "lane", LSR_EMPTY)
  p.jmp("!x", "plain" + tag)
  p.mov("x", "invert", "crc")
  p.in_("null", 32)
  p.in_("x", 4)
  p.jmp("always", "join" + tag)
  p.label("plain" + tag).mov("isr", "none", "crc")
  p.label("join" + tag).mov("x", "none", "t")


def sent_tx_prog():
  p = Prog()
  p.set("pins", 1)
  p.lane("crcon")
  p.lane("tx")
  sent_prep(p, "a")
  p.label("frame").set("pins", 0, delay=SENT_LOW - 1)
  p.set("pins", 1, delay=31)
  nops(p, SENT_SYNC - SENT_LOW - 32)
  for k in range(8):
    sent_pulse(p, k, "osr" if k < 6 else ("crc" if k == 6 else None))
  p.set("pins", 0, delay=SENT_LOW - 1)
  p.set("pins", 1)
  sent_prep(p, "b")
  nops(p, 10)
  p.jmp("always", "frame")
  return p.words()


def sent_decode(trace, pad):
  """Receiver written from J2716: pulses are measured between falling edges in ticks; a 56-tick pulse is the
  synchronization pulse; the eight pulses after it are the nibbles; the pulse after those is the pause. The low
  time of each pulse must be 5 ticks."""
  ed = edges(trace, pad)
  falls = [t for t, v in ed if v == 0]
  rises = [t for t, v in ed if v == 1]
  for f in falls:
    r = next(t for t in rises if t > f)
    assert r - f == SENT_LOW * SENT_TICK, (f, r - f)
  ticks = []
  for a, b in zip(falls, falls[1:]):
    assert (b - a) % SENT_TICK == 0, b - a
    ticks.append((b - a) // SENT_TICK)
  frames, i = [], 0
  while i < len(ticks):
    if ticks[i] != SENT_SYNC:
      i += 1
      continue
    if i + 9 > len(ticks):
      break
    nib = []
    for t in ticks[i + 1:i + 9]:
      assert SENT_NIBBLE <= t <= SENT_NIBBLE + 15, t
      nib.append(t - SENT_NIBBLE)
    frames.append((nib[0], tuple(nib[1:7]), nib[7], sent_crc(nib[1:7]) == nib[7]))
    i += 9
  return frames


SENT_FRAMES = (
  (0x0, (0, 0, 0, 0, 0, 0), False),
  (0xF, (15, 15, 15, 15, 15, 15), False),
  (0x5, (1, 2, 3, 4, 5, 6), False),
  (0xA, (0x8, 0x0, 0xC, 0x3, 0xF, 0x1), True),
)


async def scn_sent_tx(rig, frames=SENT_FRAMES):
  """SENT frames on uo_out[0] with a 3 us tick: nibble values 0 and 15 (12 and 27 ticks), a wrong checksum on one
  frame, and a pause pulse before each synchronization pulse, decoded by the independent receiver."""
  code = lct.nrz()
  await rig.owner(0, 0, 0)
  await lane_setup(rig, 0, code.tx.table, code.outmap, p=1, lsr_t=28, lsb_first=False, crc=(0x0D, 4), pin_a=6, pin_b=7)
  await rig.engine_cfg(0, SENT_TICK, SHIFTCFG_SENT_TX)
  await rig.load(0, sent_tx_prog())
  for f in frames[:rig.fifo_depth]:
    await rig.tx_put(0, sent_word(*f))
  await rig.start(0)
  for f in frames[rig.fifo_depth:]:
    await rig.cycle(40000)
    await rig.tx_put(0, sent_word(*f))
  await rig.cycle(SENT_TICK * 300 * len(frames))
  got = sent_decode(rig.trace, 0)
  want = []
  for status, data, bad in frames:
    crc = sent_crc(data) ^ (0xF if bad else 0)
    want.append((status, tuple(data), crc, not bad))
  assert got[:len(want)] == want, got
  assert await rig.err() == 0
  return {"frames": got[:len(want)]}


def sent_rx_prog():
  """Receiver on logical input 0, one engine tick per SENT tick. After a rising edge the firmware waits for the
  next falling edge with a timeout in T: T then holds 15 - n for a pulse of 12 + n ticks, so the nibble is the
  complement of its low four bits. A pulse that outlasts T twice (more than about 47 ticks) is the
  synchronization pulse. The frame word (status first) is pushed, then 1 or 0 for the checksum, which the lane
  recomputes."""
  p = Prog()
  p.lane("crcon")
  p.lane("tx")
  p.label("hunt").wait(1, "pin", 0)
  p.set("t", 20)
  p.wait(0, "pin", 0, tmo=True)
  p.jmp("to", "long")
  p.jmp("always", "hunt")
  p.label("long").set("t", 25)
  p.wait(0, "pin", 0, tmo=True)
  p.jmp("to", "sync")
  p.jmp("always", "hunt")
  p.label("sync").wait(0, "pin", 0)
  p.set("y", 7)
  p.label("nib").wait(1, "pin", 0)
  p.set("t", 20)
  p.wait(0, "pin", 0, tmo=True)
  p.jmp("to", "hunt")
  p.mov("x", "invert", "t")
  p.in_("x", 4)
  p.jmp("y--", "nib")
  p.mov("osr", "none", "isr")
  p.push()
  p.out("null", 4)
  p.out("y", 24)
  p.out("x", 4)
  p.in_("null", 32)
  p.in_("y", 24)
  p.in_("null", 8)
  p.set("y", 5)
  p.mov("crc", "none", "y")
  p.mov("lsr", "none", "isr")
  p.wait(1, "lane", LSR_EMPTY)
  p.mov("y", "none", "crc")
  p.jmp("x!=y", "bad")
  p.set("x", 1)
  p.jmp("always", "res")
  p.label("bad").set("x", 0)
  p.label("res").mov("isr", "none", "x")
  p.push()
  p.jmp("always", "hunt")
  return p.words()


def sent_segments(frames, tick=SENT_TICK):
  def pulse(ticks):
    return [(0, SENT_LOW * tick), (1, (ticks - SENT_LOW) * tick)]
  segs = [(1, 30 * tick)]
  for status, data, bad in frames:
    crc = sent_crc(data) ^ (0xF if bad else 0)
    segs += pulse(SENT_SYNC)
    for n in (status,) + tuple(data) + (crc,):
      segs += pulse(SENT_NIBBLE + n)
    segs += pulse(30)
  return segs + [(1, 60 * tick)]


SENT_RX_FRAMES = (
  (0x3, (0xA, 0xB, 1, 2, 3, 4), False),
  (0xC, (0, 15, 0, 15, 7, 8), True),
  (0x0, (0, 0, 0, 0, 0, 0), False),
  (0xF, (15, 15, 15, 15, 15, 15), False),
)


async def scn_sent_rx(rig, frames=SENT_RX_FRAMES):
  """SENT frames on ui_in[3] built from the J2716 description: the firmware measures every pulse in ticks,
  assembles the nibbles, and checks the checksum nibble with the lane's CRC register."""
  code = lct.nrz()
  await rig.insel(0, 0, 0)
  await lane_setup(rig, 0, code.tx.table, code.outmap, p=1, lsr_t=28, lsb_first=False, crc=(0x0D, 4), pin_a=6, pin_b=7)
  await rig.engine_cfg(0, SENT_TICK, SHIFTCFG_SENT_TX)
  await rig.load(0, sent_rx_prog())
  src = WaveSource(rig, lambda r, v: r.drive_ui(3, v), sent_segments(frames))
  await rig.start(0)
  src.begin(rig)
  want = []
  for status, data, bad in frames:
    nib = (status,) + tuple(data) + (sent_crc(data) ^ (0xF if bad else 0),)
    want += [sum(n << (28 - 4 * i) for i, n in enumerate(nib)), int(not bad)]
  words = []
  for _ in range(src.length // 20000 + 3):
    await rig.cycle(20000)
    words += await rig.rx_drain(0)
  assert words == want, [hex(w) for w in words]
  assert await rig.err() == 0
  return {"words": words}


# ---- DALI (IEC 62386-101) ----------------------------------------------------------------------------------
# 1200 bit/s Manchester, Te = 416.67 us the half-bit time (25000 clocks). Idle is high. A bit is low then high
# for a 1 and high then low for a 0. A forward frame is a start bit (1), 16 bits (address, data) MSB first,
# and at least two stop bits (idle). A backward frame is a start bit and 8 bits; it begins 7 to 22 Te after the
# end of the forward frame. A forward frame must follow a frame by at least 22 Te.

DALI_TE = 25000
DALI_FWD_BITS, DALI_BACK_BITS = 17, 9
DALI_REPLY_MIN, DALI_REPLY_MAX, DALI_SETTLE = 7, 22, 22
DALI_RX0 = 2  # first state of the receive half of the table
SHIFTCFG_DALI = 0
DALI_OUTMAP = (1 << 0) | (4 << 3)  # symbol 0: released; symbol 1: pulled low


def dali_table():
  """One table for both directions. States 0, 1: Manchester transmit with symbol 1 = bus pulled low, so the
  first half of a bit is the bit and the second its complement; with the reset symbol 0 the bus is released. After
  the last bit the lane's next half-bit step, with the LSR empty, releases the bus. States 2-4: receive; two
  samples per bit, the second must differ from the first (otherwise code violation, event), and a completed
  bit increments the counter (K = 9 flags a backward frame)."""
  def rule(state, s2, s1, b):
    if state == 0:
      return 1, b, 0
    if state == 1:
      return 0, 1 - b, 1
    if state == DALI_RX0:
      return DALI_RX0 + 1 + b, 0, 0
    first = state - DALI_RX0 - 1
    if b != first:
      return DALI_RX0, b, 1, CNT_INC
    return DALI_RX0 + 1 + b, 0, 0, CNT_HOLD, 1
  return build(5, rule)


def dali_code(te=DALI_TE):
  return Code("dali_manchester", Side(dali_table(), 0, states=8), Side(dali_table(), DALI_RX0, states=8),
              outmap=[(1, 0), (0, 0), (1, 0), (1, 0)], symbol_cycles=te,
              note="DALI 1200 bit/s open drain: Manchester with a receive half that counts decoded bits")


def delay(p, n, reg):
  """Exactly n engine ticks (n >= 1) with a countdown loop on reg for long waits."""
  if n <= 33:
    nops(p, n, reg)
    return
  k = (n - 1) // 32
  p.set(reg, k - 1)
  lbl = "dl%d" % len(p.items)
  p.label(lbl).jmp(reg + "--", lbl, delay=31)
  nops(p, n - 1 - 32 * k, reg)


def dali_prog(te=DALI_TE):
  """Master. Per FIFO word (address << 8 | data): send the 17 bits, wait for a start edge for about 23 Te, and if
  one comes decode 9 bits and push start + data (>= 0x100); push 0 for no reply. The divider is 1, so the
  transmit lane can be released on the clock its last half bit ends."""
  p = Prog()
  p.set("pins", 0)
  p.set("pindirs", 0)
  p.label("main").pull()
  p.out("x", 16)
  p.in_("x", 16)
  p.set("x", 1)
  p.in_("x", 1)
  p.set("x", 0)
  p.lane("state", 0)
  p.mov("lsr", "none", "isr")
  p.lane("tx")
  p.wait(1, "lane", LSR_EMPTY)
  delay(p, te + 8, "y")
  p.lane("disable")
  delay(p, 12, "y")
  total = 23 * te
  reps = -(-total // 65536)
  p.set("x", reps - 1)
  p.label("w").set("t", min(total, 65535))
  p.wait(0, "pin", 0, tmo=True)
  p.jmp("to", "again")
  p.jmp("always", "got")
  p.label("again").jmp("x--", "w")
  p.set("x", 0)
  p.mov("isr", "none", "x")
  p.push()
  p.jmp("always", "main")
  p.label("got").lane("state", DALI_RX0)
  p.lane("clrcnt")
  p.set("x", 0)
  p.mov("lsr", "none", "x")
  p.lane("rx")
  p.wait(1, "lane", CNT_HIT)
  p.mov("isr", "none", "lsr")
  p.push()
  p.lane("disable")
  delay(p, (DALI_SETTLE + 5) * te, "y")
  p.jmp("always", "main")
  return p.words()


def manchester_halves(bits):
  """Half-bit levels of Manchester bits (first half low for a 1)."""
  out = []
  for b in bits:
    out += [1 - b, b]
  return out


class DaliBus:
  """Wired-AND bus on uio[0] with a pull-up: the master pulls it low through its output enable and one slave
  replies. The slave watches the master's start edge; replies[k] = (delay in Te after the end of forward frame
  k, data byte) or None for no reply."""

  def __init__(self, rig, te, replies):
    self.te, self.replies = te, list(replies)
    self.frame_t0 = None
    self.k = 0
    self.reply_t0 = None
    self.reply_levels = []
    self.starts = []
    rig.drive_uio(0, 1)
    rig.devices.append(self)

  def step(self, rig):
    te, t = self.te, rig.t
    master_low = bool(rig.uio_oe & 1) and not rig.uio_out & 1
    if self.frame_t0 is None and master_low and (not self.starts or t > self.starts[-1] + 40 * te):
      self.frame_t0 = t
      self.starts.append(t)
      rep = self.replies[self.k] if self.k < len(self.replies) else None
      self.k += 1
      if rep is not None:
        delay_te, data = rep
        self.reply_t0 = t + (2 * DALI_FWD_BITS + delay_te) * te
        self.reply_levels = manchester_halves([1] + bits_msb(data, 8))
    if self.frame_t0 is not None and t >= self.frame_t0 + 2 * DALI_FWD_BITS * te:
      self.frame_t0 = None
    slave = 1
    if self.reply_t0 is not None and t >= self.reply_t0:
      i = (t - self.reply_t0) // te
      if i < len(self.reply_levels):
        slave = self.reply_levels[i]
      else:
        self.reply_t0 = None
    rig.drive_uio(0, 0 if master_low or not slave else 1)


def dali_decode_forward(trace, te):
  """Forward frames from the master's pad: each starts with a falling edge after at least 3 Te of idle; every edge
  lies on the half-bit grid; halves are paired into bits. Returns [(start index, bits, last edge index)]."""
  ed = level_edges(od_levels(trace, 0))
  frames, cur = [], []
  for i, (t, v) in enumerate(ed):
    if cur and t - cur[-1][0] > 3 * te:
      frames.append(cur)
      cur = []
    if not cur and v == 1:
      continue
    cur.append((t, v))
  if cur:
    frames.append(cur)
  out = []
  for fr in frames:
    t0 = fr[0][0]
    for t, _ in fr:
      assert abs((t - t0) - round((t - t0) / te) * te) <= 1, ("edge off the half-bit grid", t - t0, te)
    def level(k):
      lv = 1
      for t, v in fr:
        if t <= t0 + k * te + te // 2:
          lv = v
      return lv
    halves = [level(k) for k in range(2 * DALI_FWD_BITS)]
    bits = []
    for a, b in zip(halves[::2], halves[1::2]):
      assert a != b, "Manchester violation in a forward frame"
      bits.append(b)
    out.append((t0, bits, fr[-1][0]))
  return out


DALI_EXCHANGES = ((0xA3, 0x1F, (7, 0x5A)),)
DALI_EXCHANGES_FAST = ((0x01, 0x00, (22, 0xFF)), (0xFE, 0x80, None), (0x07, 0x93, (10, 0x00)), (0xA5, 0x5A, (7, 0xA5)))


async def scn_dali(rig, te=DALI_TE, exchanges=DALI_EXCHANGES):
  """Forward frames from the TX FIFO with the master's lane in Manchester transmit, replies from a slave at the
  earliest and latest allowed delay, and an exchange without a reply. Checked: every edge on the half-bit
  grid, the stop idle, the 22 Te spacing between a frame and the next forward frame, and the pushed words."""
  code = dali_code(te)
  await rig.owner(7, 0, 0)
  await rig.insel(0, 0, 5)
  await lane_setup(rig, 0, code.tx.table, code.outmap, p=te, s=te // 2, sync=(SYNC_HARD, EDGE_EITHER, 1), k=DALI_BACK_BITS,
                   lsr_t=17, lsb_first=False)
  await rig.lane_cfg(0, LANE_OUTMAP, DALI_OUTMAP)
  await rig.engine_cfg(0, 1, SHIFTCFG_DALI)
  await rig.load(0, dali_prog(te))
  bus = DaliBus(rig, te, [e[2] for e in exchanges])
  words = [(a << 8) | d for a, d, _ in exchanges]
  for w in words[:rig.fifo_depth]:
    await rig.tx_put(0, w)
  await rig.start(0)
  for w in words[rig.fifo_depth:]:
    await rig.cycle(40 * te)
    await rig.tx_put(0, w)
  got = []
  per = (2 * DALI_FWD_BITS + DALI_REPLY_MAX + 2 * DALI_BACK_BITS + DALI_SETTLE + 12) * te
  for _ in range(len(exchanges) * per // (10 * te) + 4):
    await rig.cycle(10 * te)
    got += await rig.rx_drain(0)
    if len(got) == len(exchanges):
      break
  assert len(got) == len(exchanges), got
  want = [0 if rep is None else 0x100 | rep[1] for _, _, rep in exchanges]
  assert got == want, [hex(g) for g in got]
  fwd = dali_decode_forward(rig.trace, te)
  assert len(fwd) == len(exchanges), len(fwd)
  prev_end = None
  for (t0, bits, last), (a, d, rep) in zip(fwd, exchanges):
    value = sum(b << (16 - i) for i, b in enumerate(bits))
    assert value == (1 << 16) | (a << 8) | d, hex(value)
    assert last <= t0 + 2 * DALI_FWD_BITS * te + 1, (last - t0) / te
    if prev_end is not None:
      assert t0 - prev_end >= DALI_SETTLE * te, (t0 - prev_end) / te
    prev_end = t0 + 2 * DALI_FWD_BITS * te + (0 if rep is None else (rep[0] + 2 * DALI_BACK_BITS) * te)
  assert await rig.err() == 0
  return {"forward": [(a, d) for a, d, _ in exchanges], "replies": got}


# ---- Wiegand 26-bit (SIA AC-01 interface, H10301 format) ------------------------------------------------------
# D0 and D1 idle high; a 0 is a low pulse on D0 and a 1 a low pulse on D1, 20 to 100 us wide, at least 200 us
# apart. 26 bits: an even parity bit over the next 12 bits, 24 data bits (8-bit facility code, 16-bit card
# number), an odd parity bit over the last 12 data bits. Open drain on uio[0] (D0) and uio[1] (D1).

WG_US = CLOCKS_PER_US
WG_PULSE_MIN, WG_PULSE_MAX, WG_PERIOD_MIN = 20, 100, 200  # us
SHIFTCFG_WG = 24 | (1 << 5) | (1 << 13)  # OSR threshold 24, OSR and ISR shift left
SHIFTCFG_WG_RX = (1 << 5) | (1 << 13)


def wiegand_bits(facility, card, bad_even=False, bad_odd=False):
  data = bits_msb(facility, 8) + bits_msb(card, 16)
  even = sum(data[:12]) % 2 ^ int(bad_even)
  odd = 1 - sum(data[12:]) % 2 ^ int(bad_odd)
  return [even] + data + [odd]


def pulse_for(p, dst, imm, ticks, reg):
  p.set(dst, imm)
  if ticks > 1:
    delay(p, ticks - 1, reg)


def wg_bit(p, tag, w, period, fetch, finish_one, finish_zero):
  """The jump on the bit in X, a pulse of w ticks on D1 (bit 1) or D0 (bit 0), and a gap that makes the bit last
  `period` ticks. fetch is (emit, ticks); finish_one and finish_zero are (emit, ticks) for what follows on each path."""
  p.label("b" + tag).jmp("!x", "z" + tag)
  for pin, (finish, ticks) in ((2, finish_one), (1, finish_zero)):
    if pin == 1:
      p.label("z" + tag)
    pulse_for(p, "pindirs", pin, w, "y")
    pulse_for(p, "pindirs", 0, period - w - 1 - fetch[1] - ticks, "y")
    fetch[0](p)
    finish(p)


def wiegand_tx_prog(w=50, period=400):
  """Divider 60: a tick is 1 us. FIFO word: the 24 data bits in 31:8 and, in bit 7, a flag that inverts the odd
  parity bit. The even parity bit is the checksum of the first 12 bits, and the odd parity bit the complement
  of the checksum of the last 12 bits, both from the lane's 1-bit CRC register (the XOR) fed 12 bits at a
  time. Bits are sent from OSR; the loop ends when OSR has shifted out all 24 data bits."""
  p = Prog()
  p.set("pins", 0)
  p.set("pindirs", 0)
  p.lane("crcon")
  p.lane("tx")
  p.label("main").pull()
  p.mov("isr", "none", "osr")
  p.out("null", 24)
  p.out("y", 1)
  p.mov("osr", "none", "isr")
  p.lane("clrcrc")
  p.mov("lsr", "none", "osr")
  p.wait(1, "lane", LSR_EMPTY)
  p.mov("t", "none", "crc")
  p.out("null", 12)
  p.lane("clrcrc")
  p.mov("lsr", "none", "osr")
  p.wait(1, "lane", LSR_EMPTY)
  p.mov("osr", "none", "isr")
  p.jmp("!y", "plain")
  p.mov("x", "none", "crc")
  p.jmp("always", "join")
  p.label("plain").mov("x", "invert", "crc")
  p.label("join").in_("null", 32)
  p.in_("x", 1)
  p.mov("x", "none", "t")
  # bits 1 to 24: each iteration sends X and fetches the next data bit; the exit paths cost one tick on both sides
  wg_bit(p, "l", w, period, (lambda q: q.out("x", 1), 1),
         (lambda q: (q.jmp("!osre", "bl"), q.jmp("always", "bc")), 1),
         (lambda q: (q.jmp("!osre", "bl"), q.set("t", 0)), 1))
  wg_bit(p, "c", w, period, (lambda q: q.mov("x", "none", "isr"), 1),
         (lambda q: q.jmp("always", "bp"), 1), (lambda q: None, 0))
  wg_bit(p, "p", w, period, (lambda q: q.set("t", 0), 1),
         (lambda q: q.jmp("always", "main"), 1), (lambda q: q.jmp("always", "main"), 1))
  return p.words()


def wiegand_decode(trace, d0=0, d1=1):
  """Receiver written from the interface description: pulses on D0 and D1 (never together), widths in us,
  start-to-start intervals in us; every 26 pulses are a frame. Returns frames as dicts."""
  lv = [od_levels(trace, d0), od_levels(trace, d1)]
  pulses = []
  for line in (0, 1):
    ed = level_edges(lv[line])
    for (t0, v0), (t1, v1) in zip(ed[::2], ed[1::2]):
      assert v0 == 0 and v1 == 1
      pulses.append((t0, (t1 - t0) // WG_US, line))
  pulses.sort()
  for a, b in zip(pulses, pulses[1:]):
    assert b[0] >= a[0] + a[1] * WG_US, "D0 and D1 pulses overlap"
  assert len(pulses) % 26 == 0, len(pulses)
  frames = [pulses[i:i + 26] for i in range(0, len(pulses), 26)]
  out = []
  for fr in frames:
    bits = [pl[2] for pl in fr]
    widths = {pl[1] for pl in fr}
    periods = [(b[0] - a[0]) // WG_US for a, b in zip(fr, fr[1:])]  # within the frame
    assert all(WG_PULSE_MIN <= x <= WG_PULSE_MAX for x in widths), widths
    assert min(periods) >= WG_PERIOD_MIN, min(periods)
    out.append({"bits": bits, "widths": sorted(widths), "min_period": min(periods), "max_period": max(periods)})
  return out


def wiegand_fields(bits):
  data = bits[1:25]
  return {"facility": sum(b << (7 - i) for i, b in enumerate(data[:8])), "card": sum(b << (15 - i) for i, b in enumerate(data[8:])),
          "even_ok": sum(bits[:13]) % 2 == 0, "odd_ok": sum(bits[13:]) % 2 == 1}


WG_FRAMES_TX = (
  (0x12, 0x3456, False, 50, 400),
  (0xFF, 0xFFFF, False, 20, 200),
  (0x00, 0x0000, True, 20, 200),
)


async def scn_wiegand_tx(rig, frames=WG_FRAMES_TX):
  """26-bit frames on D0 and D1 (open drain). Frames are (facility, card, odd parity error, pulse us, period us);
  the lane's CRC register makes the parity bits. The second and third frames run at the minimum pulse width
  and the minimum bit interval."""
  code = lct.nrz()
  await rig.owner(7, 0, 0)
  await rig.owner(8, 0, 1)
  await lane_setup(rig, 0, code.tx.table, code.outmap, p=1, lsr_t=12, lsb_first=False, crc=(1, 1), pin_a=6, pin_b=7)
  await rig.engine_cfg(0, WG_US, SHIFTCFG_WG)
  timings = {(f[3], f[4]) for f in frames}
  assert len(timings) == 1, "one firmware image carries one timing; run each timing as its own scenario"
  (w, per), = timings
  await rig.load(0, wiegand_tx_prog(w, per))
  for fac, card, bad, _, _ in frames[:rig.fifo_depth]:
    await rig.tx_put(0, (fac << 24) | (card << 8) | (int(bad) << 7))
  await rig.start(0)
  await rig.cycle(WG_US * (26 * per + 400) * len(frames) + 20000)
  got = wiegand_decode(rig.trace)
  assert len(got) == len(frames), len(got)
  res = []
  for g, (fac, card, bad, _, _) in zip(got, frames):
    f = wiegand_fields(g["bits"])
    assert g["bits"] == wiegand_bits(fac, card, bad_odd=bad), g["bits"]
    assert (f["facility"], f["card"], f["even_ok"], f["odd_ok"]) == (fac, card, True, not bad)
    assert g["widths"] == [w] and g["min_period"] >= per, g
    res.append((f["facility"], f["card"], f["even_ok"], f["odd_ok"], g["widths"], g["min_period"], g["max_period"]))
  assert await rig.err() == 0
  return {"frames": res}


def wiegand_rx_prog():
  """Divider 60. D0 and D1 are logical inputs 0 and 1. Each pulse shifts one bit into ISR (left); after 26 bits the
  frame (bit 25 first received) is pushed, then a word 2 * (even check) + (odd check): the lane's 1-bit CRC
  register over the first 13 bits (parity bit included) is 0 for even parity, and over the last 13 it is 1 for
  odd parity, so a good frame reads 1."""
  p = Prog()
  p.lane("crcon")
  p.lane("tx")
  p.label("main").set("y", 25)
  p.label("poll").jmp("pin", "c1", pin=0)
  p.set("x", 0)
  p.jmp("always", "got")
  p.label("c1").jmp("pin", "poll", pin=1)
  p.set("x", 1)
  p.label("got").in_("x", 1)
  p.wait(1, "pin", 0)
  p.wait(1, "pin", 1)
  p.jmp("y--", "poll")
  p.mov("osr", "none", "isr")
  p.push()
  p.out("null", 6)
  p.lane("clrcrc")
  p.mov("lsr", "none", "osr")
  p.wait(1, "lane", LSR_EMPTY)
  p.mov("x", "none", "crc")
  p.out("null", 13)
  p.lane("clrcrc")
  p.mov("lsr", "none", "osr")
  p.wait(1, "lane", LSR_EMPTY)
  p.mov("y", "none", "crc")
  p.in_("null", 32)
  p.in_("x", 1)
  p.in_("y", 1)
  p.push()
  p.jmp("always", "main")
  return p.words()


def wiegand_segments(bits, w, period, lead=20):
  """(level of D0, level of D1, clocks) per segment for a frame."""
  segs = [(1, 1, lead * WG_US)]
  for b in bits:
    segs += [(1, 0, w * WG_US) if b else (0, 1, w * WG_US), (1, 1, (period - w) * WG_US)]
  return segs


class WiegandSource:
  def __init__(self, rig, segs):
    self.segs, self.t0 = segs, None
    self.ends, total = [], 0
    for *_, d in segs:
      total += d
      self.ends.append(total)
    self.k = 0
    rig.drive_uio(0, 1)
    rig.drive_uio(1, 1)
    rig.devices.append(self)

  def begin(self, rig):
    self.t0 = rig.t

  @property
  def length(self):
    return self.ends[-1]

  def step(self, rig):
    if self.t0 is None:
      return
    el = rig.t - self.t0
    while self.k < len(self.segs) - 1 and el >= self.ends[self.k]:
      self.k += 1
    rig.drive_uio(0, self.segs[self.k][0])
    rig.drive_uio(1, self.segs[self.k][1])


WG_FRAMES_RX = (
  (0xA5, 0x5AC3, False, False),
  (0x00, 0x0001, True, False),
  (0xFF, 0xFFFE, False, True),
)


async def scn_wiegand_rx(rig, frames=WG_FRAMES_RX, w=20, period=200):
  """26-bit frames on uio_in[0] (D0) and uio_in[1] (D1), at the minimum pulse width and bit interval, with a wrong
  even parity bit and a wrong odd parity bit. The firmware pushes each frame and its two parity checks."""
  code = lct.nrz()
  await rig.insel(0, 0, 5)
  await rig.insel(0, 1, 6)
  await lane_setup(rig, 0, code.tx.table, code.outmap, p=1, lsr_t=13, lsb_first=False, crc=(1, 1), pin_a=6, pin_b=7)
  await rig.engine_cfg(0, WG_US, SHIFTCFG_WG_RX)
  await rig.load(0, wiegand_rx_prog())
  segs = []
  for fac, card, be, bo in frames:
    segs += wiegand_segments(wiegand_bits(fac, card, be, bo), w, period)
  src = WiegandSource(rig, segs)
  await rig.start(0)
  src.begin(rig)
  words = []
  for _ in range(src.length // 20000 + 3):
    await rig.cycle(20000)
    words += await rig.rx_drain(0)
  want = []
  for fac, card, be, bo in frames:
    bits = wiegand_bits(fac, card, be, bo)
    want += [sum(b << (25 - i) for i, b in enumerate(bits)), (int(be) << 1) | int(not bo)]
  assert words == want, [hex(x) for x in words]
  assert await rig.err() == 0
  return {"words": words}


# ---- I2S transmitter (Philips I2S bus specification, revised June 5, 1996) -----------------------------------
# Serial data changes on the falling edge of the bit clock and is sampled on the rising edge; the word select
# (WS) is low for the left channel and changes one bit clock before the most significant bit; words are sent
# most significant bit first. Here: BCLK 3 MHz (20 clocks), 16-bit words, 32 bit clocks per frame (93.75 kHz).
# Logical pins: 0 BCLK, 1 WS, 2 SD.

I2S_BCLK = 20
SHIFTCFG_I2S = (1 << 5) | (1 << 6)  # OSR shifts left, autopull at 32


def i2s_prog():
  """Each bit clock is a block of 20 ticks (divider 1) that sets the pins low, then high, and fetches the next
  bit. X counts the bit clocks of a half frame: bit clocks 0 to 14 run in the normal blocks, and the last bit
  clock of the half frame is a boundary block that also switches WS. One FIFO word is a frame, left word in the
  upper half. When the FIFO runs dry the autopulling OUT stalls in the last bit clock, leaving BCLK high."""
  p = Prog()

  def low(ws, b):
    return (b << 2) | (ws << 1)

  def boundary(ws, b, tag):
    nws = 1 - ws
    p.label("bd%d%d%s" % (ws, b, tag)).set("pins", low(nws, b), delay=9)
    p.set("pins", low(nws, b) | 1, delay=5)
    p.set("x", 14)
    p.out("y", 1)
    p.jmp("!y", "zb%d%d%s" % (ws, b, tag))
    p.jmp("always", "n%d1" % nws)
    p.label("zb%d%d%s" % (ws, b, tag)).jmp("always", "n%d0" % nws)

  p.set("pins", low(1, 0) | 1, delay=8)
  p.jmp("always", "bd10in")
  boundary(1, 0, "in")
  for ws in (0, 1):
    for b in (0, 1):
      p.label("n%d%d" % (ws, b)).set("pins", low(ws, b), delay=9)
      p.set("pins", low(ws, b) | 1, delay=6)
      p.out("y", 1)
      p.jmp("!y", "z%d%d" % (ws, b))
      p.jmp("x--", "n%d1" % ws)
      boundary(ws, 1, "a%d" % b)
      p.label("z%d%d" % (ws, b)).jmp("x--", "n%d0" % ws)
      boundary(ws, 0, "a%d" % b)
  return p.words()


def i2s_decode(trace):
  """Receiver written from the I2S specification: SD and WS are taken at each rising edge of BCLK; WS first seen
  changed at rising edge r means the word's MSB is at edge r + 1. Also checks that SD and WS change only
  at falling BCLK edges. Returns (words with their channel, BCLK period set, errors)."""
  lv = [[(uo >> k) & 1 for uo, _, _ in trace] for k in range(3)]
  bclk, ws, sd = lv
  rises = [i for i in range(1, len(bclk)) if bclk[i] and not bclk[i - 1]]
  falls = [i for i in range(1, len(bclk)) if not bclk[i] and bclk[i - 1]]
  periods = {b - a for a, b in zip(rises, rises[1:])}
  fall_set = set(falls)
  start = next(i for i in range(len(bclk)) if bclk[i] or ws[i] or sd[i])
  for sig in (ws, sd):
    for i in range(1, len(sig)):
      if sig[i] != sig[i - 1]:
        assert any(abs(i - f) <= 1 for f in fall_set) or i <= start + 2, "signal changes away from a falling BCLK edge at %d" % i
  samples = [(ws[r], sd[r]) for r in rises]
  words, i = [], 1
  while i < len(samples):
    if samples[i][0] != samples[i - 1][0] and i + 16 < len(samples):
      bits = [s for _, s in samples[i + 1:i + 17]]
      assert len({w for w, _ in samples[i + 1:i + 16]}) == 1
      words.append((samples[i][0], sum(b << (15 - j) for j, b in enumerate(bits))))
      i += 16
    else:
      i += 1
  return words, periods


I2S_FRAMES = ((0x8001, 0x7FFE), (0x0000, 0xFFFF), (0xA55A, 0x5AA5), (0x0001, 0x8000))


async def scn_i2s_tx(rig, frames=I2S_FRAMES):
  """16-bit stereo frames from the TX FIFO on uo_out[0:3] (BCLK, WS, SD), including words with the MSB and LSB set
  alone, checked against the I2S timing relations by the independent receiver."""
  for pad, lp in ((0, 0), (1, 1), (2, 2)):
    await rig.owner(pad, 0, lp)
  await rig.engine_cfg(0, 1, SHIFTCFG_I2S)
  await rig.load(0, i2s_prog())
  for left, right in frames[:rig.fifo_depth]:
    await rig.tx_put(0, (left << 16) | right)
  await rig.start(0)
  await rig.cycle(I2S_BCLK * 32 * len(frames) + 400)
  words, periods = i2s_decode(rig.trace)
  want = []
  for left, right in frames:
    want += [(0, left), (1, right)]
  assert words == want, words
  assert periods == {I2S_BCLK}, periods
  assert await rig.err() == 0
  return {"words": words}


# ---- Differential Manchester (IEEE 802.5 token ring symbol coding) ------------------------------------------
# Every bit has a transition in the middle; a 0 also has one at the start of the bit and a 1 has none. The
# delimiters use two code violation symbols with no mid-bit transition: J repeats the level of the preceding
# half bit, K is the opposite. Frame here: starting delimiter J K 0 J K 0 0 0, 16 data bits, ending delimiter
# J K 1 J K 1 I E (I = E = 0), then a final J or K that leaves the line high. The line is open drain (symbol 1
# pulls low), idle high, 100 clocks per half bit.

DM_P = 100
DM_HOLD1, DM_HOLD2 = 4, 6  # transmit hold states, plus the level
SHIFTCFG_DM_TX = 1 << 5
DM_OUTMAP = DALI_OUTMAP
DM_SD = "JK0JK000"
DM_ED = "JK1JK100"
DM_START_TX, DM_START_RX = 2, 1  # line level 1, first half of a bit


def dm_tx_table():
  """Transmit: state = 2 * level + half for bits (the first half toggles the level for a 0, the second half
  always toggles it), and hold states 4 + c, 6 + c that send two half bits at level c without consuming a bit
  (J and K); the engine selects them with LANE state, and the second ends with the event flag."""
  def rule(state, s2, s1, b):
    if state < 4:
      level, half = state >> 1, state & 1
      if half == 0:
        f = level ^ (1 - b)
        return 2 * f + 1, 1 - f, 0
      return 2 * (1 - level), level, 1
    if state < DM_HOLD2:
      c = state - DM_HOLD1
      return DM_HOLD2 + c, 1 - c, 0
    c = state - DM_HOLD2
    return 2 * c, 1 - c, 0, CNT_HOLD, 1
  return build(8, rule)


def dm_rx_table():
  """Receive: states 0, 1 are the line level at the start of a bit; states 2 + 2 * f + b hold the first half level
  f and the bit b read from the start transition. A missing mid-bit transition is a violation (J or K): event,
  nothing decoded. A decoded bit increments the counter."""
  def rule(state, s2, s1, a):
    if state < 2:
      return 2 + 2 * a + (1 if a == state else 0), 0, 0
    f, b = (state - 2) >> 1, (state - 2) & 1
    if a != f:
      return a, b, 1, CNT_INC
    return a, 0, 0, CNT_HOLD, 1
  return build(6, rule)


def dm_code(p=DM_P):
  return Code("diff_manchester", Side(dm_tx_table(), DM_START_TX, states=8), Side(dm_rx_table(), DM_START_RX, states=8),
              outmap=[(1, 0), (0, 0), (1, 0), (1, 0)], symbol_cycles=p,
              note="IEEE 802.5 differential Manchester, open drain, hold states for J and K outside the round trip")


def dm_violation_check():
  """J and K from the hold states, then a 0 and a 1 after each, decoded by the receive table from every start
  level: events on J and K only, the right bits after them, and the line level after each symbol."""
  tx, rx = dm_tx_table(), dm_rx_table()
  n = 0
  for level in (0, 1):
    for kind in "JK":
      c = level if kind == "J" else 1 - level
      state, line = DM_HOLD1 + c, []
      for _ in range(2):
        nxt, sym, adv, _, ev = lct.unpack(tx[state << 3])
        assert adv == 0
        line.append(1 - sym)
        state = nxt
      assert line == [c, c] and state == 2 * c
      rstate, events, bits = level, 0, []
      for a in line:
        nxt, sym, adv, _, ev = lct.unpack(rx[(rstate << 3) | a])
        events += ev
        if adv:
          bits.append(sym)
        rstate = nxt
      assert events == 1 and bits == [] and rstate == c, (level, kind, events, bits, rstate)
      n += 1
  return n


def dm_symbols(cells, start_level=1):
  """Symbols from half-bit levels, as 802.5 defines them: with the preceding level L, equal halves are J (equal
  to L) or K; unequal halves are a bit, 1 when the first half equals L."""
  out, last = [], start_level
  for a, b in zip(cells[::2], cells[1::2]):
    if a == b:
      out.append("J" if a == last else "K")
    else:
      out.append("1" if a == last else "0")
    last = b
  return "".join(out)


def dm_tx_prog(p=DM_P):
  prog = Prog()
  prog.set("pins", 0)
  prog.set("pindirs", 0)

  def hold(kind):
    prog.mov("x", "none", "lstate")
    j = len(prog.items)
    prog.jmp("!x", "h0_%d" % j)
    prog.lane("state", DM_HOLD1 + (1 if kind == "J" else 0))
    prog.jmp("always", "h1_%d" % j)
    prog.label("h0_%d" % j).lane("state", DM_HOLD1 + (0 if kind == "J" else 1))
    prog.label("h1_%d" % j).wait(1, "lane", EVENT)
    prog.lane("clrevent")

  def bit(b):
    prog.set("x", b)
    prog.mov("lsr", "none", "x")
    prog.wait(1, "lane", LSR_EMPTY)

  def symbols(seq):
    for ch in seq:
      if ch in "JK":
        hold(ch)
      else:
        bit(int(ch))

  prog.label("main").pull()
  prog.lane("state", DM_START_TX)
  prog.lane("clrevent")
  prog.lane("tx")
  symbols(DM_SD)
  prog.set("y", 15)
  prog.label("data").out("x", 1)
  prog.mov("lsr", "none", "x")
  prog.wait(1, "lane", LSR_EMPTY)
  prog.jmp("y--", "data")
  symbols(DM_ED)
  prog.lane("state", DM_HOLD1 + 1)
  prog.wait(1, "lane", EVENT)
  prog.lane("clrevent")
  prog.lane("disable")
  prog.jmp("always", "main")
  return prog.words()


def dm_rx_prog():
  """Receiver: arm on the first falling edge (the K of the starting delimiter), decode 24 bits (4 from the
  starting delimiter's zeros, 16 data, the 1 1 I E of the ending delimiter), push them and the event flag."""
  prog = Prog()
  prog.label("main").lane("clrcnt")
  prog.lane("clrevent")
  prog.lane("state", DM_START_RX)
  prog.set("x", 0)
  prog.mov("lsr", "none", "x")
  prog.wait(1, "pin", 0)
  prog.wait(0, "pin", 0)
  prog.lane("rx")
  prog.wait(1, "lane", CNT_HIT)
  prog.mov("isr", "none", "lsr")
  prog.push()
  prog.lane("disable")
  prog.jmp("event", "ev1")
  prog.set("x", 0)
  prog.jmp("always", "pe")
  prog.label("ev1").set("x", 1)
  prog.label("pe").mov("isr", "none", "x")
  prog.push()
  prog.jmp("always", "main")
  return prog.words()


class Loopback:
  """Open-drain pad uio[0] of the transmitting engine fed back to ui_in[3] (the line has a pull-up)."""

  def __init__(self, rig):
    rig.drive_ui(3, 1)
    rig.devices.append(self)

  def step(self, rig):
    low = bool(rig.uio_oe & 1) and not rig.uio_out & 1
    rig.drive_ui(3, 0 if low else 1)


DM_FRAMES = (0xA5C3, 0x0000, 0xFFFF, 0x8001)


async def scn_diffmanchester(rig, frames=DM_FRAMES, p=DM_P):
  """Engine 0's lane sends frames (delimiters with violation symbols, 16 data bits) and engine 1's lane receives
  them from the pad through a loopback. Checked: the transmitted symbol sequence by an independent parser, the
  decoded words, and the violation events."""
  code = dm_code(p)
  await rig.owner(7, 0, 0)
  await rig.insel(1, 0, 0)
  await lane_setup(rig, 0, dm_tx_table(), code.outmap, p=p, lsr_t=1)
  await rig.lane_cfg(0, LANE_OUTMAP, DM_OUTMAP)
  await lane_setup(rig, 1, dm_rx_table(), code.outmap, p=p, s=p // 2, sync=(SYNC_HARD, EDGE_EITHER, 1), k=24,
                   lsr_t=32, lsb_first=False)
  await rig.engine_cfg(0, 1, SHIFTCFG_DM_TX)
  await rig.engine_cfg(1, 1, 0)
  await rig.load(0, dm_tx_prog(p))
  await rig.load(1, dm_rx_prog())
  Loopback(rig)
  for f in frames[:rig.fifo_depth]:
    await rig.tx_put(0, f << 16)
  await rig.start(1)
  await rig.start(0)
  words = []
  for _ in range(len(frames) * 4 + 4):
    await rig.cycle(18 * p)
    words += await rig.rx_drain(1)
  want = []
  for f in frames:
    want += [(f << 4) | 0b1100, 1]
  assert words == want, [hex(w) for w in words]
  levels = od_levels(rig.trace, 0)
  ed = level_edges(levels)
  frame_starts, prev = [], None
  for t, v in ed:
    if (prev is None or t - prev > 4 * p) and v == 0:
      frame_starts.append(t - 2 * p)
    prev = t
  assert len(frame_starts) == len(frames), frame_starts
  for t0, f in zip(frame_starts, frames):
    cells = [levels[t0 + k * p + p // 2] for k in range(2 * 33)]
    sym = dm_symbols(cells)
    data = "".join(str((f >> i) & 1) for i in range(15, -1, -1))
    assert sym[:8] == DM_SD and sym[8:24] == data and sym[24:32] == DM_ED and sym[32] in "JK", (sym, DM_SD + data + DM_ED)
    assert cells[-1] == 1
  assert await rig.err() == 0
  return {"words": words}


# ---- S/PDIF receiver -----------------------------------------------------------------------------------------
# No lane is used for the line decode: a biphase mark stream can only be aligned to the bit boundaries by its
# preambles, and the table cannot tell the leading run of three equal cells from the trailing run of B and M.
# The firmware classifies each interval between edges as 1, 2, or 3 cells (WAIT with timeouts), tracks the
# half-bit phase in its program counter, finds a preamble by its run lengths (B: 3 1 1 3, M: 3 3 1 1, W: 3 2 1 2),
# and shifts the 28 bits of a subframe into the ISR. The lane's 1-bit CRC register accumulates the parity.

SPDIF_RX_T0, SPDIF_RX_T1 = 9, 7
SPDIF_TYPE = {"B": 0, "M": 1, "W": 2}


def spdif_rx_prog(t0=SPDIF_RX_T0, t1=SPDIF_RX_T1):
  """One word per subframe: the 28 bits received in bits 27:0 (audio LSB first, then V, U, C, P), the preamble
  type in bits 29:28 (B 0, M 1, W 2), and in bit 30 the XOR of the 28 bits (0 for even parity)."""
  p = Prog()

  def go(label):
    return lambda: p.jmp("always", label)

  def block(name, v, c1, c2, c3):
    """Entered just after an edge to level v: measure the interval to the next edge. c1 and c2 emit the code for an
    interval of 1 and 2 cells; c3 is the label for 3 or more."""
    pol = 1 - v
    if name[:2] in ("H0", "H1", "P0", "P1", "M1"):
      p.label(name + "w").wait(v, "pin", 0)
    p.label(name).set("t", t0)
    p.wait(pol, "pin", 0, tmo=True)
    p.jmp("to", name + "s")
    c1()
    p.label(name + "s").set("t", t1)
    p.wait(pol, "pin", 0, tmo=True)
    p.jmp("to", c3 + "w")
    c2()

  p.lane("crcon")
  p.lane("tx")
  p.jmp("pin", "high")
  p.wait(1, "pin", 0)
  p.jmp("always", "H1")
  p.label("high").wait(0, "pin", 0)
  for v in (0, 1):
    w = 1 - v
    block("H%d" % v, v, go("H%d" % w), go("H%d" % w), "P%d" % w)
    block("P%d" % v, v, go("B1%d" % w), go("W1%d" % w), "M1%d" % w)
    block("B1%d" % v, v, go("B2%d" % w), go("H%d" % w), "H%d" % w)
    block("B2%d" % v, v, go("H%d" % w), go("H%d" % w), "SB%d" % w)
    block("M1%d" % v, v, go("M2%d" % w), go("H%d" % w), "H%d" % w)
    block("M2%d" % v, v, go("SM%d" % w), go("H%d" % w), "H%d" % w)
    block("W1%d" % v, v, go("W2%d" % w), go("H%d" % w), "H%d" % w)
    block("W2%d" % v, v, go("H%d" % w), go("SW%d" % w), "H%d" % w)
    for kind in "BMW":
      p.label("S%s%dw" % (kind, v)).wait(v, "pin", 0)
      p.label("S%s%d" % (kind, v)).set("x", SPDIF_TYPE[kind])
      p.mov("osr", "none", "x")
      p.set("y", 27)
      p.jmp("always", "D%d0" % v)
  for v in (0, 1):
    w = 1 - v
    block("D%d0" % v, v, go("D%d1" % w), go("X0%d" % w), "H%d" % w)
    block("D%d1" % v, v, go("X1%d" % w), go("H%d" % w), "H%d" % w)
    for b in (0, 1):
      p.label("X%d%d" % (b, v)).set("x", b)
      p.in_("x", 1)
      p.mov("lsr", "none", "x")
      p.jmp("y--", "D%d0" % v)
      p.jmp("always", "F%d" % v)
    p.label("F%d" % v).mov("x", "none", "crc")
    p.jmp("!x", "c0%d" % v)
    p.mov("x", "none", "osr")
    p.add("x", 4)
    p.jmp("always", "c1%d" % v)
    p.label("c0%d" % v).mov("x", "none", "osr")
    p.label("c1%d" % v).in_("x", 4)
    p.push()
    p.lane("clrcrc")
    p.wait(1 - v, "pin", 0)
    p.jmp("always", "P%d" % (1 - v))
  return p.words()


def spdif_encode(subframes):
  """Cells of subframes as IEC 60958-1 defines them (independent of the firmware): preamble (inverted after a
  1), then per slot a transition at the start and, for a 1, one in the middle. Each subframe is
  (preamble, audio, v, u, c, wrong parity)."""
  cells, prev = [], 0
  for name, audio, v, u, c, wrong in subframes:
    bits = bits_lsb(audio, 24) + [v, u, c]
    bits.append(sum(bits) % 2 ^ int(wrong))
    cells += [int(x) ^ prev for x in SPDIF_PREAMBLE[name]]
    last = cells[-1]
    for b in bits:
      first = 1 - last
      cells += [first, first ^ b]
      last = first ^ b
    prev = last
  return cells


SPDIF_RX_SUBFRAMES = (
  ("B", 0x123456, 0, 0, 1, False),
  ("W", 0xFFFFFF, 0, 1, 1, False),
  ("M", 0x000001, 1, 0, 0, True),
  ("W", 0x800000, 0, 0, 0, False),
)


async def scn_spdif_rx(rig, subframes=SPDIF_RX_SUBFRAMES):
  """Subframes on ui_in[3] from an independent encoder, starting mid-subframe so that the receiver has to find
  a preamble first. The firmware pushes one word per subframe: the 28 bits, the preamble type, and the parity XOR.
  The host drains the RX FIFO after the stream, because its SPI port cannot pop a word per subframe."""
  await rig.insel(0, 0, 0)
  code = lct.nrz()
  await lane_setup(rig, 0, code.tx.table, code.outmap, p=1, lsr_t=1, crc=(1, 1), pin_a=6, pin_b=7)
  await rig.engine_cfg(0, 1, 0)
  await rig.load(0, spdif_rx_prog())
  stream = spdif_encode([("M", 0x2AAAAA, 0, 1, 0, False)] + list(subframes))[50:]
  stream = [stream[0]] * 30 + stream + [1 - stream[-1]]
  segs = [(c, SPDIF_P) for c in stream] + [(stream[-1], 40 * SPDIF_P)]
  src = WaveSource(rig, lambda r, v: r.drive_ui(3, v), segs)
  await rig.start(0)
  src.begin(rig)
  want = []
  for name, audio, v, u, c, wrong in subframes:
    bits = bits_lsb(audio, 24) + [v, u, c]
    bits.append(sum(bits) % 2 ^ int(wrong))
    want.append((SPDIF_TYPE[name] | (sum(bits) % 2 << 2)) << 28 | sum(b << i for i, b in enumerate(bits)))
  await rig.cycle(src.length + 400)
  words = await rig.rx_drain(0)
  assert words == want, [hex(w) for w in words]
  assert await rig.err() == 0
  return {"words": words}
