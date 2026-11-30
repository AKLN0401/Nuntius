"""SMPTE linear timecode (LTC, SMPTE ST 12-1) as firmware: the chip as a timecode generator (transmit) and as a
timecode reader (receive), at 25 and 30 frames per second.

Same structure as protocols_sbus.py: firmware, external models, scenarios. Each scenario is `async def name(rig)`
and returns a dict of observables; the RTL test requires the same dict from the ISS. The frame oracle, the frame
decoder and the line decoder are written from the description below, never from the firmware.

Source of the description: from memory of SMPTE ST 12-1 and its common summaries, not checked against the
standard document. Anything marked "recalled" is the part most likely to differ:
  frame      80 bits, transmitted bit 0 first, biphase mark coded (a transition at every cell start, one more in
             the middle of a 1 cell), 80 cells per frame time
  fields     bits 0-3 frame units, 8-9 frame tens, 16-19 seconds units, 24-26 seconds tens, 32-35 minutes units,
             40-42 minutes tens, 48-51 hours units, 56-57 hours tens (BCD, least significant bit first);
             bit 10 drop-frame flag, bit 11 colour-frame flag; user bits: eight 4-bit groups at bits 4-7, 12-15,
             20-23, 28-31, 36-39, 44-47, 52-55, 60-63
  sync       bits 64-79, sent in the order 0011 1111 1111 1101 (the word 0x3FFD written first-bit-first); it is the
             only place with twelve consecutive 1 cells and marks the frame end and the direction
  polarity   one bit chosen so that the frame holds an even number of 0 cells, which makes the sync word start
             with the same line polarity in every frame; bit 27 at 30 fps (and 24 fps), bit 59 at 25 fps (recalled)
  other      the binary group flags (bits 43 and 58 or 59, and 27 at 25 fps) are written as 0 and ignored by the
             reader; they select how the user bits are interpreted, which this design does not model
  drop frame 30 fps only: frame numbers 0 and 1 are skipped at the start of every minute except minutes 0, 10, ...
  rate       2000 bit/s at 25 fps, 2400 bit/s at 30 fps (80 bits x frame rate)
Not covered: 24 fps, 29.97 non-drop timing, reverse play, speed variation, the inter-frame vertical-interval tags.

Time scaling: the line runs 10 times faster than the standard: 20 000 bit/s (25 fps) and 24 000 bit/s (30 fps), a cell
of 3000 or 2500 clocks, so a frame takes 4 ms of chip time instead of 40 ms or 33.3 ms. Frame content is unscaled.

Choices that are this design's: the generator and reader use the engine only (no lane); a cell is classified long
(one cell) or short (half cell) by whether the next edge arrives within 0.75 cell of the previous one.
"""

from protocols import Prog
from protocols_serial import EdgeLog, Proc, level_at

DIV = 50
CELL = {25: 3000, 30: 2500}  # clocks per cell, 1/10 of the real time
SYNC_BITS = [0, 0, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 0, 1]  # bits 64..79 in transmission order
FRAME_BITS = 80
LEAD_CELLS = 20
FLUSH_CELLS = 40  # 0 cells after the last frame so that the reader's last 16-bit word completes
POLARITY_BIT = {25: 59, 30: 27}

SHIFTCFG_TX = 0x40 | 16  # OSR shifts right, autopull after 16 bits
SHIFTCFG_RX = (16 << 8) | (1 << 13) | (1 << 14)  # ISR shifts left, autopush after 16 bits


# ---- Oracles from the description --------------------------------------------------------------------

def put(frame, pos, width, value):
  assert 0 <= value < (1 << width)
  return frame | (value << pos)


def get(frame, pos, width):
  return (frame >> pos) & ((1 << width) - 1)


def fix_polarity(frame, fps):
  """Set or clear the polarity-correction bit so that the frame holds an even number of 0 bits."""
  frame &= ~(1 << POLARITY_BIT[fps])
  zeros = FRAME_BITS - bin(frame).count("1")
  return frame | ((zeros & 1) << POLARITY_BIT[fps])


def ltc_pack(h, m, s, f, fps=30, drop=False, color=False, user=0):
  """80-bit frame as an integer: bit k of the integer is bit k of the frame. user is 32 bits, group 1 in bits 3:0."""
  frame = 0
  for pos, tens_pos, tens_w, value in ((0, 8, 2, f), (16, 24, 3, s), (32, 40, 3, m), (48, 56, 2, h)):
    frame = put(frame, pos, 4, value % 10)
    frame = put(frame, tens_pos, tens_w, value // 10)
  frame |= (int(drop) << 10) | (int(color) << 11)
  for i in range(8):
    frame |= ((user >> (4 * i)) & 15) << (8 * i + 4)
  for k, bit in enumerate(SYNC_BITS):
    frame |= bit << (64 + k)
  return fix_polarity(frame, fps)


def ltc_decode(frame, fps=30):
  """Verdict on one 80-bit frame."""
  if [get(frame, 64 + k, 1) for k in range(16)] != SYNC_BITS:
    return {"status": "sync_error"}
  if (FRAME_BITS - bin(frame).count("1")) & 1:
    return {"status": "polarity_error"}
  digits = [(get(frame, 0, 4), get(frame, 8, 2)), (get(frame, 16, 4), get(frame, 24, 3)),
            (get(frame, 32, 4), get(frame, 40, 3)), (get(frame, 48, 4), get(frame, 56, 2))]
  if any(u > 9 for u, _ in digits):
    return {"status": "bcd_error"}
  f, s, m, h = (10 * t + u for u, t in digits)
  if f >= fps or s > 59 or m > 59 or h > 23:
    return {"status": "range_error"}
  drop = bool(get(frame, 10, 1))
  if drop and (fps != 30 or (s == 0 and f < 2 and m % 10 != 0)):
    return {"status": "drop_error"}
  user = sum(get(frame, 8 * i + 4, 4) << (4 * i) for i in range(8))
  return {"status": "ok", "time": (h, m, s, f), "drop": drop, "color": bool(get(frame, 11, 1)), "user": user}


def ltc_next(t, fps=30, drop=False):
  """Timecode of the following frame."""
  h, m, s, f = t
  f += 1
  if f == fps:
    f, s = 0, s + 1
    if s == 60:
      s, m = 0, m + 1
      if drop and m % 10 != 0:
        f = 2
      if m == 60:
        m, h = 0, (h + 1) % 24
  return h, m, s, f


def ltc_run(t, n, fps=30, drop=False, **kw):
  """n consecutive frames starting at timecode t."""
  out = []
  for _ in range(n):
    out.append(ltc_pack(*t, fps=fps, drop=drop, **kw))
    t = ltc_next(t, fps, drop)
  return out


def frame_bits(frame):
  return [(frame >> k) & 1 for k in range(FRAME_BITS)]


def bits_to_frame(bits):
  return sum(b << k for k, b in enumerate(bits))


def scan_frames(bits):
  """Frames (80-bit integers) ending at each sync word found in a bit stream; 64 bits must precede the sync."""
  out, i = [], 64
  while i + 16 <= len(bits):
    if bits[i:i + 16] == SYNC_BITS:
      out.append(bits_to_frame(bits[i - 64:i + 16]))
      i += 80
    else:
      i += 1
  return out


# ---- Frames used by the scenarios --------------------------------------------------------------------

START_30 = (1, 23, 59, 28)
START_25 = (10, 0, 59, 22)
FRAMES_30 = ltc_run(START_30, 3, 30, user=0x12345678)
FRAMES_25 = ltc_run(START_25, 3, 25, user=0x9ABCDEF0)
FRAMES_DROP = ltc_run((0, 9, 59, 28), 3, 30, drop=True)  # 00:09:59:28, :29, then 00:10:00:00 (minute 10 keeps frames 0 and 1)
FRAMES_DROP_SKIP = ltc_run((0, 0, 59, 29), 2, 30, drop=True)  # 00:00:59:29 then 00:01:00:02


# ---- Transmit: firmware ------------------------------------------------------------------------------
# Engine 0 at DIV 50 (60 or 50 ticks per cell). Logical pin 0 is pad 0 (uo_out[0], idle low). The host pushes the frame
# as five 16-bit words, bit 0 of each word first; the OSR autopulls every 16 bits. X holds the line level. Every cell
# toggles the level at its start, a 1 toggles it again half a cell later. Edge spacing is kept exact by the delays.

def ltc_tx_prog(cell_ticks):
  half = cell_ticks // 2
  p = Prog()
  p.set("pins", 0)
  p.set("x", 0)
  p.label("bit").out("y", 1)
  p.mov("x", "invert", "x")
  p.mov("pins", "none", "x", delay=half - 3)
  p.jmp("!y", "zero")
  p.mov("x", "invert", "x")
  p.mov("pins", "none", "x", delay=half - 4)
  p.jmp("always", "bit")
  p.label("zero").jmp("always", "bit", delay=half - 2)
  return p.words()


# ---- Receive: firmware -------------------------------------------------------------------------------
# Engine 0 at DIV 50, logical input 0 = ui_in[3]. After the first edge the program measures each interval between
# edges with the timeout: an edge within `thr` ticks of the wait start is short, otherwise long. A long interval is a 0.
# Two shorts are a 1 (Y remembers the first). Each decoded bit is shifted into the ISR, which autopushes 16 bits as one
# word, first bit in bit 15. One block per line level, since WAIT names the level it waits for.

def ltc_rx_prog(thr):
  p = Prog()
  p.set("y", 0)
  p.wait(1, "pin", 0)
  for name, pol, other in (("l", 0, "h"), ("h", 1, "l")):
    p.label(name).set("t", thr)
    p.wait(pol, "pin", 0, tmo=True)
    p.jmp("to", name + "_long")
    p.jmp("!y", name + "_first")
    p.set("y", 0)
    p.set("x", 1)
    p.in_("x", 1)
    p.jmp("always", other)
    p.label(name + "_first").set("y", 1)
    p.jmp("always", other)
    p.label(name + "_long").wait(pol, "pin", 0)
    p.set("y", 0)
    p.in_("null", 1)
    p.jmp("always", other)
  return p.words()


def rx_threshold(cell_ticks):
  """Timeout in ticks: 0.75 cell minus the 6 ticks the program spends between an edge and the next wait."""
  return cell_ticks * 3 // 4 - 6


# ---- Line models -------------------------------------------------------------------------------------

def cells_of(bits):
  """Levels at the start of each half cell for a bit list, line idle low before the first cell."""
  out, level = [], 0
  for b in bits:
    level ^= 1
    out.append(level)
    if b:
      level ^= 1
    out.append(level)
  return out


class LtcSource:
  """A timecode source on ui_in[3]: the biphase mark line for a bit list, then idle."""

  def __init__(self, rig, bits, cell, lead=LEAD_CELLS * 3000):
    self.levels, self.half, self.lead = cells_of(bits), cell // 2, lead
    rig.drive_ui(3, 0)
    Proc(rig, self.run(rig))

  def run(self, rig):
    yield self.lead
    for lv in self.levels:
      rig.drive_ui(3, lv)
      yield self.half


def decode_line(edges, cell, n):
  """n bits from the edge list [(time, level)]: the first edge starts the first cell. Returns (bits, ok) where ok
  is false if a cell does not start with a transition."""
  t0, bits, ok = edges[0][0], [], True
  for k in range(n):
    tk = t0 + k * cell
    before, a, b = (level_at(edges, tk - cell // 4), level_at(edges, tk + cell // 4),
                    level_at(edges, tk + 3 * cell // 4))
    ok &= (k == 0 or before != a)
    bits.append(int(a != b))
  return bits, ok


# ---- Transmit scenario -------------------------------------------------------------------------------

async def scn_ltc_tx(rig, frames=FRAMES_30, fps=30):
  """The chip as a generator: send the given frames and decode them from pad 0 with a model written from the
  description. Returns the decoded frames and the edge spacing in clocks."""
  cell = CELL[fps]
  edges = EdgeLog(rig, lambda r: r.pad_out(0))
  await rig.owner(0, 0, 0)
  await rig.engine_cfg(0, DIV, SHIFTCFG_TX)
  await rig.load(0, ltc_tx_prog(cell // DIV))
  await rig.start(0)
  pending = [(f >> (16 * i)) & 0xFFFF for f in frames for i in range(5)]
  for _ in range(len(pending) * 80 + 100):
    if not pending:
      break
    if (await rig.levels())["tx0"] < rig.fifo_depth:
      await rig.tx_put(0, pending.pop(0))
      continue
    await rig.cycle(cell * 4)
  await rig.cycle(90 * cell)
  bits, ok = decode_line(edges.edges, cell, FRAME_BITS * len(frames))
  assert ok, "cell without a start transition"
  got = [bits_to_frame(bits[i:i + FRAME_BITS]) for i in range(0, len(bits), FRAME_BITS)]
  assert got == list(frames), (got, frames)
  gaps = [t2 - t1 for (t1, _), (t2, _) in zip(edges.edges, edges.edges[1:])]
  assert await rig.err() == 0
  return {"fps": fps, "frames": [ltc_decode(f, fps) for f in got], "gaps": sorted(set(gaps)),
          "edges": len(edges.edges), "frame_time": edges.edges[-1][0] - edges.edges[0][0]}


# ---- Receive scenario --------------------------------------------------------------------------------

async def scn_ltc_rx(rig, frames=FRAMES_30, fps=30):
  """The chip as a reader: the source model sends the frames as a biphase mark line, the chip's words are turned
  into bits, and the frames found by sync word are decoded. The frames that the model finds in the bits sent
  must equal the frames the chip delivered."""
  cell = CELL[fps]
  bits = [b for f in frames for b in frame_bits(f)] + [0] * FLUSH_CELLS
  want = scan_frames(bits)
  await rig.insel(0, 0, 0)
  await rig.engine_cfg(0, DIV, SHIFTCFG_RX)
  await rig.load(0, ltc_rx_prog(rx_threshold(cell // DIV)))
  await rig.start(0)
  LtcSource(rig, bits, cell, lead=LEAD_CELLS * cell)
  words = []
  for _ in range((LEAD_CELLS + len(bits)) * cell // (cell * 4) + 400):
    words += await rig.rx_drain(0)
    if len(words) >= len(bits) // 16 - 1:
      break
    await rig.cycle(cell * 4)
  got_bits = [(w >> (15 - k)) & 1 for w in words for k in range(16)]
  got = scan_frames(got_bits)
  assert got == want, (got, want)
  assert await rig.err() == 0
  return {"fps": fps, "frames": [ltc_decode(f, fps) for f in got], "words": len(words)}
