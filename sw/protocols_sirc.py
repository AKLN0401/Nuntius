"""Sony SIRC infrared as firmware: the chip as a remote control (transmit) and as a receiver (receive).

Same structure as protocols_sbus.py: firmware, external models, scenarios. Each scenario is `async def name(rig)` and
returns a dict of observables; the RTL test requires the same dict from the ISS. The frame decoder and the line source
are written from the SIRC description below, never from the firmware. Observables contain only intervals between pad
edges (host access takes different numbers of clocks on the ISS and the RTL).

Source of the description: from memory of the widely published SIRC description (Sony, as summarized by SB-Projects and
others); no Sony document was read, so it is not checked against a primary source:
  unit     600 us; the 40 kHz carrier is not modelled (envelope only, carrier present = pad high)
  start    a mark of 4 units (2.4 ms), then a space of 1 unit
  bit      pulse-width coding: a 0 is a mark of 1 unit, a 1 is a mark of 2 units, each followed by a space of 1 unit
  frame    7 command bits then the address, least significant bit first; 12 bits (5 address bits), 15 bits (8 address
           bits) or 20 bits (5 address bits, then 8 extended bits)
  repeat   frames repeat so that their starts are 45 ms apart, whatever the frame length (at most 39 ms)
Not covered: the 40 kHz carrier, the rule that a receiver acts on the repeated (third) frame, and other bit counts.

Time scale 1/10 (the NEC family uses 1/90): the unit is 3600 clocks (60 us, 600 us / 10) and the repeat period is 75
units (270 000 clocks, 4.5 ms, 45 ms at the real scale). Choices that are this design's: a receiver ends a frame
after a space of 2 units; it accepts a start mark of 3 to 5 units and a data mark up to 3 units, and tells a 0 from a
1 by the line level 1.5 units after the rising edge (a data mark shorter than that is read as a 0, whatever its
length); the line is idle after 3 units of low following a fault.
"""

from protocols import Prog
from protocols_pulse import nops
from protocols_rc5 import LineSource, segment_edges
from protocols_serial import EdgeLog

DIV = 120
U = 30  # ticks per unit
UNIT = DIV * U  # 3600 clocks
PERIOD_TICKS = 75 * U
LENGTHS = (12, 15, 20)
ERROR_WORD = 0xFFFFFFFF


# ---- Oracles from the description --------------------------------------------------------------------

def sirc_data(n, cmd, addr, ext=0):
  """Frame bits as an integer, first bit sent in bit 0."""
  assert n in LENGTHS and 0 <= cmd < 128
  assert addr < (1 << (8 if n == 15 else 5)) and (n == 20 or ext == 0) and 0 <= ext < 256
  return cmd | (addr << 7) | (ext << 12)


def sirc_fields(n, data):
  fields = {"bits": n, "cmd": data & 0x7F}
  if n == 15:
    fields["addr"] = (data >> 7) & 0xFF
  else:
    fields["addr"] = (data >> 7) & 0x1F
  if n == 20:
    fields["ext"] = (data >> 12) & 0xFF
  return fields


def sirc_units(n, data, start=4.0, marks=None):
  """Line segments (level, units) of a frame with n bits; marks optionally overrides the data mark lengths."""
  segs = [(1, start), (0, 1)]
  for i in range(n):
    segs += [(1, marks[i] if marks else 1 + ((data >> i) & 1)), (0, 1)]
  return segs


def sirc_decode(edges, unit=UNIT):
  """Verdict on one frame from the pad's edge list [(time, level)] (idle low). Marks and spaces are classified with
  25 percent tolerance (a 1 mark is 1.5 to 2.5 units); the bit count must be 12, 15 or 20."""
  marks = [b[0] - a[0] for a, b in zip(edges[0::2], edges[1::2])]
  spaces = [b[0] - a[0] for a, b in zip(edges[1::2], edges[2::2])]
  if not marks or not 3 * unit <= marks[0] <= 5 * unit:
    return {"status": "bad_start"}
  if len(edges) % 2 or not all(0.75 * unit <= s <= 1.25 * unit for s in spaces):
    return {"status": "timing"}
  bits = []
  for m in marks[1:]:
    if 0.75 * unit <= m <= 1.25 * unit:
      bits.append(0)
    elif 1.5 * unit <= m <= 2.5 * unit:
      bits.append(1)
    else:
      return {"status": "timing"}
  if len(bits) not in LENGTHS:
    return {"status": "length", "bits": len(bits)}
  return dict(status="ok", **sirc_fields(len(bits), sum(b << i for i, b in enumerate(bits))))


def sirc_word_result(word):
  """Verdict on one word the chip pushed: bit count in bits 31:24, frame bits (first one in bit 0), or ERROR_WORD."""
  if word == ERROR_WORD:
    return {"status": "error"}
  n = word >> 24
  if n not in LENGTHS:
    return {"status": "length", "bits": n}
  return dict(status="ok", **sirc_fields(n, word & 0xFFFFFF))


def sirc_expect(edges):
  """What the chip should report for a frame, from the oracle's verdict: a wrong count is reported, other faults are
  errors."""
  r = sirc_decode(edges)
  return r if r["status"] in ("ok", "length") else {"status": "error"}


def tx_word(n, cmd, addr, ext=0):
  return sirc_data(n, cmd, addr, ext) | (1 << n)


def split_frames(edges, gap=2 * UNIT):
  """Frames of an edge list: a space longer than gap ends a frame."""
  frames = []
  for e in edges:
    if frames and not (e[1] == 1 and e[0] - frames[-1][-1][0] > gap):
      frames[-1].append(e)
    else:
      frames.append([e])
  return frames


# ---- Transmit: firmware ------------------------------------------------------------------------------
# Engine 0 at DIV 120 (U = 30 ticks per unit), logical pin 0 = uo_out[0], idle low. FIFO word: the frame bits (first bit
# in bit 0) with a 1 above the last one (a sentinel: the firmware stops when only the sentinel is left in the OSR). A
# frame has 70 units of budget after the start (75 minus the 5 of start mark and space): a 0 bit takes 2, a 1 bit 3,
# and the idle after the frame is what is left, so frame starts are 75 units apart.

def sirc_tx_prog(period_ticks=PERIOD_TICKS, u=U):
  p = Prog()
  p.set("pins", 0)
  p.label("frame").pull()
  p.set("y", period_ticks // u - 6)
  p.set("pins", 1, delay=31)
  nops(p, 4 * u - 33)
  p.jmp("always", "space")
  p.label("bit").mov("x", "none", "osr")
  p.add("x", -1)
  p.jmp("!x", "done")
  p.out("x", 1)
  p.jmp("!x", "zero")
  p.add("y", -3)
  p.set("pins", 1, delay=31)
  nops(p, 2 * u - 33)
  p.jmp("always", "space")
  p.label("zero").add("y", -2)
  p.set("pins", 1, delay=u - 1)
  p.label("space").set("pins", 0, delay=u - 8)
  p.jmp("always", "bit")
  p.label("done").set("t", 0, delay=u - 2)
  p.jmp("y--", "done")
  p.jmp("always", "frame")
  return p.words()


# ---- Receive: firmware -------------------------------------------------------------------------------
# Engine 0 at DIV 120, logical input 0 = ui_in[3], an active-high envelope. A rising edge starts a frame; the line
# must still be high 3 units later (start mark) and fall within 2 more. Each later mark is sampled 1.5 units after
# its rising edge (high is a 1, which must fall within 1.5 more units); a space of 2 units ends the frame. The
# firmware pushes n << 24 | bits, the first bit in bit 0, or ERROR_WORD for a fault, which it follows with 3 units of low
# line. More than 23 bits is a fault.

def sirc_rx_prog(u=U):
  p = Prog()
  p.label("quiet").set("t", 3 * u - 1)
  p.wait(1, "pin", 0, tmo=True)
  p.jmp("to", "idle")
  p.jmp("always", "quiet")
  p.label("idle").wait(1, "pin", 0)
  nops(p, 3 * u - 2)
  p.jmp("pin", "start")
  p.jmp("always", "err")
  p.label("start").set("t", 2 * u)
  p.wait(0, "pin", 0, tmo=True)
  p.jmp("to", "err")
  p.set("x", 0)
  p.set("y", 23)
  p.label("gap").set("t", 2 * u)
  p.wait(1, "pin", 0, tmo=True)
  p.jmp("to", "fin")
  nops(p, 3 * u // 2 - 3)
  p.jmp("pin", "one")
  p.in_("null", 1)
  p.jmp("always", "count")
  p.label("one").in_("pins", 1)
  p.set("t", 3 * u // 2)
  p.wait(0, "pin", 0, tmo=True)
  p.jmp("to", "err")
  p.label("count").add("x", 1)
  p.jmp("y--", "gap")
  p.label("err").set("x", 0)
  p.mov("isr", "invert", "x")
  p.push()
  p.jmp("always", "quiet")
  p.label("fin").in_("null", 1)
  p.jmp("y--", "fin")
  p.in_("x", 8)
  p.push()
  p.jmp("always", "idle")
  return p.words()


# ---- Frames used by the scenarios --------------------------------------------------------------------

# (bits, command, address, extended): 12-, 15- and 20-bit frames, the first repeated as a held key does
TX_FRAMES = ((12, 0x15, 0x0F, 0), (12, 0x15, 0x0F, 0), (15, 0x2A, 0xA5, 0), (20, 0x41, 0x11, 0xC3))
TX_EXTREMES = ((20, 0x7F, 0x1F, 0xFF), (12, 0, 0, 0))


async def scn_sirc_tx(rig, frames=TX_FRAMES):
  """The chip as a remote control: send the given (bits, command, address, extended) frames and decode them from pad 0
  with an oracle written from the description. Returns the decoded frames and the measured line timing in clocks."""
  edges = EdgeLog(rig, lambda r: r.pad_out(0))
  await rig.owner(0, 0, 0)
  await rig.engine_cfg(0, DIV, 0)
  await rig.load(0, sirc_tx_prog())
  await rig.start(0)
  pending = [tx_word(*f) for f in frames]
  for _ in range(len(frames) * PERIOD_TICKS * DIV // 1000 + 200):
    if len(split_frames(edges.edges)) == len(frames):
      break
    if pending and (await rig.levels())["tx0"] < rig.fifo_depth:
      await rig.tx_put(0, pending.pop(0))
      continue
    await rig.cycle(1000)
  await rig.cycle(70 * UNIT)
  groups = split_frames(edges.edges)
  assert len(groups) == len(frames), len(groups)
  decoded = [sirc_decode(g) for g in groups]
  for got, f in zip(decoded, frames):
    assert got == dict(status="ok", **sirc_fields(f[0], sirc_data(*f))), (got, f)
  widths = [b[0] - a[0] for g in groups for a, b in zip(g, g[1:])]
  assert await rig.err() == 0
  return {"frames": decoded, "unit": min(widths), "start_mark": max(widths),
          "frame_period": sorted({b[0][0] - a[0][0] for a, b in zip(groups, groups[1:])}),
          "frame_time": [g[-1][0] - g[0][0] for g in groups]}


# ---- Receive scenario --------------------------------------------------------------------------------

def rx_frame(n, cmd, addr, ext=0, scale=1.0, start=4.0, marks=None, data=None, idle=8 * UNIT):
  """A source frame: (segments in units, scale, idle clocks after); data overrides the bits (for odd bit counts)."""
  bits = sirc_data(n, cmd, addr, ext) if data is None else data
  return (sirc_units(n, bits, start, marks), scale, idle)


RX_FRAMES = (rx_frame(12, 0x15, 0x0F), rx_frame(15, 0x2A, 0xA5), rx_frame(20, 0x41, 0x11, 0xC3))


async def scn_sirc_rx(rig, frames=RX_FRAMES):
  """The chip as a receiver: the source sends frames (segments in units, scale, idle after) and the chip's words are
  compared with the oracle's verdict on the same line."""
  await rig.insel(0, 0, 0)
  await rig.engine_cfg(0, DIV, 0)
  await rig.load(0, sirc_rx_prog())
  await rig.start(0)
  lead = 10 * UNIT
  segs = []
  for units, scale, idle in frames:
    segs += [(lv, int(round(UNIT * scale * w))) for lv, w in units] + [(0, idle)]
  LineSource(rig, segs, lead)
  want = [sirc_expect(g) for g in split_frames(segment_edges(segs, lead))]
  assert len(want) == len(frames)
  words = []
  for _ in range((lead + sum(d for _, d in segs)) // 1000 + 200):
    words += await rig.rx_drain(0)
    if len(words) >= len(want):
      break
    await rig.cycle(1000)
  got = [sirc_word_result(w) for w in words]
  assert got == want, (got, want)
  assert await rig.err() == 0
  return {"frames": got, "words": len(words)}
