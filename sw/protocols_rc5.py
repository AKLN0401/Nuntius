"""Philips RC-5 infrared as firmware: the chip as a remote control (transmit) and as a receiver (receive).

Same structure as protocols_sbus.py: firmware, external models, scenarios. Each scenario is `async def name(rig)` and
returns a dict of observables; the RTL test requires the same dict from the ISS. The frame decoder and the line source
are written from the RC-5 description below, never from the firmware. Observables contain only intervals between pad
edges (host access takes different numbers of clocks on the ISS and the RTL).

Source of the description: from memory of the widely published RC-5 description (Philips, as summarized by
SB-Projects and others); no Philips document was read, so it is not checked against a primary source:
  frame    14 bits sent in 24.9 ms: S1 = 1, S2 = 1 (field bit, 1 for commands 0..63), toggle, 5 address bits
           (most significant first), 6 command bits (most significant first)
  bit      889 us per half, 1778 us per bit, biphase (Manchester): a 1 is no carrier then carrier, a 0 is carrier then
           no carrier; the carrier is 36 kHz and is not modelled (envelope only, carrier present = pad high)
  toggle   changes with each new key press, stays the same while the key is held and the frame repeats
  repeat   a held key repeats the frame so that frame starts are 64 bit times (113.792 ms, quoted as 114 ms) apart
Not covered: RC-5 extended (S2 as the inverted command bit 6), 36 kHz carrier, a 15th or later bit (a longer frame is
decoded from its first 14 bits).

Time scale 1/10 (the NEC family uses 1/90): the half bit is 5334 clocks (88.9 us, 889 us / 10) and the repeat period
is 5386 engine ticks of 127 clocks (684 022 clocks, 114.004 ms at the real scale; 22 clocks above 114 ms / 10 because
684 000 is not a multiple of 127). Choices that are this design's: the receiver accepts half bits from 0.85 to about
1.2 of nominal (it resynchronizes on every mid-bit edge) and treats a line that stays quiet for 3 half bits as idle.
"""

from protocols import Prog
from protocols_pulse import nops, set_for
from protocols_serial import EdgeLog, Proc, level_at

DIV = 127
T = 42  # ticks per half bit
HALF = DIV * T  # 5334 clocks
BIT_COUNT = 14
PERIOD_TICKS = 5386
SHIFTCFG_TX = 1 << 5  # OSR shifts left
SHIFTCFG_RX = 1 << 13  # ISR shifts left
ERROR_WORD = 0xFFFFFFFF


# ---- Oracles from the description --------------------------------------------------------------------

def rc5_halves(toggle, addr, cmd):
  """The 28 half-bit levels of a frame (1 = carrier present)."""
  assert toggle in (0, 1) and 0 <= addr < 32 and 0 <= cmd < 64
  bits = [1, 1, toggle] + [(addr >> i) & 1 for i in range(4, -1, -1)] + [(cmd >> i) & 1 for i in range(5, -1, -1)]
  return [h for b in bits for h in ((0, 1) if b else (1, 0))]


def rc5_decode(edges, half=HALF):
  """Verdict on one frame from the pad's edge list [(time, level)] (idle low). The first edge is the middle of S1.
  Each run between edges must be 1 or 2 half bits long within 25 percent per half."""
  if not edges or edges[0][1] != 1:
    return {"status": "bad_start"}
  halves = [0]
  for (t1, lv), (t2, _) in zip(edges, edges[1:]):
    n = round((t2 - t1) / half)
    if n < 1 or n > 2 or abs(t2 - t1 - n * half) > 0.25 * n * half:
      return {"status": "timing"}
    halves += [lv] * n
  if len(halves) == 27 and edges[-1][1] == 0:
    halves.append(0)
  if len(halves) != 2 * BIT_COUNT:
    return {"status": "length", "halves": len(halves)}
  bits = []
  for a, b in zip(halves[0::2], halves[1::2]):
    if a == b:
      return {"status": "bad_manchester"}
    bits.append(b)
  if bits[0] != 1 or bits[1] != 1:
    return {"status": "bad_start"}
  return {"status": "ok", "toggle": bits[2], "addr": int("".join(map(str, bits[3:8])), 2),
          "cmd": int("".join(map(str, bits[8:14])), 2)}


def rc5_word_result(word):
  """Verdict on one word the chip pushed: the 14 frame bits, or ERROR_WORD."""
  if word == ERROR_WORD:
    return {"status": "error"}
  assert word >> 14 == 0, hex(word)
  if word >> 12 != 3:
    return {"status": "bad_start"}
  return {"status": "ok", "toggle": (word >> 11) & 1, "addr": (word >> 6) & 31, "cmd": word & 63}


def rc5_expect(edges):
  """What the chip should report for a frame, from the oracle's verdict: any fault but a wrong start bit is an error."""
  r = rc5_decode(edges)
  return r if r["status"] in ("ok", "bad_start") else {"status": "error"}


def tx_word(toggle, addr, cmd):
  return (toggle << 11) | (addr << 6) | cmd


# ---- Transmit: firmware ------------------------------------------------------------------------------
# Engine 0 at DIV 127 (T = 42 ticks per half bit), logical pin 0 = uo_out[0], idle low. FIFO word: toggle in bit 11,
# address in bits 10:6, command in bits 5:0; the firmware sends S1 and S2 and the 12 bits most significant first
# (OSR shifts left, the top 20 bits are dropped). Every bit is two SETs, one per half. Frame starts are
# period_ticks apart when the host keeps the FIFO filled; a frame waits for its word otherwise.

def rc5_tx_prog(period_ticks=PERIOD_TICKS, t=T):
  frame_ticks = 28 * t + 4
  p = Prog()
  p.set("pins", 0)
  p.label("frame").pull()
  p.out("null", 20)
  p.set("y", 11)
  set_for(p, "pins", 0, t)
  set_for(p, "pins", 1, t)
  set_for(p, "pins", 0, t)
  set_for(p, "pins", 1, t - 2)  # the first bit's OUT and JMP follow
  p.label("bit").out("x", 1)
  p.jmp("!x", "zero")
  set_for(p, "pins", 0, t)
  set_for(p, "pins", 1, t - 4)
  p.jmp("always", "next")
  p.label("zero")
  set_for(p, "pins", 1, t)
  set_for(p, "pins", 0, t - 3)
  p.label("next").jmp("y--", "bit")
  p.set("t", 0, delay=1)
  p.set("pins", 0)
  p.set("x", period_ticks - frame_ticks - 3)
  p.label("idle").jmp("x--", "idle")
  p.jmp("always", "frame")
  return p.words()


# ---- Receive: firmware -------------------------------------------------------------------------------
# Engine 0 at DIV 127, logical input 0 = ui_in[3], an active-high envelope. The rising edge in the middle of S1
# starts a frame. After each mid-bit edge the firmware waits 1.5 half bits, which is the middle of the next bit's
# first half; the level there is the inverse of the bit. It then waits for the next mid-bit edge, with a timeout of
# one half bit (the edge must come within 2.5 half bits of the previous one), which also resynchronizes it. After 14
# bits it pushes the 14 frame bits (ISR shifts left); a missing edge pushes ERROR_WORD. Both then wait for 3 half bits
# of low line.

def rc5_rx_prog(t=T):
  p = Prog()
  p.label("quiet").set("t", 3 * t - 1)
  p.wait(1, "pin", 0, tmo=True)
  p.jmp("to", "idle")
  p.jmp("always", "quiet")
  p.label("idle").wait(1, "pin", 0)
  p.set("x", 1)
  p.in_("x", 1)
  p.set("y", BIT_COUNT - 2)
  p.label("bit")
  nops(p, 3 * t // 2 - 5)
  p.jmp("pin", "high")
  p.set("x", 1)
  p.in_("x", 1)
  p.set("t", t)
  p.wait(1, "pin", 0, tmo=True)
  p.jmp("to", "err")
  p.jmp("y--", "bit")
  p.jmp("always", "done")
  p.label("high")
  p.in_("null", 1)
  p.set("t", t)
  p.wait(0, "pin", 0, tmo=True)
  p.jmp("to", "err")
  p.jmp("y--", "bit")
  p.label("done").push()
  p.jmp("always", "quiet")
  p.label("err").set("x", 0)
  p.mov("isr", "invert", "x")
  p.push()
  p.jmp("always", "quiet")
  return p.words()


# ---- Line source -------------------------------------------------------------------------------------

def source_segments(frames, scale=1.0, idle=8 * HALF):
  """Segments (level, clocks) for frames given as (half levels, scale or None, idle clocks after); the line is low
  before the first frame and after the last."""
  segs = []
  for halves, sc, gap in frames:
    segs += [(lv, int(round(HALF * (scale if sc is None else sc)))) for lv in halves]
    segs.append((0, gap))
  return segs


def segment_edges(segs, lead):
  """Edge list [(time, level)] of a segment list, merging equal neighbours."""
  edges, t, prev = [], lead, 0
  for lv, dur in segs:
    if lv != prev:
      edges.append((t, lv))
      prev = lv
    t += dur
  return edges


class LineSource:
  """Drives ui_in[3] through segments (level, clocks) after a lead of idle."""

  def __init__(self, rig, segs, lead):
    rig.drive_ui(3, 0)
    Proc(rig, self.run(rig, segs, lead))

  def run(self, rig, segs, lead):
    yield lead
    for lv, dur in segs:
      rig.drive_ui(3, lv)
      yield dur
    rig.drive_ui(3, 0)


def split_frames(edges, gap=4 * HALF):
  frames = []
  for e in edges:
    if frames and e[0] - frames[-1][-1][0] <= gap:
      frames[-1].append(e)
    else:
      frames.append([e])
  return frames


# ---- Frames used by the scenarios --------------------------------------------------------------------

# (toggle, address, command): a key press, its held repeat, the next press (toggle flips), and the extremes
TX_FRAMES = ((0, 5, 53), (0, 5, 53), (1, 5, 53))
TX_EXTREMES = ((1, 31, 63), (0, 0, 0))


# ---- Transmit scenario -------------------------------------------------------------------------------

async def scn_rc5_tx(rig, frames=TX_FRAMES):
  """The chip as a remote control: send the given (toggle, address, command) frames and decode them from pad 0 with
  an oracle written from the description. Returns the decoded frames and the measured line timing in clocks."""
  edges = EdgeLog(rig, lambda r: r.pad_out(0))
  await rig.owner(0, 0, 0)
  await rig.engine_cfg(0, DIV, SHIFTCFG_TX)
  await rig.load(0, rc5_tx_prog())
  await rig.start(0)
  pending = [tx_word(*f) for f in frames]
  for _ in range(len(frames) * PERIOD_TICKS * DIV // 2000 + 200):
    if len(split_frames(edges.edges)) == len(frames):
      break
    if pending and (await rig.levels())["tx0"] < rig.fifo_depth:
      await rig.tx_put(0, pending.pop(0))
      continue
    await rig.cycle(2000)
  await rig.cycle(30 * HALF)
  groups = split_frames(edges.edges)
  assert len(groups) == len(frames), len(groups)
  decoded = [rc5_decode(g) for g in groups]
  for got, f in zip(decoded, frames):
    assert got == {"status": "ok", "toggle": f[0], "addr": f[1], "cmd": f[2]}, (got, f)
  widths = [b[0] - a[0] for g in groups for a, b in zip(g, g[1:])]
  assert await rig.err() == 0
  return {"frames": decoded, "half": min(widths), "wide": max(widths),
          "frame_period": sorted({b[0][0] - a[0][0] for a, b in zip(groups, groups[1:])}),
          "frame_time": sorted({g[-1][0] - g[0][0] for g in groups})}


# ---- Receive scenario --------------------------------------------------------------------------------

def rx_frame(f, scale=None, keep=None, idle=8 * HALF):
  """A source frame: (toggle, address, command), optionally at another half-bit scale, truncated to `keep` halves."""
  halves = rc5_halves(*f)
  return (halves if keep is None else halves[:keep], scale, idle)


RX_FRAMES = (rx_frame((0, 21, 42)), rx_frame((1, 31, 63)), rx_frame((0, 0, 0)))


async def scn_rc5_rx(rig, frames=RX_FRAMES):
  """The chip as a receiver: the source sends frames (half levels, scale, idle after) and the chip's words are
  compared with the oracle's verdict on the same line."""
  await rig.insel(0, 0, 0)
  await rig.engine_cfg(0, DIV, SHIFTCFG_RX)
  await rig.load(0, rc5_rx_prog())
  await rig.start(0)
  lead = 10 * HALF
  segs = source_segments(frames)
  LineSource(rig, segs, lead)
  want = [rc5_expect(g) for g in split_frames(segment_edges(segs, lead))]
  assert len(want) == len(frames)
  words = []
  for _ in range((lead + sum(d for _, d in segs)) // 2000 + 200):
    words += await rig.rx_drain(0)
    if len(words) >= len(want):
      break
    await rig.cycle(2000)
  got = [rc5_word_result(w) for w in words]
  assert got == want, (got, want)
  assert await rig.err() == 0
  return {"frames": got, "words": len(words)}
