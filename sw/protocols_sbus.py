"""Futaba S.BUS (RC receiver serial bus) as firmware: the chip as a receiver unit that emits frames (transmit)
and as a flight controller that decodes frames (receive).

Same structure as protocols_mgmt.py: firmware, external models, scenarios. Each scenario is `async def name(rig)`
and returns a dict of observables; the RTL test requires the same dict from the ISS. The frame oracle, the source
model and the line decoder are written from the S.BUS description below, never from the firmware. Observables
contain only intervals between pad edges (host access takes different numbers of clocks on the ISS and the RTL).

Source of the description: there is no public Futaba specification. Everything below is from memory of the
widely published reverse-engineered description (flight-controller and RC-receiver documentation, not a
standard), and is not checked against a Futaba document:
  line     100 000 baud, 8 data bits LSB first, even parity, 2 stop bits (12 bits per byte, 120 us), electrically
           inverted (idle is low, the start bit is high), TTL levels
  frame    25 bytes back to back: 0x0F header, 22 bytes holding 16 channels of 11 bits packed LSB first (channel 1
           in bits 0..10 of the first data byte onward), a flags byte, a 0x00 footer
  flags    bit 0 channel 17 (digital), bit 1 channel 18 (digital), bit 2 frame lost, bit 3 failsafe, bits 7:4 unused
  channel  0..2047; typical servo range 172..1811 for 1000..2000 us with 992 as centre (not enforced here)
  period   one frame every 14 ms (analog servo timing), or every 7 ms in high-speed mode; the frame takes 3 ms,
           so the line idles for about 11 ms (4 ms in high-speed mode)
Not covered: S.BUS2 (the footer then carries 0x04, 0x14, 0x24 or 0x34 and telemetry slots follow), which this
decoder reports as a bad footer.

Choices that are this design's, not the protocol's: a receiver closes a frame after 500 us of idle (about four
characters; characters inside a frame are back to back, and the real gap is 4 to 11 ms); the transmitter
fixes the frame period at assembly time.
"""

import lct
from protocols import Prog, lane_setup
from protocols_serial import EdgeLog, Proc, bits_lsb, level_at, value_lsb

CLK_PER_MS = 60000
BAUD = 100000
BIT = 600  # clocks per bit at 60 MHz
DIV = 24
B = BIT // DIV  # ticks per bit
CHAR_BITS = 12
FRAME_BYTES = 25
HEADER, FOOTER = 0x0F, 0x00
PERIOD_MS = 14
FAST_PERIOD_MS = 7
GAP_CLOCKS = 30000  # 500 us: nominal idle that ends a received frame


def ms(x):
  return int(round(x * CLK_PER_MS))


# ---- Oracles from the description --------------------------------------------------------------------

def sbus_pack(channels, ch17=False, ch18=False, lost=False, failsafe=False):
  """25-byte frame from 16 channel values (0..2047) and the four flags."""
  assert len(channels) == 16 and all(0 <= c <= 2047 for c in channels)
  bits = 0
  for i, c in enumerate(channels):
    bits |= c << (11 * i)
  flags = int(ch17) | (int(ch18) << 1) | (int(lost) << 2) | (int(failsafe) << 3)
  return bytes([HEADER]) + bits.to_bytes(22, "little") + bytes([flags, FOOTER])


def sbus_decode(data, errs=0):
  """Verdict on one received frame. errs is the OR of the per-character error flags (1 parity, 2 stop bit)."""
  if len(data) != FRAME_BYTES:
    return {"status": "length_error", "length": len(data)}
  if errs:
    return {"status": "char_error", "errs": errs}
  if data[0] != HEADER:
    return {"status": "bad_header"}
  if data[24] != FOOTER:
    return {"status": "bad_footer"}
  bits = int.from_bytes(data[1:23], "little")
  return {"status": "ok", "channels": [(bits >> (11 * i)) & 0x7FF for i in range(16)],
          "ch17": bool(data[23] & 1), "ch18": bool(data[23] & 2), "lost": bool(data[23] & 4),
          "failsafe": bool(data[23] & 8)}


def even_parity(byte):
  return bin(byte).count("1") & 1


def char_bits(byte, bad_parity=False):
  """Logic bits of one character, start first (the line is the inverse of these)."""
  return [0] + bits_lsb(byte, 8) + [even_parity(byte) ^ int(bad_parity), 1, 1]


# ---- Frames used by the scenarios --------------------------------------------------------------------

CH_EDGE = [0, 2047, 172, 992, 1811, 1, 2046, 1024, 0, 2047, 0x2AA, 0x555, 100, 200, 300, 400]
CH_CENTRE = [992] * 16
FRAME_EDGE = sbus_pack(CH_EDGE, ch17=True)
FRAME_FAILSAFE = sbus_pack(CH_CENTRE, ch18=True, lost=True, failsafe=True)
FRAME_RAMP = sbus_pack([172 + 101 * i for i in range(16)])


# ---- Transmit: firmware ------------------------------------------------------------------------------
# Engine 0 at DIV 24 (B = 25 ticks per bit, 100 000 baud at 60 MHz). Logical pin 0 is pad 0 (uo_out[0], idle low).
# The host pushes the 25 frame bytes as words, with bit 8 set on the last byte of a frame. The firmware sends each
# byte as 8E2 with the line inverted: it feeds the byte to the CRC unit (width 1, polynomial 1, so the register is
# the parity of the bits fed) while the start bit runs, shifts 8 data bits (OSR threshold 8), then the parity and
# two stop bits. After the last byte it idles so that frame starts are PERIOD apart.
SHIFTCFG_TX = 8


def sbus_tx_prog(period_ms=PERIOD_MS, b=B):
  period_ticks = period_ms * CLK_PER_MS // DIV
  rest = period_ticks - FRAME_BYTES * CHAR_BITS * b - 3
  p = Prog()
  p.set("pins", 0)
  p.lane("crcon")
  p.lane("tx")
  p.label("byte").pull()
  p.lane("clrcrc")
  p.mov("lsr", "none", "osr")
  p.set("pins", 1, delay=b - 3)
  p.mov("x", "none", "crc")
  p.label("bit").out("y", 1)
  p.mov("pins", "invert", "y", delay=b - 3)
  p.jmp("!osre", "bit")
  p.jmp("!x", "par0")
  p.set("pins", 0, delay=b - 2)
  p.jmp("always", "stop")
  p.label("par0").set("pins", 1, delay=b - 1)
  p.label("stop").set("pins", 0, delay=b - 1)
  p.set("pins", 0, delay=b - 6)
  p.out("y", 1)
  p.jmp("!y", "byte")
  p.set("x", rest)
  p.label("idle").jmp("x--", "idle")
  p.jmp("always", "byte")
  return p.words()


# ---- Receive: firmware -------------------------------------------------------------------------------
# Engine 0 at DIV 24, logical input 0 = ui_in[3] (inverted line: the start bit is high). Each character is sampled
# mid-bit: 8 data bits and the parity bit (9 samples), then the first stop bit. The 9 samples go through the
# CRC unit (width 1, polynomial 1): raw samples are inverted, so even parity gives register 1. Per character the
# firmware pushes flags << 24 | byte << 16 (flags: bit 0 parity error, bit 1 first stop bit not low). A frame
# ends when the line stays low for about GAP_CLOCKS after a character; the firmware then pushes 0x80000000.
SHIFTCFG_RX = 0


def sbus_rx_prog(gap_clocks=GAP_CLOCKS, b=B):
  # the frame closes (gap ticks + 1) ticks after the wait starts, 19 ticks before the second stop bit ends
  gap_ticks = gap_clocks // DIV + 18
  p = Prog()
  p.lane("crcon")
  p.lane("tx")
  p.label("frame").wait(1, "pin", 0)
  p.jmp("always", "char", delay=1)
  p.label("fend").set("y", 1)
  p.in_("y", 1)
  p.push()
  p.jmp("always", "frame")
  p.label("char").lane("clrcrc")
  p.set("t", 0)
  p.set("x", 8, delay=(3 * b) // 2 - 6)
  p.label("smp").in_("pins", 1, delay=b - 2)
  p.jmp("x--", "smp")
  p.jmp("pin", "sbad", pin=0)
  p.jmp("always", "sok")
  p.label("sbad").mov("x", "none", "t")
  p.add("x", 2)
  p.mov("t", "none", "x")
  p.label("sok").mov("lsr", "reverse", "isr")
  p.mov("osr", "none", "isr")
  p.out("null", 23)
  p.out("y", 8)
  p.mov("y", "invert", "y")
  p.mov("x", "none", "crc")
  p.jmp("!x", "pbad")
  p.jmp("always", "pok")
  p.label("pbad").mov("x", "none", "t")
  p.add("x", 1)
  p.mov("t", "none", "x")
  p.label("pok").in_("null", 32)
  p.in_("y", 8)
  p.mov("x", "none", "t")
  p.in_("x", 8)
  p.push()
  p.set("t", gap_ticks)
  p.wait(1, "pin", 0, tmo=True)
  p.jmp("to", "fend")
  p.jmp("always", "char")
  return p.words()


# ---- Line models -------------------------------------------------------------------------------------

class SbusSource:
  """A transmitter on ui_in[3] (inverted line, idle low). frames: (bytes, bad_parity_index or None, idle clocks
  after the frame). Bytes inside a frame are back to back."""

  def __init__(self, rig, frames, lead=20 * BIT):
    self.frames, self.lead = frames, lead
    rig.drive_ui(3, 0)
    Proc(rig, self.run(rig))

  def run(self, rig):
    yield self.lead
    for data, bad, idle in self.frames:
      for i, byte in enumerate(data):
        for logic in char_bits(byte, bad_parity=(i == bad)):
          rig.drive_ui(3, 1 - logic)
          yield BIT
      rig.drive_ui(3, 0)
      yield idle


def decode_line(edges):
  """Characters on the inverted line from its edge list [(time, level)]: (start time, byte, character ok).
  Each start is a rising edge; bits are sampled at their centres."""
  out, next_ok = [], 0
  for t, lv in edges:
    if lv != 1 or t < next_ok:
      continue
    bits = [1 - level_at(edges, t + int((k + 0.5) * BIT)) for k in range(CHAR_BITS)]
    ok = bits[0] == 0 and bits[10] == 1 and bits[11] == 1 and bits[9] == sum(bits[1:9]) % 2
    out.append((t, value_lsb(bits[1:9]), ok))
    next_ok = t + int((CHAR_BITS - 0.5) * BIT)
  return out


def group_frames(chars):
  """Split decoded characters into frames wherever the gap between character starts exceeds 1.5 characters."""
  frames = []
  for c in chars:
    if frames and c[0] - frames[-1][-1][0] <= int(1.5 * CHAR_BITS * BIT):
      frames[-1].append(c)
    else:
      frames.append([c])
  return frames


# ---- Transmit scenario -------------------------------------------------------------------------------

TX_FRAMES = (FRAME_EDGE, FRAME_FAILSAFE)


async def scn_sbus_tx(rig, frames=TX_FRAMES, period_ms=PERIOD_MS):
  """The chip as a receiver unit: send the given frames and decode them from pad 0 with a model written from
  the description. Returns the decoded frames and the measured line timing in clocks."""
  edges = EdgeLog(rig, lambda r: r.pad_out(0))
  await rig.owner(0, 0, 0)
  await rig.engine_cfg(0, DIV, SHIFTCFG_TX)
  code = lct.nrz()
  await lane_setup(rig, 0, code.tx.table, code.outmap, p=1, lsr_t=8, lsb_first=True, crc=(1, 1), pin_a=6, pin_b=7)
  await rig.load(0, sbus_tx_prog(period_ms))
  await rig.start(0)
  pending = [byte | (0x100 if i == FRAME_BYTES - 1 else 0) for f in frames for i, byte in enumerate(f)]
  total = len(pending)
  chars = []
  for _ in range(total * 60 + len(frames) * period_ms * CLK_PER_MS // (BIT * 4) + 2000):
    if len(chars) == total:
      break
    if pending and (await rig.levels())["tx0"] < rig.fifo_depth:
      await rig.tx_put(0, pending.pop(0))
      continue
    await rig.cycle(BIT * 4)
    chars = decode_line(edges.edges)
  await rig.cycle(CHAR_BITS * BIT)
  chars = decode_line(edges.edges)
  assert len(chars) == total, (len(chars), total)
  assert all(ok for _, _, ok in chars), "character framing"
  groups = group_frames(chars)
  assert len(groups) == len(frames), len(groups)
  starts = [g[0][0] for g in groups]
  byte_gaps = {b[0] - a[0] for g in groups for a, b in zip(g, g[1:])}
  widths = [t2 - t1 for (t1, _), (t2, _) in zip(edges.edges, edges.edges[1:])]
  decoded = [sbus_decode(bytes(c[1] for c in g)) for g in groups]
  for got, sent in zip(decoded, frames):
    assert got == sbus_decode(sent), (got, sbus_decode(sent))
  assert await rig.err() == 0
  return {"period_ms": period_ms, "frames": decoded, "bit": min(widths), "byte": sorted(byte_gaps),
          "frame_period": sorted({b - a for a, b in zip(starts, starts[1:])}),
          "frame_time": sorted({g[-1][0] + CHAR_BITS * BIT - g[0][0] for g in groups}),
          "bytes": [bytes(c[1] for c in g).hex() for g in groups]}


# ---- Receive scenario --------------------------------------------------------------------------------

RX_IDLE = 1000 * CLK_PER_MS // 1000  # 1 ms between frames instead of the 11 ms of 14 ms mode


async def scn_sbus_rx(rig, frames=((FRAME_EDGE, None, RX_IDLE), (FRAME_FAILSAFE, None, RX_IDLE))):
  """The chip as a flight controller: the source model sends frames (bytes, bad parity index, idle after) and
  the chip's words are decoded. Frames separated by less than 400 us of idle merge into one; others must stay
  separate."""
  assert all(f[2] >= 36000 or f[2] <= 24000 for f in frames[:-1])
  await rig.insel(0, 0, 0)
  await rig.engine_cfg(0, DIV, SHIFTCFG_RX)
  code = lct.nrz()
  await lane_setup(rig, 0, code.tx.table, code.outmap, p=1, lsr_t=9, lsb_first=True, crc=(1, 1), pin_a=6, pin_b=7)
  await rig.load(0, sbus_rx_prog())
  await rig.start(0)
  SbusSource(rig, frames)
  want, cur = [], None
  for i, (data, bad, idle) in enumerate(frames):
    cur = (cur[0] + data, cur[1] | int(bad is not None)) if cur else (data, int(bad is not None))
    if i == len(frames) - 1 or idle >= 36000:
      want.append(sbus_decode(*cur))
      cur = None
  words, got = [], []
  for _ in range(sum(len(f[0]) * CHAR_BITS * BIT + f[2] for f in frames) // (BIT * 4) + 2000):
    words += await rig.rx_drain(0)
    if sum(w >> 31 for w in words) == len(want):
      break
    await rig.cycle(BIT * 4)
  cur = []
  for w in words:
    if w >> 31:
      data = bytes((c >> 16) & 0xFF for c in cur)
      errs = 0
      for c in cur:
        errs |= (c >> 24) & 3
      got.append(sbus_decode(data, errs))
      cur = []
    else:
      cur.append(w)
  assert got == want, (got, want)
  assert await rig.err() == 0
  return {"frames": got, "words": len(words)}
