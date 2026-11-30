"""10BASE-T port firmware (IEEE 802.3 clause 14), the line-code tables it needs, an independent
802.3 encoder and decoder, and scenarios shared by the ISS tests (test_protocols_eth.py) and the RTL
cocotb tests (test/test_protocols_eth.py). Conventions follow protocols.py: each scenario is
`async def name(rig)`, checks the pads with models written from the standard, and returns a dict of
observables that the RTL run must reproduce exactly.

Pins. Transmit: pad 7 (uio[0]) is TD+ and pad 8 (uio[1]) is TD-, owned by engine 0 logical pins 0 and 1;
the differential level is TD+ minus TD-, so (1,0) is positive, (0,1) negative, (0,0) idle. Receive: RD is
the output of an external squelch comparator that is high while the differential input exceeds the
positive threshold and low otherwise, on ui[3] (pad 0), engine logical input 0.
"""

import zlib

import asm
import isa
import lct
from protocols import SYNC_NONE, lane_setup

CLK_PER_HALF = 3  # clocks per half bit: 10 Mbit/s at 60 MHz
CLK_PER_BIT = 2 * CLK_PER_HALF
CRC32_POLY = 0x04C11DB7
CRC32_RESIDUE = 0xC704DD7B  # CRC register after data plus FCS, 802.3 clause 3.2.9
HIT_K = 5  # counter threshold of both tables, in clocks
TD_PLUS_PAD, TD_MINUS_PAD, RD_PAD = 7, 8, 0
RD_UI_BIT = 3

NLP_WIDTH = 6  # clocks, 100 ns
NLP_PASSES = 15  # of 65 539 clocks each: 16.38 ms
TP_IDL_MIN_CLOCKS = 15  # 250 ns

# Link integrity receive constants, in clocks (clause 14.2.1.4 value ranges)
LINK_TEST_MIN = 240000  # 4 ms, range 2-7 ms
LINK_TEST_MAX = 6000000  # 100 ms, range 50-150 ms
LINK_LOSS = 6000000  # 100 ms, range 50-150 ms
LC_MAX = 6


# ---- Line-code tables ---------------------------------------------------------------------------

TX_OUTMAP = [(0, 0), (0, 1), (1, 0), (0, 0)]  # symbol 0 idle, 1 negative, 2 positive: (TD+, TD-)


def tx_table():
  """Transmit: first half is the complement of the bit, second half the bit (802.3 clause 7.3.1 style
  Manchester). When the LSR runs empty at a bit boundary the line goes positive for K + 1 symbol times
  (TP_IDL, clause 14.3.1.2.1) and then idle; the counter hit flag tells the engine the frame is over.
  sel1 = counter hit, sel2 = LSR empty."""
  def rule(s, empty, hit, b):
    if s == 0:
      if empty:
        return 2, 2, 0, lct.CNT_CLEAR
      return 1, 2 - b, 0, lct.CNT_CLEAR
    if s == 1:
      return 0, 1 + b, 1
    if s == 2:
      return (3, 0, 0, lct.CNT_HOLD) if hit else (2, 2, 0, lct.CNT_INC)
    return 3, 0, 0, lct.CNT_HOLD
  return lct.build(4, rule)


def rx_table():
  """Receive by edge spacing, one sample per clock (P = 1). State = kind * 2 + line level L, with kinds
  A (searching: preamble edges spaced a bit apart), M (last edge was a mid-bit edge), B (last was a bit
  boundary edge), W (no edge for a while). The counter holds the clocks since the last edge and stops at
  K, so the hit flag at an edge means a spacing of at least K clocks (a bit), otherwise a half bit.
  A short spacing after long ones in A is the boundary edge before the last SFD bit: event, go to B.
  A mid-bit edge stores its new level as the bit. No edge for two K intervals is the end of the frame:
  event. sel1 = counter hit."""
  A, M, B, W = 0, 2, 4, 6

  def rule(s, _s2, hit, p):
    kind, level = s & ~1, s & 1
    edge = p != level
    if not edge:
      if kind == A:
        return s, 0, 0, lct.CNT_HOLD if hit else lct.CNT_INC
      if kind == M:
        return (W + level, 0, 0, lct.CNT_ONE) if hit else (s, 0, 0, lct.CNT_INC)
      if kind == B:
        return (W + level, 0, 0, lct.CNT_ONE, 1) if hit else (s, 0, 0, lct.CNT_INC)
      return (s, 0, 0, lct.CNT_HOLD, 1) if hit else (s, 0, 0, lct.CNT_INC)
    if kind == A:
      return (A + p, 0, 0, lct.CNT_ONE) if hit else (B + p, 0, 0, lct.CNT_ONE, 1)
    if kind == M:
      return (M + p, p, 1, lct.CNT_ONE) if hit else (B + p, 0, 0, lct.CNT_ONE)
    if kind == B:
      return (M + p, p, 1, lct.CNT_ONE) if not hit else (A + p, 0, 0, lct.CNT_ONE)
    return M + p, p, 1, lct.CNT_ONE
  return lct.build(8, rule)


# ---- Firmware ------------------------------------------------------------------------------------

TX_ASM = """\
; 10BASE-T transmit port, engine 0. Lane 0: eth_tx table, P = 3 clocks per half bit, LSR threshold 32,
; attached to the TX FIFO, K = 5, sel1 = counter hit, sel2 = LSR empty. Pads: TD+ logical pin 0, TD-
; logical pin 1. DIV 1. Engine 1 (eth_tx_gen.asm) fills the FIFO and sets IRQ 0 to request a frame.
; Idle: a link test pulse (TD+ high 6 clocks = 100 ns) every 15 * 65 539 clocks = 16.4 ms, inside
; 16 ms +- 8 ms. A frame restarts the interval.
  SET pindirs, 3
  SET pins, 0
nlp: SET pins, 1 delay=5
  SET pins, 0
rearm: SET x, %(passes)d
wait: SET t, 65535
  WAIT 1, irq, 0, tmo
  JMP to, again
  JMP always, frame
again: JMP x--, wait
  JMP always, nlp
frame: IRQ clear, 0
  LANE state, 0
  LANE tx
  WAIT 1, lane, cnt_hit
  LANE disable
  LANE clrcnt
  JMP always, rearm
"""

TX_GEN_ASM = """\
; 10BASE-T frame source, engine 1. Lane 1: nrz table, P = 1, LSR threshold 32, CRC32 (poly 0x04C11DB7,
; width 32), no pad. Engine 0 transmits what this engine pushes into its TX FIFO. The host preloads four
; words (destination, source, EtherType, and 2 payload bytes) into this engine's TX FIFO. The engine
; sends the preamble and SFD, passes the host words, generates 11 words (44 bytes, each a byte repeated
; four times, counting up from %(pat0)#04x), and sends the FCS from lane 1's CRC register.
  SET y, 0
  MOV x, ~y
  MOV crc, x
  LANE crcon
  LANE tx
  SET x, 0x5555
  SET y, 0xD555
  IN x, 16
  IN x, 16
  PUSH other
  IRQ set, 0
  IN x, 16
  IN y, 16
  PUSH other
  SET y, 3
hdr: WAIT 1, lane, lsr_empty
  PULL
  MOV lsr, osr
  MOV isr, osr
  PUSH other
  JMP y--, hdr
  SET x, %(pat0)d
  SET y, 10
gen: WAIT 1, lane, lsr_empty
  IN x, 8
  IN x, 8
  IN x, 8
  IN x, 8
  MOV lsr, isr
  PUSH other
  ADD x, 1
  JMP y--, gen
  WAIT 1, lane, lsr_empty
  MOV x, ~crc
  MOV isr, ::x
  PUSH other
end: JMP always, end
"""

TX_PAT0 = 0x40


def tx_prog():
  return asm.assemble(tx_asm())


def tx_asm():
  return TX_ASM % {"passes": NLP_PASSES - 1}


def tx_gen_asm():
  return TX_GEN_ASM % {"pat0": TX_PAT0}


def tx_gen_prog():
  return asm.assemble(tx_gen_asm())


class Rx:
  """Receiver firmware text with the cycle accounting for the timed LSR reads.

  b is the clock of the lane step that sees the boundary edge before the last SFD bit (event). Each
  stored bit is a mid-bit edge: the last SFD bit at b + 3, destination bit k at b + 9 + 6k. Word j
  (bits 32j to 32j + 31) is complete from b + 9 + 6 (32j + 31) and the next bit lands 6 clocks later, so
  the LSR is read at b + 198 + 192 j, the middle of that window."""

  READ0 = 198  # ticks after the event tick minus 1: see first_wait
  WORD = 192

  def __init__(self, mac):
    self.mac = bytes(mac)
    self.lines = []

  def emit(self, text):
    self.lines.append("  " + text)

  def label(self, name):
    self.lines.append(name + ":")

  def gap(self, m, target, early):
    """Wait for the event (early end) or time out so that the read after it lands `target` ticks after
    the previous read; m instructions (ticks) have run since that read."""
    d = target - m - 4
    assert 0 < d <= 65535
    self.emit("SET t, %d" % d)
    self.emit("WAIT 1, lane, event, tmo")
    nxt = "r%d" % len(self.lines)
    self.emit("JMP to, " + nxt)
    self.emit("JMP always, " + early)
    self.label(nxt)

  def build(self):
    lo = int.from_bytes(self.mac[:4], "little")
    hi = int.from_bytes(self.mac[4:], "little")
    e = self.emit
    e("SET x, %#x" % (lo & 0xFFFF))
    e("SET y, %#x" % (lo >> 16))
    e("IN x, 16")
    e("IN y, 16")
    e("MOV x, isr")
    e("SET y, 0")
    e("MOV y, ~y")
    e("MOV crc, y")
    e("LANE crcoff")
    e("LANE state, 0")
    e("LANE clrcnt")
    e("LANE clrevent")
    e("LANE rx")
    e("WAIT 1, lane, event")
    e("MOV osr, time")
    e("LANE clrevent delay=2")
    e("LANE crcon")
    # first read: event tick b + 1; SET t at b + 7; WAIT b + 8 .. b + 8 + d; JMP to; read at b + 10 + d
    e("SET t, %d" % (self.READ0 - 10))
    e("WAIT 1, lane, event, tmo")
    e("JMP to, rd0")
    e("JMP always, early_n")
    self.label("rd0")
    e("MOV y, lsr")
    e("MOV isr, y")
    e("PUSH")
    e("JMP x!=y, bc0")
    self.gap(3, self.WORD, "early_n")
    self.compare("u", hi)
    self.label("bc0")
    e("SET x, 0")
    e("MOV x, ~x")
    e("JMP x!=y, nomatch")
    self.gap(6, self.WORD, "early_n")
    self.compare("b", 0xFFFF)
    self.label("nomatch")
    self.gap(6, self.WORD, "early_n")
    self.compare("n", None)
    for da in "nub":
      self.tail(da)
    self.label("hold")
    e("JMP always, hold")
    return "\n".join(self.lines) + "\n"

  def compare(self, da, hi):
    """Read word 1 at the same tick for every path, push it, and compare its low 16 bits with the
    expected address half; every path leaves 12 ticks after the read before the tail starts."""
    e = self.emit
    e("MOV y, lsr")
    e("MOV isr, y")
    e("PUSH")
    if hi is None:
      for _ in range(8):
        e("SET x, 0")
      e("JMP always, tail_n delay=1")
      return
    e("IN y, 16")
    e("MOV y, isr")
    e("SET x, 0")
    e("MOV isr, x")
    e("SET x, %#x" % hi)
    e("IN x, 16")
    e("MOV x, isr")
    e("JMP x!=y, tail_n delay=1")
    e("JMP always, tail_%s" % da)

  def tail(self, da):
    e = self.emit
    flags = {"n": 0, "u": 2, "b": 6}[da]
    self.label("tail_" + da)
    # 11 ticks since the read of word 1 (JMP always counts as the 12th)
    self.gap(11, self.WORD, "early_" + da)
    e("MOV y, lsr")
    e("MOV isr, y")
    e("PUSH")
    self.gap(3, self.WORD, "early_" + da)
    e("MOV y, lsr")
    e("MOV isr, y")
    e("PUSH")
    e("WAIT 1, lane, event")
    e("LANE disable")
    self.fcs("full_" + da, flags | 8)
    self.label("early_" + da)
    e("LANE disable")
    self.fcs("early_" + da, flags)

  def fcs(self, tag, flags):
    e = self.emit
    e("SET x, %#x" % (CRC32_RESIDUE & 0xFFFF))
    e("SET y, %#x" % (CRC32_RESIDUE >> 16))
    e("IN x, 16")
    e("IN y, 16")
    e("MOV y, isr")
    e("MOV x, crc")
    e("JMP x!=y, bad_" + tag)
    e("SET t, %d" % (flags | 1))
    e("JMP always, fin_" + tag)
    self.label("bad_" + tag)
    e("SET t, %d" % flags)
    self.label("fin_" + tag)
    e("MOV x, time")
    e("IRQ set, 7")
    e("JMP always, hold")


def rx_asm(mac):
  r = Rx(mac)
  r.lines.append("; 10BASE-T receiver, engine 0, DIV 1. Setup as in rx_setup: lane 0 with the eth_rx table (P = 1,\n"
                 "; sample every clock), sel1 = counter hit, K = 5, LSR threshold 32 LSB first, no FIFO attach, CRC32\n"
                 "; 0x04C11DB7 width 32. RD on logical input 0. The table raises the event at the boundary edge before\n"
                 "; the last SFD bit (b) and again when the line has been quiet for two K intervals (end of frame).\n"
                 "; The LSR is read at b + 198 + 192 j, the middle of the window in which word j is complete: the\n"
                 "; four words go to the RX FIFO, the first two are compared with the station address (the\n"
                 "; address is in the immediates, generated by rx_asm) and with broadcast.\n"
                 "; Report: T flags (1 FCS good, 2 address match, 4 broadcast, 8 four words read), X end stamp, OSR\n"
                 "; SFD stamp, lane CRC register (0xC704DD7B for a good frame); IRQ 7 is set when done.")
  return r.build()


def rx_prog(mac):
  return asm.assemble(rx_asm(mac))


# ---- Independent 802.3 encoder -------------------------------------------------------------------

PREAMBLE_SFD = bytes([0x55] * 7 + [0xD5])


def make_frame(da, sa, ethertype, payload):
  """Destination, source, type, payload padded to 46 bytes, FCS (zlib.crc32, little endian)."""
  payload = bytes(payload) + bytes(max(0, 46 - len(payload)))
  body = bytes(da) + bytes(sa) + ethertype.to_bytes(2, "big") + payload
  return body + zlib.crc32(body).to_bytes(4, "little")


def half_bits(data):
  """Manchester, least significant bit of each byte first: the first half of a bit cell is the
  complement of the bit, the second half is the bit."""
  out = []
  for byte in data:
    for i in range(8):
      b = (byte >> i) & 1
      out += [1 - b, b]
  return out


def frame_halves(frame, tp_idl_halves=6):
  """Line levels per half bit for preamble, SFD, frame, and TP_IDL (positive, then idle low). The
  positive hold after the last data transition is at least tp_idl_halves half bits."""
  halves = half_bits(PREAMBLE_SFD + bytes(frame))
  if halves[-1] == 0:
    halves.append(1)
    hold = tp_idl_halves - 1
  else:
    hold = tp_idl_halves - 1
  return halves + [1] * hold + [0]


def wave_frame(halves, start, ppm=0.0):
  """Level function of time (clocks, relative to begin): half bit k spans start + k*h to start + (k+1)*h."""
  h = CLK_PER_HALF * (1 + ppm * 1e-6)

  def level(t):
    k = int((t - start) // h) if t >= start else -1
    return halves[k] if 0 <= k < len(halves) else 0
  return level


def wave_nlp(starts, width=NLP_WIDTH):
  def level(t):
    return int(any(0 <= t - s < width for s in starts))
  return level


def wave_or(*fns):
  return lambda t: int(any(f(t) for f in fns))


class WaveSource:
  """Drives ui_in[RD_UI_BIT] from level(t - t0); t0 is set by begin()."""

  def __init__(self, rig, level, bit=RD_UI_BIT):
    self.level, self.bit, self.t0 = level, bit, None
    rig.drive_ui(bit, 0)
    rig.devices.append(self)

  def begin(self, rig):
    self.t0 = rig.t

  def step(self, rig):
    if self.t0 is not None:
      rig.drive_ui(self.bit, self.level(rig.t - self.t0))


# ---- Independent transmit decoder ----------------------------------------------------------------

def differential(trace, start=0, stop=None):
  """Per clock: +1, -1, or 0 from TD+ and TD-, asserting both pads are driven."""
  out, driven = [], False
  for _, uio, oe in trace[start:stop]:
    if (oe & 3) == 3:
      driven = True
    assert driven or (oe & 3) == 0, "TD pads half driven"
    assert not driven or (oe & 3) == 3, "TD pads released"
    out.append(((uio >> 0) & 1) - ((uio >> 1) & 1) if driven else 0)
  return out


def decode_frame(diff, t0, nbytes):
  """Reads nbytes of Manchester from t0 (the first nonzero clock): half-bit cells of 3 clocks, sampled in
  the middle, each bit cell must have a mid-bit transition."""
  bits = []
  for n in range(8 * nbytes):
    first = diff[t0 + 6 * n + 1]
    second = diff[t0 + 6 * n + 4]
    assert first and second and first != second, "no mid-bit transition in bit %d" % n
    bits.append(1 if second > 0 else 0)
  return bytes(sum(bits[8 * i + m] << m for m in range(8)) for i in range(nbytes))


def check_cells(diff, t0, nbits):
  """Every bit cell edge sits on the 3-clock grid: no level change except at multiples of 3 from t0."""
  for i in range(t0 + 1, t0 + 6 * nbits):
    if diff[i] != diff[i - 1]:
      assert (i - t0) % 3 == 0, "edge off the half-bit grid at clock %d" % i


def link_pulses(diff):
  """Rising edges (start clock, width in clocks) of isolated positive pulses."""
  out, i = [], 0
  while i < len(diff):
    if diff[i] > 0 and (i == 0 or diff[i - 1] <= 0):
      j = i
      while j < len(diff) and diff[j] > 0:
        j += 1
      out.append((i, j - i))
      i = j
    else:
      i += 1
  return out


# ---- Scenarios -----------------------------------------------------------------------------------

async def tx_setup(rig):
  code = tx_table()
  await rig.owner(TD_PLUS_PAD, 0, 0)
  await rig.owner(TD_MINUS_PAD, 0, 1)
  await lane_setup(rig, 0, code, TX_OUTMAP, p=CLK_PER_HALF, lsr_t=32, attach=True, sel1=lct.SEL_HIT,
                   sel2=lct.SEL_LSR_EMPTY, k=HIT_K)
  await rig.engine_cfg(0, 1)
  await rig.load(0, tx_prog())
  nrz = lct.nrz().tx.table
  await lane_setup(rig, 1, nrz, lct.nrz().outmap, p=1, lsr_t=32, crc=(CRC32_POLY, 32))
  await rig.engine_cfg(1, 1)
  await rig.load(1, tx_gen_prog())


def tx_expected_frame(header_words_bytes):
  """Header (60-byte body prefix: 14 bytes + 2 payload bytes) as the host supplies it, plus generated
  payload and FCS: the frame the firmware must produce."""
  body = bytes(header_words_bytes)
  assert len(body) == 16
  for k in range(11):
    body += bytes([(TX_PAT0 + k) & 0xFF]) * 4
  return body + zlib.crc32(body).to_bytes(4, "little")


async def scn_eth_tx_frame(rig, header=None, start_gap=1000):
  """Engine 0 sends link pulses; the host starts engine 1 after start_gap clocks, which sends a minimum
  frame: 8 bytes preamble and SFD, 60 body bytes (16 from the host, 44 generated), 4 bytes FCS."""
  if header is None:
    header = bytes.fromhex("0200000000aa" "0200000000bb" "0800") + bytes([0xC0, 0xDE])
  await rig.fresh()
  await tx_setup(rig)
  for i in range(4):
    await rig.tx_put(1, int.from_bytes(header[4 * i:4 * i + 4], "little"))
  await rig.start(0)
  await rig.cycle(start_gap)
  t_req = rig.t
  await rig.start(1)
  t_run = rig.t
  await rig.run_until(lambda: rig.t > t_run + 8 * 6 * 72 + 400, 10 ** 6)
  diff = differential(rig.trace)
  pulses = link_pulses(diff[:t_req])
  assert pulses == [(pulses[0][0], NLP_WIDTH)], pulses
  t0 = next(i for i in range(t_req, len(diff)) if diff[i] != 0)
  want = PREAMBLE_SFD + tx_expected_frame(header)
  got = decode_frame(diff, t0, len(want))
  assert got == want, (got.hex(), want.hex())
  check_cells(diff, t0, 8 * len(want))
  assert zlib.crc32(got[8:-4]) == int.from_bytes(got[-4:], "little")
  assert len(got) - 8 == 64
  end = t0 + 6 * 8 * len(want)
  idle = next(i for i in range(end, len(diff)) if diff[i] == 0)
  last = max(i for i in range(t0 + 1, idle) if diff[i] != diff[i - 1])
  assert diff[idle - 1] > 0 and idle - last >= TP_IDL_MIN_CLOCKS, (idle, last)
  assert all(d == 0 for d in diff[idle:])
  assert await rig.err() == 0
  return {"frame": got.hex(), "tp_idl_clocks": idle - last, "pulse_widths": [w for _, w in pulses]}


async def scn_eth_tx_nlp(rig, intervals=2):
  """Idle: link test pulses only. Returns their start clocks and widths."""
  await rig.fresh()
  await tx_setup(rig)
  await rig.start(0)
  interval = NLP_PASSES * 65539
  await rig.cycle(intervals * interval + 200)
  diff = differential(rig.trace)
  pulses = link_pulses(diff)
  assert len(pulses) == intervals + 1, pulses
  assert all(w == NLP_WIDTH for _, w in pulses), pulses
  gaps = [b[0] - a[0] for a, b in zip(pulses, pulses[1:])]
  assert all(8 * 60000 <= g <= 24 * 60000 for g in gaps), gaps
  return {"pulse_widths": [w for _, w in pulses], "gaps": gaps}


RX_MAC = bytes.fromhex("0200000000aa")
RX_FLAG_FCS, RX_FLAG_MATCH, RX_FLAG_BCAST, RX_FLAG_FULL = 1, 2, 4, 8


async def rx_setup(rig, mac=RX_MAC):
  await rig.insel(0, 0, RD_PAD)
  code = rx_table()
  await lane_setup(rig, 0, code, TX_OUTMAP, p=1, s=0, sync=(SYNC_NONE, 0, 1), sel1=lct.SEL_HIT, k=HIT_K,
                   lsr_t=32, lsb_first=True, attach=False, crc=(CRC32_POLY, 32))
  await rig.engine_cfg(0, 1)
  await rig.load(0, rx_prog(mac))


async def scn_eth_rx(rig, frame, ppm=0.0, mac=RX_MAC, lead=300, tp_idl_halves=6):
  """Receive one frame (preamble, SFD, frame bytes, TP_IDL) from the independent encoder on RD. The
  report: flags in T, the engine's end timestamp in X and SFD timestamp in OSR, the lane CRC register,
  and the first four words of the frame in the RX FIFO."""
  await rig.fresh()
  await rx_setup(rig, mac)
  halves = frame_halves(frame, tp_idl_halves)
  src = WaveSource(rig, wave_frame(halves, lead, ppm))
  await rig.start(0)
  src.begin(rig)
  total = int(lead + (len(halves) + 4) * CLK_PER_HALF * (1 + abs(ppm) * 1e-6)) + 1500
  await rig.cycle(total)
  assert await rig.status() & 4, "firmware did not finish"
  words = await rig.rx_drain(0)
  t = (await rig.read(0x4028))[0]
  x = (await rig.read(0x4020))[0]
  osr = (await rig.read(0x402C))[0]
  crc = (await rig.read(0x5034))[0]
  err = await rig.err()
  return {"flags": t, "ticks": (x - osr) & 0xFFFFFFFF, "crc": crc, "words": words, "err": err}


# ---- Link integrity receive (clause 14.2.1.4 style monitor), engine 1 -------------------------------

class Link:
  """Polling monitor on logical input 0 at DIV 1: a two-instruction loop samples RD every 2 clocks, so a
  100 ns pulse (6 clocks) is always seen. T counts the pulses still needed."""

  def __init__(self):
    self.lines = []
    self.n = 0

  def e(self, text):
    self.lines.append("  " + text)

  def label(self, name):
    self.lines.append(name + ":")

  def uid(self):
    self.n += 1
    return self.n

  def load(self, clocks):
    n = clocks // 2
    self.e("SET x, %d" % (n & 0xFFFF))
    self.e("SET y, %d" % (n >> 16))
    self.e("IN x, 16")
    self.e("IN y, 16")
    self.e("MOV y, isr")

  def pulse_end(self):
    k = self.uid()
    self.e("SET y, 63")
    self.label("pe%d" % k)
    self.e("JMP pin, ph%d" % k)
    self.e("JMP always, pd%d" % k)
    self.label("ph%d" % k)
    self.e("JMP y--, pe%d" % k)
    self.label("pd%d" % k)

  def report(self, code):
    self.e("SET x, %d" % code)
    self.e("MOV isr, x")
    self.e("PUSH")
    self.e("MOV isr, time")
    self.e("PUSH")

  def build(self):
    e = self.e
    self.lines.append("; 10BASE-T link integrity monitor, engine 1, DIV 1, RD on logical input 0.\n"
                      "; Generated by protocols_eth.Link; windows in clocks: min %d, max %d, loss %d, count %d."
                      % (LINK_TEST_MIN, LINK_TEST_MAX, LINK_LOSS, LC_MAX))
    self.label("init")
    e("SET t, %d" % LC_MAX)
    self.label("idle")
    e("JMP pin, first")
    e("JMP always, idle")
    self.label("first")
    self.pulse_end()
    self.label("min")
    self.load(LINK_TEST_MIN)
    self.label("minl")
    e("JMP pin, early")
    e("JMP y--, minl")
    self.load(LINK_TEST_MAX - LINK_TEST_MIN)
    self.label("maxl")
    e("JMP pin, got")
    e("JMP y--, maxl")
    e("JMP always, init")
    self.label("early")
    self.pulse_end()
    e("SET t, %d" % LC_MAX)
    e("JMP always, min")
    self.label("got")
    self.pulse_end()
    e("MOV x, t")
    e("ADD x, -1")
    e("MOV t, x")
    e("JMP !x, passed")
    e("JMP always, min")
    self.label("passed")
    self.report(1)
    self.label("hold")
    self.load(LINK_LOSS)
    self.label("holdl")
    e("JMP pin, act")
    e("JMP y--, holdl")
    self.report(0)
    e("JMP always, init")
    self.label("act")
    self.pulse_end()
    e("JMP always, hold")
    return "\n".join(self.lines) + "\n"


def link_asm():
  return Link().build()


def link_prog():
  return asm.assemble(link_asm())


async def scn_eth_link(rig, starts, run_clocks):
  """Link pulses (100 ns, start clocks given) on RD for run_clocks. Reports (code, timestamp) words from
  engine 1: code 1 link pass, 0 link fail after a pass; also returns T (pulses still needed)."""
  await rig.fresh()
  await rig.insel(1, 0, RD_PAD)
  await rig.engine_cfg(1, 1)
  await rig.load(1, link_prog())
  src = WaveSource(rig, wave_nlp(starts))
  await rig.start(1)
  src.begin(rig)
  t0 = rig.t
  while rig.t < t0 + run_clocks:
    await rig.cycle(min(100000, t0 + run_clocks - rig.t))
    rig.trace.clear()
  words = await rig.rx_drain(1)
  t = (await rig.read(0x4128))[0]
  events = [(words[i], words[i + 1] - t0) for i in range(0, len(words), 2)]
  return {"events": events, "needed": t}


# ---- Receive cases with checks -------------------------------------------------------------------

RX_SA = bytes.fromhex("0200000000bb")
RX_TICKS_OFFSET = 22  # clocks from the SFD stamp to the end stamp beyond 6 clocks per stored bit


def raw_frame(n, da=RX_MAC, flip=None):
  """n-byte frame (FCS included) with a counting payload; flip = byte index to corrupt after the FCS."""
  body = (bytes(da) + RX_SA + b"\x08\x00" + bytes((i * 7 + 1) & 0xFF for i in range(2000)))[:n - 4]
  f = bytearray(body + zlib.crc32(body).to_bytes(4, "little"))
  if flip is not None:
    f[flip] ^= 0x10
  return bytes(f)


RX_CASES = {
  "good64": dict(n=64),
  "good1518": dict(n=1518),
  "good_broadcast": dict(n=64, da=b"\xff" * 6),
  "other_address": dict(n=64, da=bytes.fromhex("0200000000ab")),
  "bad_fcs": dict(n=64, flip=30),
  "runt40": dict(n=40),
  "runt12": dict(n=12),
}


def rx_length(ticks):
  """Frame length in bytes from the stamps: 48 clocks per byte, correct to 0.5 byte up to about 330 ppm at 1518 bytes."""
  return (ticks - RX_TICKS_OFFSET + 24) // 48


async def scn_eth_rx_case(rig, name, ppm=0.0, lead=300):
  case = RX_CASES[name]
  frame = raw_frame(case["n"], case.get("da", RX_MAC), case.get("flip"))
  r = await scn_eth_rx(rig, frame, ppm=ppm, lead=lead)
  good_fcs = zlib.crc32(frame[:-4]) == int.from_bytes(frame[-4:], "little") and "flip" not in case
  assert r["err"] == 0
  assert bool(r["flags"] & RX_FLAG_FCS) == good_fcs, (name, r)
  assert (r["crc"] == CRC32_RESIDUE) == good_fcs
  if len(frame) >= 12:
    assert bool(r["flags"] & RX_FLAG_MATCH) == (case.get("da", RX_MAC) in (RX_MAC, b"\xff" * 6)), (name, r)
  assert bool(r["flags"] & RX_FLAG_BCAST) == (case.get("da") == b"\xff" * 6)
  assert bool(r["flags"] & RX_FLAG_FULL) == (len(frame) >= 16)
  first = [int.from_bytes(frame[i:i + 4].ljust(4, b"\0"), "little") for i in range(0, min(16, len(frame)), 4)]
  assert r["words"][:len(first)] == first or len(frame) < 16, (name, r["words"], first)
  if abs(ppm) <= 100:  # the stamp length drifts 7.3 clocks per 100 ppm over 1518 bytes
    assert rx_length(r["ticks"]) == len(frame), (name, r["ticks"], len(frame))
  return r


# ---- ARP responder: receive, decide, and reply from one load (both engines, both lanes) ------------
# Engine 0 and lane 0 receive as in Rx and check a broadcast ARP request (RFC 826) for ARP_IP on the fly.
# Engine 1 and lane 1 send link pulses and the reply; lane 1 computes the FCS of what it sends.
# Per received frame engine 0 pushes exactly four words to engine 1 and sets IRQ 0: the reply's words
# 0 and 9 and the low half of word 10 (they carry the requester's MAC and IP), then the address engine
# 1 continues at (reply or rearm). Reply words (little endian): 0 = SHA[0:4], 1 = SHA[4:6] MAC[0:2],
# 2 = MAC[2:6], 3 = 08 06 00 01, 4 = 08 00 06 04, 5 = 00 02 MAC[0:2], 6 = MAC[2:6], 7 = IP, 8 = SHA[0:4],
# 9 = SHA[4:6] SPA[0:2], 10 = SPA[2:4] 00 00, 11 to 14 = 0, then the FCS.

ARP_MAC = RX_MAC
ARP_IP = bytes([10, 0, 0, 42])
FCS_WAIT = 189  # clocks from the last zero word's load to MOV x, ~crc: one clock after the last data bit
IFG_CLOCKS = 96 * CLK_PER_BIT  # 802.3 4.4.2: interframe gap, 96 bit times
IFG_WAIT = 600  # clocks engine 1 waits before the preamble; with engine 0's end detection the gap exceeds IFG_CLOCKS


def le32(b):
  return int.from_bytes(bytes(b), "little")


class ArpRx(Rx):
  def set32(self, value):
    """X = value, through the ISR: 5 ticks."""
    self.emit("SET x, %#x" % (value & 0xFFFF))
    self.emit("IN x, 16")
    self.emit("SET x, %#x" % (value >> 16))
    self.emit("IN x, 16")
    self.emit("MOV x, isr")

  def build(self, reply, rearm):
    e, W = self.emit, self.WORD
    mac, ip = ARP_MAC, ARP_IP
    self.label("arm")
    e("SET y, 0")
    e("MOV y, ~y")
    e("MOV crc, y")
    e("LANE crcoff")
    e("LANE state, 0")
    e("LANE clrcnt")
    e("LANE clrevent")
    e("LANE rx")
    e("WAIT 1, lane, event")
    e("MOV osr, time")
    e("LANE clrevent delay=2")
    e("LANE crcon")
    e("SET t, %d" % (self.READ0 - 10))
    e("WAIT 1, lane, event, tmo")
    e("JMP to, rd0")
    e("JMP always, rej0")
    self.label("rd0")
    e("MOV y, lsr")  # word 0: broadcast
    e("SET x, 0")
    e("MOV x, ~x")
    e("JMP x!=y, rej0")
    self.gap(3, W, "rej0")
    e("MOV y, lsr")  # word 1: FF FF SHA[0:2]
    e("MOV osr, y")
    e("OUT x, 16")
    e("SET y, 0xFFFF")
    e("JMP x!=y, rej0")
    self.gap(4, W, "rej0")
    e("MOV y, lsr")  # word 2: SHA[2:6]; reply word 0 = SHA[0:4]
    e("MOV x, osr")
    e("IN x, 16")
    e("IN y, 16")
    e("PUSH other")
    e("MOV osr, y")
    self.gap(5, W, "rej1")
    for want in (le32(b"\x08\x06\x00\x01"), le32(b"\x08\x00\x06\x04")):  # words 3, 4
      e("MOV y, lsr")
      self.set32(want)
      e("JMP x!=y, rej1")
      self.gap(6, W, "rej1")
    e("MOV y, lsr")  # word 5: operation 1 (request)
    e("IN y, 16")
    e("IN null, 16")
    e("MOV y, isr")
    e("SET x, 0x0100")
    e("JMP x!=y, rej1")
    self.gap(5, 2 * W, "rej1")
    e("MOV y, lsr")  # word 7: SPA; reply word 9 = SHA[4:6] SPA[0:2], word 10 = SPA[2:4]
    e("OUT null, 16")
    e("OUT x, 16")
    e("IN x, 16")
    e("IN y, 16")
    e("PUSH other")
    e("MOV osr, y")
    e("OUT null, 16")
    e("OUT x, 16")
    e("MOV isr, x")
    e("PUSH other")
    self.gap(10, 2 * W, "rej3")
    e("MOV y, lsr")  # word 9: TPA[0:2] in the high half
    e("MOV osr, y")
    e("OUT null, 16")
    e("OUT x, 16")
    e("SET y, %#x" % le32(ip[:2] + b"\0\0"))
    e("JMP x!=y, rej3")
    self.gap(5, W, "rej3")
    e("MOV y, lsr")  # word 10: TPA[2:4] in the low half
    e("MOV osr, y")
    e("OUT x, 16")
    e("SET y, %#x" % le32(ip[2:] + b"\0\0"))
    e("JMP x!=y, rej3")
    e("WAIT 1, lane, event")
    e("LANE disable")
    e("SET x, %#x" % (CRC32_RESIDUE & 0xFFFF))
    e("SET y, %#x" % (CRC32_RESIDUE >> 16))
    e("IN x, 16")
    e("IN y, 16")
    e("MOV y, isr")
    e("MOV x, crc")
    e("JMP x!=y, rej3")
    e("SET x, %d" % reply)
    e("MOV isr, x")
    e("PUSH other")
    e("IRQ set, 0")
    e("JMP always, arm")
    # Rejected or cut short: pad to four words, then wait for the end of the frame.
    self.label("rej0")
    e("PUSH other")
    self.label("rej1")
    e("PUSH other")
    e("PUSH other")
    self.label("rej3")
    e("SET x, %d" % rearm)
    e("MOV isr, x")
    e("PUSH other")
    e("IRQ set, 0")
    e("WAIT 1, lane, event")
    e("LANE disable")
    e("JMP always, arm")
    return "\n".join(self.lines) + "\n"


def wait_clocks(lines, n):
  while n > 0:
    d = min(n, 32)
    lines.append("  SET x, 0 delay=%d" % (d - 1))
    n -= d


def arp_tx_asm(fcs_wait=FCS_WAIT):
  mac, ip = ARP_MAC, ARP_IP
  L = ["; 10BASE-T ARP responder, engine 1: link pulses and the reply. Lane 1: eth_tx table, P = 3, LSR",
       "; threshold 32, not attached, K = 5, sel1 = counter hit, sel2 = LSR empty, CRC32 0x04C11DB7. TD+ and",
       "; TD- on logical pins 0 and 1, DIV 1. Engine 0 (eth_arp_rx.asm) pushes four words and sets IRQ 0 per",
       "; received frame; the fourth is the address to continue at. The FCS is loaded one clock after the",
       "; lane takes the last data bit, which the timed wait before MOV x, ~crc arranges.",
       "  SET pindirs, 3",
       "  SET pins, 0",
       "nlp: SET pins, 1 delay=5",
       "  SET pins, 0",
       "rearm: SET x, %d" % (NLP_PASSES - 1),
       "wait: SET t, 65535",
       "  WAIT 1, irq, 0, tmo",
       "  JMP to, again",
       "  JMP always, frame",
       "again: JMP x--, wait",
       "  JMP always, nlp",
       "frame: IRQ clear, 0",
       "  PULL",
       "  MOV y, osr",
       "  PULL",
       "  MOV isr, osr",
       "  PULL",
       "  MOV t, osr",
       "  PULL",
       "  OUT pc, 8",
       "reply: MOV osr, isr"]
  wait_clocks(L, IFG_WAIT)
  L.extend([
       "  SET x, 0",
       "  MOV x, ~x",
       "  MOV crc, x",
       "  LANE crcoff",
       "  SET x, 0x5555",
       "  IN x, 16",
       "  IN x, 16",
       "  LANE state, 0",
       "  MOV lsr, isr",
       "  LANE tx",
       "  SET x, 0x5555",
       "  IN x, 16",
       "  SET x, 0xD555",
       "  IN x, 16",
       "  WAIT 1, lane, lsr_empty",
       "  MOV lsr, isr",
       "  WAIT 1, lane, lsr_empty",
       "  MOV lsr, y",
       "  LANE crcon"])

  def const(v):
    L.extend(["  SET x, %#x" % (v & 0xFFFF), "  IN x, 16", "  SET x, %#x" % (v >> 16), "  IN x, 16",
              "  WAIT 1, lane, lsr_empty", "  MOV lsr, isr"])
  L.extend(["  MOV x, osr", "  IN x, 16", "  SET x, %#x" % le32(mac[:2] + b"\0\0"), "  IN x, 16",
            "  WAIT 1, lane, lsr_empty", "  MOV lsr, isr"])
  const(le32(mac[2:]))
  const(le32(b"\x08\x06\x00\x01"))
  const(le32(b"\x08\x00\x06\x04"))
  const(le32(b"\x00\x02" + mac[:2]))
  const(le32(mac[2:]))
  const(le32(ip))
  L.extend(["  WAIT 1, lane, lsr_empty", "  MOV lsr, y",
            "  WAIT 1, lane, lsr_empty", "  MOV lsr, osr",
            "  WAIT 1, lane, lsr_empty", "  MOV lsr, t",
            "  SET x, 0",
            "  SET y, 3",
            "zero: WAIT 1, lane, lsr_empty",
            "  MOV lsr, x",
            "  JMP y--, zero"])
  wait_clocks(L, fcs_wait)
  L.extend(["  MOV x, ~crc",
            "  MOV lsr, ::x",
            "  WAIT 1, lane, cnt_hit",
            "  LANE disable",
            "  LANE crcoff",
            "  LANE clrcnt",
            "  JMP always, rearm"])
  return "\n".join(L) + "\n"


def arp_rx_asm():
  t = asm.parse(arp_tx_asm()).labels
  r = ArpRx(ARP_MAC)
  r.lines.append("; 10BASE-T ARP responder, engine 0: receives as eth_rx.asm (same lane 0 setup, DIV 1) and checks a\n"
                 "; broadcast ARP request for %s on the fly. Per frame it pushes four words to engine 1 and sets\n"
                 "; IRQ 0: reply words 0, 9, and 10 (requester MAC and IP), then the address engine 1 continues at:\n"
                 "; %d (reply) when every check and the FCS pass, else %d (rearm)." % (
                   ".".join(map(str, ARP_IP)), t["reply"], t["rearm"]))
  return r.build(t["reply"], t["rearm"])


def arp_rx_prog():
  return asm.assemble(arp_rx_asm())


def arp_tx_prog(fcs_wait=FCS_WAIT):
  return asm.assemble(arp_tx_asm(fcs_wait))


def arp_request(sha, spa, tpa, da=b"\xff" * 6):
  """RFC 826 request for tpa from (sha, spa), in an Ethernet frame padded to 60 bytes, with FCS."""
  arp = b"\x00\x01\x08\x00\x06\x04\x00\x01" + bytes(sha) + bytes(spa) + bytes(6) + bytes(tpa)
  return make_frame(da, sha, 0x0806, arp)


def arp_reply(request):
  """The reply RFC 826 prescribes to a request for ARP_IP: sender and target swapped, our MAC filled in."""
  sha, spa = request[22:28], request[28:32]
  arp = b"\x00\x01\x08\x00\x06\x04\x00\x02" + ARP_MAC + ARP_IP + sha + spa
  return make_frame(sha, ARP_MAC, 0x0806, arp)


async def arp_setup(rig, fcs_wait=FCS_WAIT):
  await rig.insel(0, 0, RD_PAD)
  await lane_setup(rig, 0, rx_table(), TX_OUTMAP, p=1, s=0, sync=(SYNC_NONE, 0, 1), sel1=lct.SEL_HIT, k=HIT_K,
                   lsr_t=32, lsb_first=True, attach=False, crc=(CRC32_POLY, 32))
  await rig.engine_cfg(0, 1)
  await rig.load(0, arp_rx_prog())
  await rig.owner(TD_PLUS_PAD, 1, 0)
  await rig.owner(TD_MINUS_PAD, 1, 1)
  await lane_setup(rig, 1, tx_table(), TX_OUTMAP, p=CLK_PER_HALF, lsr_t=32, attach=False, sel1=lct.SEL_HIT,
                   sel2=lct.SEL_LSR_EMPTY, k=HIT_K, crc=(CRC32_POLY, 32))
  await rig.engine_cfg(1, 1)
  await rig.load(1, arp_tx_prog(fcs_wait))


ARP_PEER_MAC = bytes.fromhex("0200000000bb")
ARP_PEER_IP = bytes([10, 0, 0, 7])
ARP_CASES = {
  "request": dict(),
  "other_ip": dict(tpa=bytes([10, 0, 0, 43])),
  "bad_fcs": dict(flip=40),
  "not_arp": dict(ethertype=0x0800),
  "unicast_other": dict(da=bytes.fromhex("0200000000cc")),
}


def arp_case_frame(name):
  c = ARP_CASES[name]
  f = arp_request(ARP_PEER_MAC, ARP_PEER_IP, c.get("tpa", ARP_IP), c.get("da", b"\xff" * 6))
  if "ethertype" in c:
    body = f[:12] + c["ethertype"].to_bytes(2, "big") + f[14:-4]
    f = body + zlib.crc32(body).to_bytes(4, "little")
  if "flip" in c:
    f = f[:c["flip"]] + bytes([f[c["flip"]] ^ 0x10]) + f[c["flip"] + 1:]
  return f


async def scn_eth_arp(rig, names=("request",), lead=2000, spacing=12000, fcs_wait=FCS_WAIT, ppm=0.0):
  """One load answers ARP: link pulses while idle; each frame in names arrives on RD, spacing clocks apart;
  after each the transmit pair must carry the RFC 826 reply (for a request for ARP_IP) or stay idle."""
  await rig.fresh()
  await arp_setup(rig, fcs_wait)
  frames = [arp_case_frame(n) for n in names]
  halves, starts = [], []
  for f in frames:
    starts.append(lead + len(halves) * CLK_PER_HALF)
    h = frame_halves(f)
    halves += h + [0] * ((spacing - len(h) * CLK_PER_HALF) // CLK_PER_HALF)
  src = WaveSource(rig, wave_frame(halves, lead, ppm))
  await rig.start(0)
  await rig.start(1)
  src.begin(rig)
  t_begin = rig.t
  await rig.cycle(lead + len(halves) * CLK_PER_HALF + 2000)
  diff = differential(rig.trace, t_begin)
  got = []
  for k, f in enumerate(frames):
    lo = starts[k] + len(frame_halves(f)) * CLK_PER_HALF
    hi = starts[k + 1] if k + 1 < len(frames) else len(diff)
    t0 = next((i for i in range(lo, hi) if diff[i] < 0), None)
    if t0 is None:
      got.append(None)
      continue
    want = PREAMBLE_SFD + arp_reply(f)
    rx = decode_frame(diff, t0, len(want))
    check_cells(diff, t0, 8 * len(want))
    assert rx == want, (names[k], rx.hex(), want.hex())
    assert t0 - lo >= IFG_CLOCKS, (names[k], t0 - lo)
    got.append({"delay": t0 - lo, "frame": rx[8:].hex()})
  for n, g in zip(names, got):
    assert (g is not None) == (n == "request"), (n, g)
  pulses = link_pulses(differential(rig.trace)[:t_begin + starts[0]])
  assert pulses and all(w == NLP_WIDTH for _, w in pulses), pulses
  assert await rig.err() == 0
  return {"replies": got}


EXAMPLE_FIRMWARE = {
  "eth_tx.asm": tx_prog,
  "eth_tx_gen.asm": tx_gen_prog,
  "eth_rx.asm": lambda: rx_prog(RX_MAC),
  "eth_link.asm": link_prog,
  "eth_arp_rx.asm": arp_rx_prog,
  "eth_arp_tx.asm": arp_tx_prog,
}
