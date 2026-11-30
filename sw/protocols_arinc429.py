"""ARINC 429 on the Nuntius chip: transmitter on engine 0, receiver on engine 1, a rail model and decoder written
from the specification as remembered, and the scenarios shared by the ISS tests (test_protocols_arinc429.py) and
the RTL cocotb tests (test/test_protocols_arinc429.py).

SOURCE. No ARINC 429 text was available while this module was written; every value below is from memory of
ARINC Specification 429 Part 1 (Mark 33 Digital Information Transfer System) and must be checked against the
document before any claim of conformance. From memory:
  - two-wire bipolar return-to-zero line: a 1 is a HI-state pulse, a 0 a LO-state pulse, each lasting half the bit
    time and followed by NULL for the other half; the model drives the two rails as separate logic levels (HI rail
    high, LO rail high, neither = NULL) and models no voltage levels, rise times or the A/B differential;
  - high speed 100 kbit/s +-1 % with pulses of 5 us +-5 %; low speed 12 to 14.5 kbit/s (12.5 kbit/s used here);
  - a word is 32 bits sent in the order of the bit numbers 1 to 32: the label in bits 1-8 sent most significant
    bit of the octal label first (so the label field is bit-reversed relative to the rest), SDI in bits 9-10, data
    in bits 11-29, SSM in bits 30-31, each of those least significant bit first, and bit 32 an odd-parity bit over
    all 32 bits (the number of ones in the word is odd);
  - at least 4 bit times of NULL between words; here the gap is counted from the end of the last bit's bit time
    (its own half-bit NULL included), which is an interpretation, not a quotation;
  - a receiver must reject a word with wrong parity and one that does not have 32 bits.
Choices that are this design's, not the specification's: the receiver reports every word attempt as two FIFO words
(see rx_prog) and flags rather than drops rejected words; its gap threshold is 4 bit times within about 3 ticks;
it does not check pulse width, rail exclusivity, or bit-rate tolerance (limits in the report).

Pins. Transmit (engine 0): pad 7 (uio[0]) is the HI rail and pad 8 (uio[1]) the LO rail, driven all the time (NULL
is both low). Receive (engine 1): ui[3] is the HI rail and ui[4] the LO rail, high while the line-receiver output
for that state is active. The scenarios wire the transmit pads to the receive pads through the Wire device. An
external ARINC 429 line driver and receiver (for example Holt HI-8585 or HI-3593 class parts) are needed for a
real bus; none is built.

The engine divider is 6, so a tick is 100 ns and a bit is 100 ticks at 100 kbit/s and 800 ticks at 12.5 kbit/s.
"""

import asm
import lct
from protocols import Prog, lane_setup
from protocols_pulse import LSR_EMPTY, delay

DIV = 6
CLK_PER_TICK = DIV
HS_B = 100  # ticks per bit, 100 kbit/s at 60 MHz
LS_B = 800  # 12.5 kbit/s
GAP_BITS = 4  # minimum NULL between words, bit times
HI_PAD, LO_PAD = 7, 8  # engine 0 logical pins 0 and 1
RX_UI_HI, RX_UI_LO = 3, 4  # ui_in bits; engine 1 INSEL pads 0 and 1
TX_SHIFTCFG = 31 | (1 << 5)  # OSR threshold 31, OSR shifts left
RX_SHIFTCFG = (1 << 5) | (1 << 13)  # OSR and ISR shift left

# Receiver report status bits
ST_PARITY, ST_GAP, ST_FRAMING = 1, 2, 4

# ---- Standard model: word layout, rail waveform, decoder (written from the specification as remembered) -------


def arinc_bits(label, sdi=0, data=0, ssm=0, bad_parity=False):
  """The 32 bits of a word in transmission order (bit 1 first). label is the 8-bit value of the octal label
  (0o310 is 0xC8), sent most significant bit first; the other fields are sent least significant bit first."""
  bits = [(label >> i) & 1 for i in range(7, -1, -1)]
  bits += [(sdi >> i) & 1 for i in range(2)]
  bits += [(data >> i) & 1 for i in range(19)]
  bits += [(ssm >> i) & 1 for i in range(2)]
  bits.append((1 - sum(bits) % 2) ^ int(bad_parity))
  return bits


def fields(bits):
  assert len(bits) == 32
  return {"label": sum(b << (7 - i) for i, b in enumerate(bits[:8])),
          "sdi": bits[8] | (bits[9] << 1),
          "data": sum(b << i for i, b in enumerate(bits[10:29])),
          "ssm": bits[29] | (bits[30] << 1),
          "parity_ok": sum(bits) % 2 == 1}


def natural(bits):
  """Bit n of the word (bit 1 first sent) in bit n - 1 of an integer."""
  return sum(b << i for i, b in enumerate(bits))


def bits_of(word):
  return [(word >> i) & 1 for i in range(32)]


def rail_segments(bits, b_clk, lead_clk):
  """(HI level, LO level, clocks) segments of a word after lead_clk clocks of NULL: per bit a pulse of half the
  bit time on the HI rail (1) or the LO rail (0), then NULL."""
  segs = [(0, 0, lead_clk)] if lead_clk else []
  for b in bits:
    segs += [(b, 1 - b, b_clk // 2), (0, 0, b_clk - b_clk // 2)]
  return segs


def rail_levels(trace, bit):
  """Rail level per clock from a uio pad's value and enable."""
  return [((out >> bit) & 1) & ((oe >> bit) & 1) for _, out, oe in trace]


def pulses_of(levels):
  out, start = [], None
  for t, v in enumerate(levels):
    if v and start is None:
      start = t
    elif not v and start is not None:
      out.append((start, t - start))
      start = None
  assert start is None, "rail still high at the end of the trace"
  return out


def decode_rails(hi, lo, b_clk):
  """Words on two per-clock rail level lists. A pulse starts a new word unless it begins within 1.5 bit times of
  the previous pulse's start. Returns dicts with bits (1 for a HI pulse), starts, widths, and, from the second
  word on, gap: clocks of NULL between the end of the previous word's last bit time and this word's first pulse."""
  assert not any(h and l for h, l in zip(hi, lo)), "both rails high together"
  pulses = sorted([(s, w, 1) for s, w in pulses_of(hi)] + [(s, w, 0) for s, w in pulses_of(lo)])
  words = []
  for s, w, bit in pulses:
    if words and s - words[-1]["starts"][-1] <= 1.5 * b_clk:
      cur = words[-1]
    else:
      cur = {"bits": [], "starts": [], "widths": []}
      words.append(cur)
    cur["bits"].append(bit)
    cur["starts"].append(s)
    cur["widths"].append(w)
  for prev, cur in zip(words, words[1:]):
    cur["gap"] = cur["starts"][0] - (prev["starts"][-1] + b_clk)
  return words


def expected_status(bits, gap_bits, cut=False):
  """What a receiver following the rules above reports for a word that arrived after gap_bits of NULL."""
  st = ST_GAP if gap_bits < GAP_BITS else 0
  if cut:
    return st | ST_FRAMING
  return st | (0 if sum(bits) % 2 == 1 else ST_PARITY)


# ---- Transmitter ------------------------------------------------------------------------------------------------


def tx_prog(b=HS_B):
  """Engine 0, DIV 6 (a tick is 100 ns), b ticks per bit. FIFO word: bit n - 1 is word bit n (bit 1 first sent),
  so the label byte is in the order of the standard's bit numbers (see natural()); bit 31 is 1 to invert the
  parity bit (error injection). The OSR is bit-reversed so that left shifts send bit 1 first. The lane's 1-bit
  CRC register is the XOR of all 32 OSR bits including the injection flag, so the parity bit sent is the
  complement of it. Rails: logical pin 0 is HI, pin 1 is LO, both always driven. The next word waits for a
  fixed NULL, so the time between words is at least 4 bit times plus the setup of the next word."""
  h = b // 2
  p = Prog()
  p.set("pins", 0)
  p.set("pindirs", 3)
  p.lane("crcon")
  p.lane("tx")
  p.label("main").set("y", 0)
  p.pull()
  p.mov("osr", "reverse", "osr")
  p.lane("clrcrc")
  p.mov("lsr", "none", "osr")
  p.wait(1, "lane", LSR_EMPTY)
  p.mov("x", "none", "crc")
  p.jmp("!x", "pone")
  p.set("t", 0)
  p.jmp("always", "first")
  p.label("pone").set("t", 1)
  p.label("first").out("x", 1)
  p.label("bit").jmp("!x", "low")
  p.set("pins", 1)
  delay(p, h - 2, "x")
  p.jmp("always", "tail")
  p.label("low").set("pins", 2)
  delay(p, h - 1, "x")
  p.label("tail").set("pins", 0)
  p.jmp("!osre", "next")
  p.jmp("!y", "last")
  delay(p, GAP_BITS * b + b - h - 13 - TX_SETUP_WAIT, "x")
  p.jmp("always", "main")
  p.label("next")
  delay(p, b - h - 5, "x")
  p.out("x", 1)
  p.jmp("always", "bit")
  p.label("last").set("y", 1)
  delay(p, b - h - 7, "x")
  p.mov("x", "none", "t")
  p.jmp("always", "bit")
  return p.words()


TX_SETUP_WAIT = 7  # ticks of WAIT lsr_empty in the word setup plus the path margin; set so the shortest gap is 4 bit times


async def tx_setup(rig, b):
  code = lct.nrz()
  await rig.owner(HI_PAD, 0, 0)
  await rig.owner(LO_PAD, 0, 1)
  await lane_setup(rig, 0, code.tx.table, code.outmap, p=1, lsr_t=32, lsb_first=False, crc=(1, 1), pin_a=6, pin_b=7)
  await rig.engine_cfg(0, DIV, TX_SHIFTCFG)
  await rig.load(0, tx_prog(b))


def tx_fifo_word(bits):
  """FIFO word for a word given as 32 bits: the first 31 as they are, the parity bit as an injection flag."""
  correct = 1 - sum(bits[:31]) % 2
  return natural(bits[:31]) | ((bits[31] ^ correct) << 31)


# ---- Receiver ---------------------------------------------------------------------------------------------------


def rx_prog(b=HS_B):
  """Engine 1, DIV 6, b ticks per bit. HI is logical input 0, LO logical input 1, NULL both low.
  Each word attempt pushes two FIFO words: the received bits (bit n - 1 is word bit n, as in tx_prog) and a
  status: bit 0 odd parity violated, bit 1 the word began less than 4 bit times after the previous one ended,
  bit 2 framing (the next pulse did not come within 1.5 bit times of the previous pulse's start; the first word
  is then the partial word and parity is not checked). Status 0 is an accepted word.
  A pulse is detected by polling both rails, its bit is the HI rail's level a quarter bit later, and the next poll
  starts at three quarters of a bit. The lane's 1-bit CRC register gives the parity. After a word the poll that
  waits for the next word counts for the 4 bit times (X) and tells a short gap from the first pulse that arrives
  after it expires (T = 2 while it runs). The threshold is 4 bit times within the 3 tick poll period."""
  q = b // 4
  p = Prog()
  p.lane("crcon")
  p.lane("tx")
  p.set("y", 31)
  p.jmp("always", "fresh")
  p.label("mid")
  delay(p, q - 2, "x")
  p.in_("pins", 1)
  delay(p, b // 2 - 2, "x")
  p.jmp("y--", "more")
  p.mov("isr", "reverse", "isr")
  p.mov("osr", "none", "isr")
  p.push()
  p.lane("clrcrc")
  p.mov("lsr", "none", "osr")
  p.wait(1, "lane", LSR_EMPTY)
  p.mov("y", "none", "crc")
  p.mov("x", "none", "t")
  p.jmp("!y", "bad")
  p.jmp("always", "rep")
  p.label("bad").add("x", 1)
  p.label("rep").mov("isr", "none", "x")
  p.push()
  p.set("t", ST_GAP)
  p.set("y", 31)
  p.set("x", rx_gap_count(b))
  p.label("gp").jmp("pin", "mid", pin=0)
  p.jmp("pin", "mid", pin=1)
  p.jmp("x--", "gp")
  p.label("fresh").set("t", 0)
  p.label("idle").jmp("pin", "mid", pin=0)
  p.jmp("pin", "mid", pin=1)
  p.jmp("always", "idle")
  p.label("more").set("x", (3 * b // 4) // 3 - 1)
  p.label("pw").jmp("pin", "mid", pin=0)
  p.jmp("pin", "mid", pin=1)
  p.jmp("x--", "pw")
  p.push()
  p.mov("x", "none", "t")
  p.add("x", ST_FRAMING)
  p.jmp("always", "rep")
  return p.words()


def rx_gap_count(b):
  """Poll count of the gap wait: 3 ticks per pass, to 4 bit times less the ticks since the last bit time began
  and about 3 for the poll phase (see test_gap_threshold)."""
  return (GAP_BITS * b + b // 4 - RX_GAP_OFFSET) // 3 - 1


RX_GAP_OFFSET = 22  # ticks: code between the last sample and the poll, and the poll phase margin


async def rx_setup(rig, b):
  code = lct.nrz()
  await rig.insel(1, 0, 0)
  await rig.insel(1, 1, 1)
  await lane_setup(rig, 1, code.tx.table, code.outmap, p=1, lsr_t=32, lsb_first=False, crc=(1, 1), pin_a=6, pin_b=7)
  await rig.engine_cfg(1, DIV, RX_SHIFTCFG)
  await rig.load(1, rx_prog(b))


# ---- Devices ----------------------------------------------------------------------------------------------------


class Wire:
  """The transmit rails wired to the receive inputs: the pad levels of the last clock appear on ui[3] and ui[4]."""

  def __init__(self, rig):
    rig.devices.append(self)

  def step(self, rig):
    for bit, pad in ((RX_UI_HI, HI_PAD), (RX_UI_LO, LO_PAD)):
      rig.drive_ui(bit, rig.pad_out(pad) & ((rig.uio_oe >> (pad - 7)) & 1))


class RailSource:
  """Drives ui[3] (HI) and ui[4] (LO) from segments of (HI, LO, clocks)."""

  def __init__(self, rig, segs):
    self.segs, self.t0, self.k = segs, None, 0
    self.ends, total = [], 0
    for *_, d in segs:
      total += d
      self.ends.append(total)
    rig.drive_ui(RX_UI_HI, 0)
    rig.drive_ui(RX_UI_LO, 0)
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
    hi, lo, _ = self.segs[self.k] if el < self.ends[-1] else (0, 0, 0)
    rig.drive_ui(RX_UI_HI, hi)
    rig.drive_ui(RX_UI_LO, lo)


# ---- Scenarios --------------------------------------------------------------------------------------------------

MEASURED = {}  # timing of the last scenarios, in clocks; checked in the scenarios, not compared between ISS and RTL


def A(label, sdi=0, data=0, ssm=0, bad=False, gap=GAP_BITS, cut=None):
  """A word for the receiver scenarios: gap is the NULL before it in bit times; cut sends only that many bits."""
  return {"bits": arinc_bits(label, sdi, data, ssm, bad), "gap": gap, "cut": cut}


def report_words(got):
  return [(got[i], got[i + 1]) for i in range(0, len(got), 2)]


def expected_reports(words):
  out = []
  for w in words:
    cut = w["cut"] is not None
    out.append((None if cut else natural(w["bits"]), expected_status(w["bits"], w["gap"], cut)))
  return out


def check_reports(got, words):
  assert len(got) == 2 * len(words), [hex(x) for x in got]
  for (data, status), (want_data, want_status) in zip(report_words(got), expected_reports(words)):
    assert status == want_status, (hex(data), status, want_status)
    assert want_data is None or data == want_data, (hex(data), hex(want_data))


async def collect(rig, got, n_words, limit, chunk):
  """Drain the receive FIFO of engine 1 every chunk clocks until n_words reports (two FIFO words each)."""
  end = rig.t + limit
  while len(got) < 2 * n_words and rig.t < end:
    await rig.cycle(chunk)
    got += await rig.rx_drain(1)
  assert len(got) == 2 * n_words, "%d of %d receiver words" % (len(got), 2 * n_words)


async def scn_arinc_loopback(rig, words, b=HS_B):
  """Engine 0 sends each word (a list of 32 bits, the last the parity bit as sent) on the rails and engine 1
  receives them through the Wire. Checks the transmitted rails with the model decoder: every word is the
  requested bits, pulses are half a bit wide, bit time exact, at least 4 bit times of NULL between words; and the
  receiver's reports. A word whose parity bit is wrong must be reported with the parity status."""
  b_clk = b * CLK_PER_TICK
  await rig.fresh()
  await tx_setup(rig, b)
  await rx_setup(rig, b)
  Wire(rig)
  await rig.start(1)
  await rig.start(0)
  pending = [tx_fifo_word(w) for w in words]
  got = []
  chunk = 4 * b_clk
  end = rig.t + (len(words) + 2) * (GAP_BITS + 34) * b_clk
  while (pending or len(got) < 2 * len(words)) and rig.t < end:
    lv = await rig.levels()
    for _ in range(min(len(pending), rig.fifo_depth - lv["tx0"])):
      await rig.tx_put(0, pending.pop(0))
    await rig.cycle(chunk)
    got += await rig.rx_drain(1)
  assert len(got) == 2 * len(words), len(got)
  decoded = decode_rails(rail_levels(rig.trace, HI_PAD - 7), rail_levels(rig.trace, LO_PAD - 7), b_clk)
  assert [d["bits"] for d in decoded] == [list(w) for w in words], "rails differ from the requested words"
  for d in decoded:
    assert all(w == b_clk // 2 for w in d["widths"]), d["widths"]
    assert all(s2 - s1 == b_clk for s1, s2 in zip(d["starts"], d["starts"][1:]))
  gaps = [d["gap"] for d in decoded[1:]]
  assert all(g >= GAP_BITS * b_clk for g in gaps), gaps
  check_reports(got, [{"bits": list(w), "gap": GAP_BITS, "cut": None} for w in words])
  MEASURED["loopback", b] = {"bit_clocks": b_clk, "pulse": decoded[0]["widths"][0], "min_gap": min(gaps) if gaps else None}
  assert await rig.err() == 0
  return {"words": [natural(w) for w in words], "reports": report_words(got)}


async def scn_arinc_rx(rig, words, b=HS_B, idle_bits=8):
  """Engine 1 receives words from the rail model (no transmitter): each word is an A() item with the NULL before
  it in bit times, and may carry a parity error, a short gap, or be cut short. Reports are checked against the
  rules in expected_status()."""
  b_clk = b * CLK_PER_TICK
  await rig.fresh()
  await rx_setup(rig, b)
  segs = []
  for i, w in enumerate(words):
    lead = int(round((idle_bits if i == 0 else w["gap"]) * b_clk))
    bits = w["bits"] if w["cut"] is None else w["bits"][:w["cut"]]
    segs += rail_segments(bits, b_clk, lead)
  src = RailSource(rig, segs)
  await rig.start(1)
  src.begin(rig)
  got = []
  await collect(rig, got, len(words), src.length + 4 * b_clk, 4 * b_clk)
  check_reports(got, words)
  assert await rig.err() == 0
  return {"reports": report_words(got)}


def gap_probe_words(gap):
  return [A(0o310, 0, 0x1234, 1), A(0o125, 1, 0x7FFFF, 2, gap=gap)]


# Receiver cases
RX_GOOD = [A(0o001, 0, 1, 0), A(0o200, 1, 0, 3), A(0o310, 2, 0x2AAAA, 1), A(0o377, 3, 0x7FFFF, 3), A(0, 0, 0, 0)]
RX_PARITY = [A(0o310, 0, 0x155, 3), A(0o310, 0, 0x155, 3, bad=True), A(0o310, 0, 0x155, 3)]
RX_RAW = [A(0o125), {"bits": [0] * 32, "gap": 4, "cut": None}, {"bits": [1] * 32, "gap": 4, "cut": None}]
RX_GAP = [A(0o310, 0, 0x100, 1), A(0o310, 1, 0x100, 1, gap=4.0), A(0o310, 2, 0x100, 1, gap=3.0),
          A(0o310, 3, 0x100, 1, gap=1.0), A(0o310, 0, 0x101, 1, gap=4.0)]
RX_CUT = [A(0o310, 0, 0x100, 1), A(0o310, 1, 0x100, 1, cut=20), A(0o200, 2, 0x100, 1, gap=8.0)]

LOOP_WORDS = [arinc_bits(0o310, 0, 0x12345, 3), arinc_bits(0o001, 1, 0, 0), arinc_bits(0o200, 2, 0x7FFFF, 1),
              arinc_bits(0o377, 3, 0x7FFFF, 3), arinc_bits(0, 0, 0, 0),
              arinc_bits(0o125, 2, 0x2AAAA, 2, bad_parity=True), arinc_bits(0o252, 1, 0x55555, 0)]
LOOP_WORDS_LS = [arinc_bits(0o310, 1, 0x1A5A5, 3), arinc_bits(0o125, 2, 0x2AAAA, 0, bad_parity=True)]

EXAMPLE_FIRMWARE = {
  "arinc429_tx_100k.asm": lambda: tx_prog(HS_B),
  "arinc429_rx_100k.asm": lambda: rx_prog(HS_B),
  "arinc429_tx_12k5.asm": lambda: tx_prog(LS_B),
  "arinc429_rx_12k5.asm": lambda: rx_prog(LS_B),
}


def assemble_file(path):
  with open(path) as f:
    return asm.assemble(f.read())
