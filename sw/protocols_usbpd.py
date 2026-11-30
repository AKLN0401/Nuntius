"""USB Power Delivery physical layer (BMC on the CC line) as firmware: a source that sends Source_Capabilities
and a sink that receives a message and answers GoodCRC.

Same structure as protocols_sbus.py: firmware, external models, scenarios. Each scenario is `async def name(rig)`
and returns a dict of observables; the RTL test requires the same dict from the ISS. The frame encoder, the
line model and the decoders are written from the description below, never from the firmware. Observables
contain only intervals between pad edges and decoded content (host access takes different numbers of clocks
on the ISS and the RTL).

Source of the description: USB Power Delivery Specification revision 3.x, chapter 5 (physical layer) and the
message formats of chapter 6, AS RECALLED. The specification was not open while this was written, so every
value below is unchecked against the document:
  line      biphase mark code (BMC): the line toggles at every bit start and again in the middle of a 1; idle low
  rate      300 kbit/s nominal, 270 to 330 kbit/s allowed (unit interval 3.03 to 3.70 us)
  packet    preamble of 64 alternating bits starting with 0, then the start of packet (SOP) ordered set of four
            5-bit K-codes Sync-1 Sync-1 Sync-1 Sync-2, then 4b5b symbols for the header (2 bytes), 0 to 7 data
            objects (4 bytes each), the CRC-32 (4 bytes), then the end of packet (EOP) K-code
  4b5b      each byte is sent as two symbols, low nibble first; data symbols 0..F are 11110 01001 10100 10101 01010
            01011 01110 01111 10010 10011 10110 10111 11010 11011 11100 11101; K-codes Sync-1 11000, Sync-2 10001,
            Sync-3 00110, RST-1 00111, RST-2 11001, EOP 01101
  bit order data bytes and 5-bit symbols are sent least significant bit first (the written code with its right
            digit first); this order of the K-codes is the least certain recollection here
  CRC       the Ethernet CRC-32 (zlib.crc32) over header and data objects, sent as four bytes, least significant first
  header    bits 15 extended, 14:12 number of data objects, 11:9 MessageID, 8 port power role (source 1), 7:6
            specification revision (2 is revision 3.0), 5 port data role (DFP 1), 4:0 message type
  messages  Source_Capabilities: data message type 1; GoodCRC: control message type 1 with the MessageID of the
            message it acknowledges, sent by the receiver within tTransmit (195 us at most) after the EOP, and not
            earlier than tInterFrameGap (25 us)
  PDO       fixed supply: bits 19:10 voltage in 50 mV units, 9:0 maximum current in 10 mA units
  timeout   a source waits tReceive (about 1 ms) for the GoodCRC

Choices that are this design's, not the protocol's: the CC line is two pads, transmit on uo[0] and receive on
ui[3], that a board joins with a tri-state buffer (the line is driven low after a packet, never released); the
receiver finds the 5-bit symbol alignment and the CRC in host software, the chip returns the raw bit stream
(from the first edge to 1.4 bit times after the last edge); there is no retry, no hard reset or cable reset ordered sets, no
collision avoidance (tSinkTx) and no SOP' or SOP''.
"""

import zlib

import isa
import lct
from protocols import Prog, lane_setup
from protocols_serial import EdgeLog, Proc

CLK = 60000000
UI = 200  # clocks per bit: 300 kbit/s
DIV0 = 4  # engine 0 (physical layer): 50 ticks per bit
DIV1 = 1  # engine 1 (packet generator)
TICKS = UI // DIV0
SHIFTCFG0 = (1 << 14) | (1 << 13) | (31 << 8)  # autopush every 31 bits, shifting left: bit 31 stays free for the end word
SHIFTCFG1 = 5  # OSR threshold 5: one symbol
RX_SAMPLE = 28  # delay after an edge seen, in ticks, to the sample at about 0.6 bit time
RX_GAP = 35  # ticks without an edge after a bit that end a packet (1.4 bit times from the last edge)
TRECEIVE = 15000  # ticks: 1 ms, the first-edge timeout of a source waiting for GoodCRC
LISTEN = 60000  # ticks: 4 ms, the first-edge timeout of a sink
OP_B0, OP_B1, OP_END, OP_RX = 1, 2, 3, 4
CRC_POLY = 0x04C11DB7


# ---- Oracles from the description --------------------------------------------------------------------

DATA_SYMBOLS = [0b11110, 0b01001, 0b10100, 0b10101, 0b01010, 0b01011, 0b01110, 0b01111,
                0b10010, 0b10011, 0b10110, 0b10111, 0b11010, 0b11011, 0b11100, 0b11101]
SYNC1, SYNC2, SYNC3, RST1, RST2, EOP_K = 0b11000, 0b10001, 0b00110, 0b00111, 0b11001, 0b01101
SOP = (SYNC1, SYNC1, SYNC1, SYNC2)
UI_MIN, UI_MAX = 182, 222  # 3.03 us and 3.70 us in clocks, rounded inward


def symbol_bits(code):
  return [(code >> i) & 1 for i in range(5)]


def pd_crc(data):
  return zlib.crc32(data).to_bytes(4, "little")


def pd_bits(data, crc=None, sop=SOP, preamble=64, eop=True):
  """Bits of one packet in transmission order. crc overrides the 4 CRC bytes (to build a corrupted packet)."""
  bits = [i & 1 for i in range(preamble)]
  for k in sop:
    bits += symbol_bits(k)
  for byte in bytes(data) + (pd_crc(data) if crc is None else crc):
    bits += symbol_bits(DATA_SYMBOLS[byte & 15]) + symbol_bits(DATA_SYMBOLS[byte >> 4])
  if eop:
    bits += symbol_bits(EOP_K)
  return bits


def bits_value(bits):
  return sum(b << i for i, b in enumerate(bits))


def pd_parse(bits):
  """Verdict on a received bit stream: finds the SOP, decodes symbols to the EOP, checks the CRC."""
  want = [b for k in SOP for b in symbol_bits(k)]
  start = next((i for i in range(len(bits) - 19) if bits[i:i + 20] == want), None)
  if start is None:
    return {"status": "no_sop"}
  pre = bits[:start]
  preamble_ok = len(pre) >= 2 and pre == [i & 1 for i in range(len(pre))]
  nibbles, pos = [], start + 20
  while True:
    if pos + 5 > len(bits):
      return {"status": "no_eop", "preamble": len(pre)}
    code = bits_value(bits[pos:pos + 5])
    pos += 5
    if code == EOP_K:
      break
    if code not in DATA_SYMBOLS:
      return {"status": "bad_symbol", "code": code}
    nibbles.append(DATA_SYMBOLS.index(code))
  if len(nibbles) % 2:
    return {"status": "odd_nibbles"}
  data = bytes(nibbles[i] | (nibbles[i + 1] << 4) for i in range(0, len(nibbles), 2))
  if len(data) < 6:
    return {"status": "short", "length": len(data)}
  if data[-4:] != pd_crc(data[:-4]):
    return {"status": "crc_error", "preamble": len(pre)}
  return dict(pd_message(data[:-4]), status="ok", preamble=len(pre), preamble_ok=preamble_ok)


def pd_header(mtype, nobj=0, msgid=0, power_role=1, data_role=1, rev=2, ext=0):
  return (ext << 15) | (nobj << 12) | (msgid << 9) | (power_role << 8) | (rev << 6) | (data_role << 5) | mtype


def pdo_fixed(mv, ma, flags=0):
  return flags | ((mv // 50) << 10) | (ma // 10)


def pd_bytes(header, objects=()):
  return header.to_bytes(2, "little") + b"".join(o.to_bytes(4, "little") for o in objects)


def pd_message(data):
  h = int.from_bytes(data[:2], "little")
  nobj = (h >> 12) & 7
  if len(data) != 2 + 4 * nobj:
    return {"length_error": len(data)}
  return {"ext": h >> 15, "nobj": nobj, "msgid": (h >> 9) & 7, "power_role": (h >> 8) & 1, "rev": (h >> 6) & 3,
          "data_role": (h >> 5) & 1, "mtype": h & 31,
          "objects": [int.from_bytes(data[2 + 4 * i:6 + 4 * i], "little") for i in range(nobj)]}


def goodcrc(msgid):
  """GoodCRC from a sink: control message type 1, power role sink, data role UFP."""
  return pd_bytes(pd_header(1, 0, msgid, power_role=0, data_role=0))


PDO_5V = pdo_fixed(5000, 3000, flags=0x2 << 28)  # bit 29, dual-role power
PDO_9V = pdo_fixed(9000, 3000)
SOURCE_CAP = pd_bytes(pd_header(1, 2, 3), (PDO_5V, PDO_9V))


def bmc_decode(edges):
  """Bits and interval statistics from a list of (time, level) edges of one packet. A bit starts at an edge;
  a second edge less than 0.75 unit interval later is the middle of a 1."""
  t = [e[0] for e in edges]
  bits, short, long_, i = [], set(), set(), 0
  while i < len(t):
    if i + 1 < len(t) and t[i + 1] - t[i] < 0.75 * UI:
      bits.append(1)
      short.add(t[i + 1] - t[i])
      if i + 2 < len(t):
        short.add(t[i + 2] - t[i + 1])
      i += 2
    else:
      bits.append(0)
      if i + 2 < len(t):
        long_.add(t[i + 1] - t[i])
      i += 1
  return bits, sorted(short), sorted(long_)


def split_packets(edges, gap=3 * UI):
  out = []
  for e in edges:
    if out and e[0] - out[-1][-1][0] <= gap:
      out[-1].append(e)
    else:
      out.append([e])
  return out


# ---- Line models -------------------------------------------------------------------------------------

class PdSource:
  """Drives packets (bit lists) as BMC on ui_in[3]. frames: (bits, unit interval in clocks, idle clocks after)."""

  def __init__(self, rig, frames, lead=1200):
    self.frames, self.lead, self.t_end = frames, lead, []
    rig.drive_ui(3, 0)
    Proc(rig, self.run(rig))

  def run(self, rig):
    yield self.lead
    for bits, ui, idle in self.frames:
      level = 0
      for b in bits:
        level ^= 1
        rig.drive_ui(3, level)
        yield ui // 2
        if b:
          level ^= 1
          rig.drive_ui(3, level)
        yield ui - ui // 2
      rig.drive_ui(3, 0)
      self.t_end.append(rig.t)
      yield idle


class PdSink:
  """The partner of a source: decodes the packet on pad 0 once the line has been idle for 3 unit intervals,
  and answers it. reply: goodcrc, bad_crc, wrong_id, none. delay: clocks from the end of the packet."""

  def __init__(self, rig, edges, reply="goodcrc", delay=3600):
    self.edges, self.reply, self.delay = edges, reply, delay
    self.seen = None
    Proc(rig, self.run(rig))

  def run(self, rig):
    yield lambda: self.edges.edges and rig.t - self.edges.edges[-1][0] > 3 * UI
    pkt = split_packets(self.edges.edges)[0]
    bits, short, long_ = bmc_decode(pkt)
    self.seen = dict(pd_parse(bits), short=short, long=long_)
    if self.reply == "none" or self.seen["status"] != "ok":
      return
    t_end = pkt[-1][0] + UI
    yield max(1, t_end + self.delay - rig.t)
    msgid = self.seen["msgid"] ^ (1 if self.reply == "wrong_id" else 0)
    data = goodcrc(msgid)
    bits = pd_bits(data, crc=bytes(4) if self.reply == "bad_crc" else None)
    level = 0
    for b in bits:
      level ^= 1
      rig.drive_ui(3, level)
      yield UI // 2
      if b:
        level ^= 1
        rig.drive_ui(3, level)
      yield UI - UI // 2
    rig.drive_ui(3, 0)


# ---- Firmware: engine 0, the physical layer ----------------------------------------------------------
# Engine 0 at DIV 4 (50 ticks per bit), logical pin 0 = pad uo[0] (CC transmit, idle low), logical input 0 =
# ui[3] (CC receive). It executes the operation words that engine 1 (or the host) pushes to its TX FIFO: the low
# 8 bits are the address of the handler (OUT pc).
#   1 b0     send a 0: toggle the line at the bit start
#   2 b1     send a 1: toggle at the start and again after half a bit
#   3 bend   drive the line low
#   4 rx     (next word: first-edge timeout in ticks) decode BMC until 35 ticks pass without an edge, push the
#            bits (31 per word, the first bit highest, a partial last word right-aligned), then the word
#            0x80000000 | number of bits. A timeout before the first edge pushes 0 bits.
# The line level is kept in X (0 or inverted); each bit handler ends with the PULL and OUT of the next operation,
# so edges are 50 ticks apart as long as operations arrive in time. Reception samples 28 ticks after each bit
# start edge seen: the level equals the previous sample for a 1 (a mid-bit edge) and differs for a 0; the code
# for each previous level is a separate copy. Bit n is accepted while its start edge comes within 35 ticks of
# the end of the previous sample's work. Measured on the ISS with a 60 MHz clock: unit intervals from 140 to 240
# clocks decode (428 to 250 kbit/s), 130 and 250 do not; the specification asks for 182 to 222.

def usbpd_phy_prog(rx_sample=RX_SAMPLE, rx_gap=RX_GAP):
  p = Prog()
  p.jmp("always", "main")
  p.jmp("always", "b0")
  p.jmp("always", "b1")
  p.jmp("always", "bend")
  p.jmp("always", "rx")
  p.label("init").set("x", 0)
  p.set("pins", 0)
  p.label("main").pull()
  p.out("pc", 8)
  p.label("b0").mov("x", "invert", "x")
  p.mov("pins", "none", "x", delay=31)
  p.mov("x", "none", "x", delay=TICKS - 6 - 31)
  p.pull()
  p.out("pc", 8)
  p.label("b1").mov("x", "invert", "x")
  p.mov("pins", "none", "x", delay=TICKS // 2 - 3)
  p.mov("x", "invert", "x", delay=1)
  p.mov("pins", "none", "x", delay=TICKS - 30)
  p.pull()
  p.out("pc", 8)
  p.label("bend").set("x", 0, delay=1)
  p.set("pins", 0)
  p.jmp("always", "main")
  p.label("rx").pull()
  p.mov("t", "none", "osr")
  p.set("x", 0)
  p.set("y", 1)
  p.jmp("always", "aw")
  p.label("a").set("t", rx_gap)
  p.label("aw").wait(1, "pin", 0, tmo=True)
  p.jmp("to", "done", delay=rx_sample)
  p.jmp("pin", "a0")
  p.in_("y", 1)
  p.add("x", 1)
  p.jmp("always", "a")
  p.label("a0").in_("null", 1)
  p.add("x", 1)
  p.jmp("always", "b")
  p.label("b").set("t", rx_gap)
  p.wait(0, "pin", 0, tmo=True)
  p.jmp("to", "done", delay=rx_sample)
  p.jmp("pin", "b1s")
  p.in_("null", 1)
  p.add("x", 1)
  p.jmp("always", "a")
  p.label("b1s").in_("y", 1)
  p.add("x", 1)
  p.jmp("always", "b")
  p.label("done").push()
  p.in_("y", 1)
  p.in_("x", 31)
  p.set("x", 0)
  p.jmp("always", "main")
  return p


# ---- Firmware: engine 1, the packet generator --------------------------------------------------------
# Engine 1 at DIV 1. The host pushes the header and data object bytes of one packet to its TX FIFO, one byte per
# word, with bit 8 set on the last byte. Engine 1 pushes one operation word per bit to engine 0 (PUSH other): 64
# preamble bits, the SOP K-codes, each byte as two 4b5b symbols (low nibble first), the CRC-32 bytes, the EOP
# K-code, then the end operation and a receive operation with the tReceive timeout, so the chip listens for the
# GoodCRC after each packet.
#   - the 4b5b code of a nibble is found with OUT pc into a 16-entry jump table at addresses 0 to 15;
#   - lane 1 computes the CRC-32 (polynomial 04C11DB7, width 32, register preset to all ones through MOV crc):
#     each byte is loaded into the LSR and the lane shifts it into the CRC unit at one bit per clock (NRZ table
#     used only for that, its outputs are on logical pins 6 and 7, which no pad owns);
#   - the CRC bytes come from the register by bit reversal and inversion (the Ethernet FCS), kept in the LSR with
#     the lane disabled, and go through the same byte code; T holds the byte being sent, bit 8 the last-byte
#     flag of a data byte and bits 11:9 the number of the CRC byte (1 to 4), which selects what follows.
# Start with the PC at the label "init" (the host writes the PC register).

def set_label(p, dst, label):
  return p._add("SET", isa.set_operand(dst, 0), 0, None, label)


def usbpd_gen_prog(treceive=TRECEIVE):
  p = Prog()
  for n in range(16):
    p.jmp("always", "sym%d" % n)
  p.label("init").lane("crcon")
  p.lane("tx")
  p.label("main").pull()
  p.mov("t", "none", "osr")
  p.set("y", 31)
  p.label("pre").set("x", OP_B0)
  p.mov("isr", "none", "x")
  p.push(other=True)
  p.set("x", OP_B1)
  p.mov("isr", "none", "x")
  p.push(other=True)
  p.jmp("y--", "pre")
  for i, k in enumerate(SOP):
    if i:
      p.label("sop%d" % i)
    set_label(p, "x", "sop%d" % (i + 1) if i < 3 else "start")
    p.set("y", k)
    p.jmp("always", "send5")
  p.label("start").set("x", 0)
  p.mov("x", "invert", "x")
  p.mov("crc", "none", "x")
  p.mov("osr", "none", "t")
  p.mov("lsr", "none", "osr")
  p.jmp("always", "bytego")
  p.label("send5").mov("osr", "none", "y")
  p.label("s5").out("y", 1)
  p.add("y", 1)
  p.mov("isr", "none", "y")
  p.push(other=True)
  p.jmp("!osre", "s5")
  p.mov("osr", "none", "x")
  p.out("pc", 8)
  p.label("bytego")
  set_label(p, "x", "lo")
  p.mov("osr", "none", "t")
  p.out("pc", 4)
  p.label("lo")
  set_label(p, "x", "hi")
  p.mov("osr", "none", "t")
  p.out("null", 4)
  p.out("pc", 4)
  p.label("hi").mov("osr", "none", "t")
  p.out("null", 8)
  p.out("y", 4)
  p.jmp("!y", "next")
  p.add("y", -1)
  p.jmp("!y", "crc0")
  p.add("y", -1)
  p.jmp("!y", "crc1")
  p.add("y", -2)
  p.jmp("!y", "crc2")
  p.add("y", -2)
  p.jmp("!y", "crc3")
  set_label(p, "x", "fin")
  p.set("y", EOP_K)
  p.jmp("always", "send5")
  p.label("next").pull()
  p.mov("lsr", "none", "osr")
  p.mov("t", "none", "osr")
  p.jmp("always", "bytego")
  for k in range(4):
    p.label("crc%d" % k)
    if k == 0:
      p.mov("y", "reverse", "crc")
      p.mov("y", "invert", "y")
      p.lane("disable")
      p.mov("lsr", "none", "y")
    p.mov("osr", "none", "lsr")
    p.out("y", 8)
    p.mov("lsr", "none", "osr")
    p.add("y", (k + 1) << 9)
    p.mov("t", "none", "y")
    p.jmp("always", "bytego")
  p.label("fin").set("y", OP_END)
  p.mov("isr", "none", "y")
  p.push(other=True)
  p.set("y", OP_RX)
  p.mov("isr", "none", "y")
  p.push(other=True)
  p.set("y", treceive)
  p.mov("isr", "none", "y")
  p.push(other=True)
  p.jmp("always", "main")
  for n in range(16):
    p.label("sym%d" % n).set("y", DATA_SYMBOLS[n])
    p.jmp("always", "send5")
  return p


# ---- Scenarios ---------------------------------------------------------------------------------------

async def pd_setup(rig):
  await rig.owner(0, 0, 0)
  await rig.insel(0, 0, 0)
  await rig.engine_cfg(0, DIV0, SHIFTCFG0)
  await rig.engine_cfg(1, DIV1, SHIFTCFG1)
  code = lct.nrz()
  await lane_setup(rig, 1, code.tx.table, code.outmap, p=1, lsr_t=8, lsb_first=True, crc=(CRC_POLY, 32),
                   pin_a=6, pin_b=7)
  phy, gen = usbpd_phy_prog(), usbpd_gen_prog()
  await rig.load(0, phy.words())
  await rig.load(1, gen.words())
  await rig.write(0x4004, [phy.labels["init"]])
  await rig.write(0x4104, [gen.labels["init"]])
  await rig.start(0)
  await rig.start(1)


async def push_bytes(rig, data):
  for i, b in enumerate(data):
    await rig.tx_put_when_space(1, b | (0x100 if i == len(data) - 1 else 0))


async def drain_packet(rig, limit):
  """Pop engine 0's RX FIFO until the end word; returns the verdict on the bits received."""
  words = []
  for _ in range(limit // 400):
    words += await rig.rx_drain(0)
    if any(w >> 31 for w in words):
      break
    await rig.cycle(400)
  assert any(w >> 31 for w in words), "no end word"
  i = next(i for i, w in enumerate(words) if w >> 31)
  n = words[i] & 0x7FFFFFFF
  if n == 0:
    return {"status": "no_frame"}
  bits = []
  for j, w in enumerate(words[:i]):
    k = min(31, n - 31 * j)
    if k > 0:
      bits += [(w >> (k - 1 - b)) & 1 for b in range(k)]
  return pd_parse(bits)


async def scn_pd_source(rig, data=SOURCE_CAP, reply="goodcrc", delay=3600):
  """The chip as a source: send the packet, check it from pad 0 with the decoder above, and read the GoodCRC
  the partner model returns. delay: clocks from the end of the packet to the start of the reply."""
  edges = EdgeLog(rig, lambda r: r.pad_out(0))
  sink = PdSink(rig, edges, reply, delay)
  await pd_setup(rig)
  await push_bytes(rig, data)
  got = await drain_packet(rig, 200000)
  assert sink.seen["status"] == "ok", sink.seen
  want = pd_message(data)
  assert {k: sink.seen[k] for k in want} == want, (sink.seen, want)
  assert await rig.err() == 0
  return {"sent": sink.seen, "reply": got}


async def scn_pd_sink(rig, data=SOURCE_CAP, bits=None, ui=UI, answer=True):
  """The chip as a sink: the source model sends the packet, the host decodes the bits the chip captured and,
  when the packet is good, has the chip answer GoodCRC with the MessageID received. Checks the answer from
  pad 0: its start between tInterFrameGap and tTransmit after the packet, its content, and silence when the
  packet was bad."""
  await pd_setup(rig)
  await rig.tx_put(0, OP_RX)
  await rig.tx_put(0, LISTEN)
  edges = EdgeLog(rig, lambda r: r.pad_out(0))
  src = PdSource(rig, [(bits if bits is not None else pd_bits(data), ui, 0)])
  got = await drain_packet(rig, 100000)
  out = {"received": got, "answer": None}
  if got["status"] == "ok" and answer and (got["nobj"], got["mtype"]) != (0, 1):  # a GoodCRC is not acknowledged
    await rig.run_until(lambda: rig.t >= src.t_end[0] + 1800, 100000)
    await push_bytes(rig, goodcrc(got["msgid"]))
    await rig.run_until(lambda: edges.edges and rig.t - edges.edges[-1][0] > 3 * UI, 100000)
    start = edges.edges[0][0] - src.t_end[0]
    assert 1500 <= start <= 11700, start
    bits, short, long_ = bmc_decode(split_packets(edges.edges)[0])
    out["answer"] = dict(pd_parse(bits), short=short, long=long_)
  else:
    await rig.cycle(18000)
    assert not edges.edges, "the chip sent without a good packet"
  assert await rig.err() == 0
  return out
