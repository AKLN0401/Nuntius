"""CAN 2.0A transmit, HDLC transmit and receive, and 1-Wire master: firmware, device models, independent
decoders, and scenarios, shared by the ISS tests (test_protocols_lane.py) and the RTL cocotb tests
(test/test_protocols_lane.py). Conventions follow protocols.py: each scenario is `async def name(rig)`,
checks the pads with models written from the protocol standards, and returns a dict of observables that
the RTL run must reproduce exactly.
"""

import isa
import lct
import lct_more
from protocols import (EDGE_EITHER, EDGE_FALLING, LANE_OUTMAP, SYNC_HARD, SYNC_NONE, Prog, lane_setup)

LSR_EMPTY = isa.LANE_FLAGS["lsr_empty"]
CLOCKS_PER_US = 60  # clk is 60 MHz (spec.md)


def value(bits):
  """Integer from bits, first bit most significant."""
  v = 0
  for b in bits:
    v = (v << 1) | b
  return v


def words_msb_first(bits):
  """32-bit words holding bits first-bit-first at bit 31, zero padded."""
  bits = list(bits) + [0] * (-len(bits) % 32)
  return [value(bits[i:i + 32]) for i in range(0, len(bits), 32)]


def words_lsb_first(data):
  data = bytes(data) + bytes(-len(data) % 4)
  return [int.from_bytes(data[i:i + 4], "little") for i in range(0, len(data), 4)]


async def feed(rig, words, early=None):
  """Fill the TX FIFO of engine 0 before the start, then keep it fed. Returns after the start."""
  early = rig.fifo_depth if early is None else early
  for w in words[:early]:
    await rig.tx_put(0, w)
  await rig.start(0)
  for w in words[early:]:
    await rig.tx_put_when_space(0, w)


# ---- CAN 2.0A (Bosch CAN 2.0 specification, part B; ISO 11898-1) ---------------------------------------

CAN_P = 60  # clocks per bit: 1 Mbit/s at 60 MHz
CAN_CRC_POLY = 0x4599  # x^15 + x^14 + x^10 + x^8 + x^7 + x^4 + x^3 + 1, CAN 2.0 part B section 3.1.4


def can_crc15(bits):
  """CRC_RG of the CAN specification: initial 0, over SOF to the end of the data field."""
  reg = 0
  for b in bits:
    nxt = b ^ ((reg >> 14) & 1)
    reg = (reg << 1) & 0x7FFF
    if nxt:
      reg ^= CAN_CRC_POLY
  return reg


def can_body_bits(ident, data):
  """SOF, 11-bit identifier, RTR, IDE, r0, DLC, data field, most significant bit first."""
  bits = [0] + [(ident >> i) & 1 for i in range(10, -1, -1)] + [0, 0, 0]
  bits += [(len(data) >> i) & 1 for i in range(3, -1, -1)]
  for byte in data:
    bits += [(byte >> i) & 1 for i in range(7, -1, -1)]
  return bits


def can_stuff(bits):
  """After five consecutive equal bits, stuff bits included in the count, insert the complement."""
  out, last, run = [], None, 0
  for b in bits:
    out.append(b)
    run = run + 1 if b == last else 1
    last = b
    if run == 5:
      out.append(1 - b)
      last, run = 1 - b, 1
  return out


def can_line_bits(ident, data):
  """Stuffed bits from SOF to the end of the CRC sequence, then the CRC delimiter."""
  body = can_body_bits(ident, data)
  crc = can_crc15(body)
  full = body + [(crc >> i) & 1 for i in range(14, -1, -1)]
  return can_stuff(full) + [1], crc


def can_tail_stuffed(ident, data):
  body = can_body_bits(ident, data)
  crc = can_crc15(body)
  full = body + [(crc >> i) & 1 for i in range(14, -1, -1)]
  return len(can_stuff(full)) > len(can_stuff(full[:-1])) + 1


def can_find_tail_stuff_id(data):
  return next(i for i in range(0x800) if can_tail_stuffed(i, data))


CAN_FRAMES = (
  (0x123, (0xDE, 0xAD, 0xBE, 0xEF)),
  (0x000, (0, 0, 0, 0, 0, 0, 0, 0)),
  (0x7FF, (0xFF,) * 8),
  (0x555, ()),
  (can_find_tail_stuff_id((0x5A, 0xC3, 0x00)), (0x5A, 0xC3, 0x00)),
)


class CanFrameDecoder:
  """Bit-by-bit receiver: destuffing, field parsing, CRC check. feed() returns 'bit', 'stuff', or 'delim'."""

  def __init__(self):
    self.bits, self.last, self.run = [], None, 0
    self.error = None
    self.delim = None

  def length(self):
    if len(self.bits) < 19:
      return None
    return 19 + 8 * min(value(self.bits[15:19]), 8) + 15

  def complete(self):
    return self.length() == len(self.bits)

  def feed(self, raw):
    if self.complete() and self.run < 5:
      self.delim = raw
      return "delim"
    if self.run == 5:
      if raw == self.last:
        self.error = "stuff error"
      self.last, self.run = raw, 1
      return "stuff"
    self.run = self.run + 1 if raw == self.last else 1
    self.last = raw
    self.bits.append(raw)
    return "bit"

  def frame(self):
    b = self.bits
    n = min(value(b[15:19]), 8)
    return {"id": value(b[1:12]), "dlc": value(b[15:19]), "rtr": b[12], "ide": b[13],
            "data": tuple(value(b[19 + 8 * i:27 + 8 * i]) for i in range(n)),
            "crc": value(b[-15:]), "crc_ok": can_crc15(b[:-15]) == value(b[-15:])}


class CanBus:
  """Bus on uio[0] with a pull-up and one receiving node. The node decodes each frame it sees from the
  master's pad and drives the ACK slot dominant when the CRC is good and `ack` is set."""

  def __init__(self, rig, ack=True):
    self.ack = ack
    self.dec = None
    self.t0 = self.k = 0
    self.hold_until = 0
    self.ack_start = None
    self.frames = []
    rig.drive_uio(0, 1)
    rig.devices.append(self)

  def step(self, rig):
    t = rig.t
    master_low = bool(rig.uio_oe & 1) and not rig.uio_out & 1
    ack_low = self.ack_start is not None and self.ack_start <= t < self.ack_start + CAN_P
    rig.drive_uio(0, 0 if master_low or ack_low else 1)
    if self.dec is None:
      if master_low and t >= self.hold_until:
        self.dec, self.t0, self.k = CanFrameDecoder(), t, 0
      return
    if t != self.t0 + self.k * CAN_P + CAN_P // 2:
      return
    event = self.dec.feed(0 if master_low else 1)
    self.k += 1
    if self.dec.error:
      self.dec, self.hold_until = None, t + 11 * CAN_P
    elif event == "delim":
      frame = self.dec.frame()
      self.frames.append(frame)
      if self.ack and frame["crc_ok"]:
        self.ack_start = self.t0 + self.k * CAN_P
      self.dec, self.hold_until = None, self.t0 + (self.k + 1) * CAN_P


def can_decode_trace(trace, p=CAN_P, pad=0):
  """Independent decoder on the master's own pad: samples mid-bit from each start of frame. Also reads the
  ACK slot, which the master must leave recessive."""
  def low(i):
    _, out, oe = trace[i]
    return bool((oe >> pad) & 1) and not (out >> pad) & 1
  frames, i = [], 0
  while True:
    i = next((j for j in range(i, len(trace)) if low(j)), None)
    if i is None:
      return frames
    dec, raw, k, sof = CanFrameDecoder(), [], 0, i
    while True:
      bit = 0 if low(sof + k * p + p // 2) else 1
      raw.append(bit)
      event = dec.feed(bit)
      k += 1
      assert not dec.error, dec.error
      if event == "delim":
        break
    frames.append(dict(dec.frame(), raw=raw, delim=dec.delim, ack_slot=0 if low(sof + k * p + p // 2) else 1,
                       sof=sof))
    i = sof + (k + 1) * p


def can_tx_prog():
  """Frames from the TX FIFO: per frame a word N (bits from SOF to the end of the data field), then N bits
  MSB first in 32-bit words. The lane stuffs and feeds the CRC unit; the firmware appends the CRC and the
  CRC delimiter, releases the pad, samples the ACK slot into the RX FIFO (0 = acknowledged), and waits out
  the end of frame and the interframe space. The bit loop keeps one bit in the LSR (threshold 1)."""
  p = Prog()
  p.label("frame").pull()
  p.out("y", 32)
  p.add("y", -2)
  p.lane("state", 2)
  p.lane("clrcrc")
  p.out("x", 1)
  p.mov("lsr", "none", "x")
  p.lane("crcon")
  p.lane("tx")
  p.label("d1").out("x", 1)
  p.wait(1, "lane", LSR_EMPTY)
  p.mov("lsr", "none", "x")
  p.jmp("y--", "d1")
  p.wait(1, "lane", LSR_EMPTY)
  p.lane("crcoff")
  p.mov("x", "none", "crc")
  p.in_("x", 15)
  p.set("x", 1)
  p.in_("x", 1)
  p.in_("null", 16)
  p.mov("osr", "none", "isr")
  p.in_("null", 32)
  p.out("x", 1)
  p.mov("lsr", "none", "x")
  p.set("y", 14)
  p.label("c1").out("x", 1)
  p.wait(1, "lane", LSR_EMPTY)
  p.mov("lsr", "none", "x")
  p.jmp("y--", "c1")
  p.wait(1, "lane", LSR_EMPTY)
  p.lane("disable")
  p.set("x", 0, delay=31)
  p.set("x", 0, delay=10)
  p.in_("pins", 1)
  p.push()
  p.set("x", 10)
  p.label("ifs").jmp("x--", "ifs", delay=31)
  p.jmp("always", "frame")
  return p.words()


SHIFTCFG_CAN = (1 << 5) | (1 << 6) | (1 << 13)  # OSR left with autopull at 32; ISR left, no autopush
CAN_OUTMAP = (1 << 0) | (4 << 3)  # symbol 0: pad released; symbol 1: driven low


async def scn_can_tx(rig, frames=CAN_FRAMES, ack=True):
  """Standard data frames at 1 Mbit/s. The independent decoder reads each frame from the pad, and a
  second node decodes the bus and acknowledges."""
  code = lct_more.can_stuff_od()
  bus = CanBus(rig, ack)
  await rig.owner(7, 0, 0)
  await rig.insel(0, 0, 5)
  await lane_setup(rig, 0, code.tx.table, code.outmap, p=CAN_P, sel1=lct.SEL_HIT, k=5, lsr_t=1, crc=(CAN_CRC_POLY, 15))
  await rig.lane_cfg(0, LANE_OUTMAP, CAN_OUTMAP)
  await rig.engine_cfg(0, 2, SHIFTCFG_CAN)
  await rig.load(0, can_tx_prog())
  words = []
  for ident, data in frames:
    body = can_body_bits(ident, data)
    words += [len(body)] + words_msb_first(body)
  await feed(rig, words)
  acks = []

  def done():
    return len(bus.frames) == len(frames)
  await rig.run_until(done, 40 * CAN_P * (len(words) * 32 + 400))
  for _ in range(100):
    await rig.cycle(CAN_P * 8)
    acks += await rig.rx_drain(0)
    if len(acks) == len(frames):
      break
  got = can_decode_trace(rig.trace)
  assert len(got) == len(frames), len(got)
  prev = None
  for (ident, data), f in zip(frames, got):
    line, crc = can_line_bits(ident, data)
    assert f["raw"] == line, (hex(ident), f["raw"], line)
    assert (f["id"], f["data"], f["crc"], f["crc_ok"]) == (ident, tuple(data), crc, True), f
    assert f["ack_slot"] == 1, "the transmitter must leave the ACK slot recessive"
    if prev is not None:
      assert f["sof"] - prev["sof"] >= (len(prev["raw"]) + 12) * CAN_P, "interframe space"
    prev = f
  assert [f["id"] for f in bus.frames] == [i for i, _ in frames]
  assert all(f["crc_ok"] for f in bus.frames)
  assert await rig.err() == 0
  want_ack = 0 if ack else 1
  assert acks == [want_ack] * len(frames), acks
  return {"frames": [(f["id"], f["data"], f["crc"], len(f["raw"])) for f in got], "ack": acks}


# ---- HDLC / SDLC (ISO/IEC 13239, ITU-T V.41, RFC 1662) ----------------------------------------------------

HDLC_P = 60
HDLC_FLAG = [0, 1, 1, 1, 1, 1, 1, 0]  # 0x7E, sent least significant bit first
HDLC_GOOD_RESIDUE = 0xF0B8  # RFC 1662 PPPGOODFCS16 for the reflected register


def hdlc_fcs16(data):
  """FCS-16 as RFC 1662 appendix C and ITU-T V.41: x^16+x^12+x^5+1, reflected, initial 0xFFFF, complemented;
  sent low byte first."""
  fcs = 0xFFFF
  for byte in data:
    fcs ^= byte
    for _ in range(8):
      fcs = (fcs >> 1) ^ 0x8408 if fcs & 1 else fcs >> 1
  return fcs ^ 0xFFFF


def bits_lsb(data):
  return [(b >> i) & 1 for b in data for i in range(8)]


def hdlc_body_bits(payload, fcs=None):
  fcs = hdlc_fcs16(payload) if fcs is None else fcs
  return bits_lsb(bytes(payload) + bytes([fcs & 0xFF, fcs >> 8]))


def hdlc_zero_insert(bits):
  out, ones = [], 0
  for b in bits:
    out.append(b)
    ones = ones + 1 if b else 0
    if ones == 5:
      out.append(0)
      ones = 0
  return out


def hdlc_frame_bits(body):
  return HDLC_FLAG + hdlc_zero_insert(body) + HDLC_FLAG


def nrzi_levels(bits, level):
  """NRZI as SDLC: a 0 toggles the line, a 1 holds it."""
  out = []
  for b in bits:
    level = level if b else 1 - level
    out.append(level)
  return out


def hdlc_residue(data):
  """The reflected register after running bytes through it; a frame with its FCS leaves HDLC_GOOD_RESIDUE."""
  fcs = 0xFFFF
  for byte in data:
    fcs ^= byte
    for _ in range(8):
      fcs = (fcs >> 1) ^ 0x8408 if fcs & 1 else fcs >> 1
  return fcs


def hdlc_decode_levels(levels, level0):
  """Independent receiver on sampled line levels: NRZI decode, hunt for a flag, remove inserted zeros, stop
  at the next flag. Returns (payload, fcs_ok)."""
  bits, prev = [], level0
  for lv in levels:
    bits.append(1 if lv == prev else 0)
    prev = lv
  i = 0
  while bits[i:i + 8] != HDLC_FLAG:
    i += 1
  i += 8
  body, ones = [], 0
  while True:
    b = bits[i]
    i += 1
    if b:
      ones += 1
      if ones == 6:
        assert body[-6:] == [0, 1, 1, 1, 1, 1] and bits[i] == 0, "abort or malformed flag"
        del body[-6:]
        break
      body.append(1)
    else:
      if ones != 5:
        body.append(0)
      ones = 0
  assert len(body) % 8 == 0, "frame is not a whole number of bytes"
  data = bytes(value(reversed(body[k:k + 8])) for k in range(0, len(body), 8))
  return data[:-2], hdlc_residue(data) == HDLC_GOOD_RESIDUE


def hdlc_tx_prog():
  """One frame: flag, the bytes from the TX FIFO, the FCS from the lane CRC unit, flag. The first FIFO word
  is the bit count N of the data, then the bytes, low byte first. Zero insertion is the LCT table's; a
  flag is sent bit by bit with the stuffing counter cleared after each bit, so that its six 1s are not
  stuffed. The lane keeps one bit in the LSR (threshold 1)."""
  p = Prog()

  def send_loop(label, counter):
    p.set("y", counter)
    p.label(label).out("x", 1)
    p.wait(1, "lane", LSR_EMPTY)

  p.set("x", 0x7E)
  p.mov("osr", "none", "x")
  p.lane("clrcnt")
  p.out("x", 1)
  p.mov("lsr", "none", "x")
  p.lane("tx")
  send_loop("f1", 6)
  p.lane("clrcnt")
  p.mov("lsr", "none", "x")
  p.jmp("y--", "f1")
  p.wait(1, "lane", LSR_EMPTY)
  p.lane("clrcnt")
  p.set("x", 0xFFFF)
  p.mov("crc", "none", "x")
  p.lane("crcon")
  p.pull()
  p.out("y", 32)
  p.add("y", -2)
  p.out("x", 1)
  p.mov("lsr", "none", "x")
  p.label("d1").out("x", 1)
  p.wait(1, "lane", LSR_EMPTY)
  p.mov("lsr", "none", "x")
  p.jmp("y--", "d1")
  p.wait(1, "lane", LSR_EMPTY)
  p.lane("crcoff")
  p.mov("osr", "reverse", "crc")
  p.out("null", 16)
  p.mov("osr", "invert", "osr")
  p.out("x", 1)
  p.mov("lsr", "none", "x")
  p.set("y", 14)
  p.label("c1").out("x", 1)
  p.wait(1, "lane", LSR_EMPTY)
  p.mov("lsr", "none", "x")
  p.jmp("y--", "c1")
  p.wait(1, "lane", LSR_EMPTY)
  p.set("x", 0x7E)
  p.mov("osr", "none", "x")
  p.out("x", 1)
  p.mov("lsr", "none", "x")
  send_loop("g1", 6)
  p.lane("clrcnt")
  p.mov("lsr", "none", "x")
  p.jmp("y--", "g1")
  p.wait(1, "lane", LSR_EMPTY)
  p.set("x", 0, delay=31)
  p.lane("disable")
  p.label("end").jmp("always", "end")
  return p.words()


SHIFTCFG_HDLC_TX = 1 << 6  # OSR right with autopull at 32
HDLC_PAYLOADS = (
  (0xFF, 0xFF, 0xFF, 0x7E, 0x7F, 0x00, 0xA5),
  (0x01, 0x02, 0x03),
  (0x7E,) * 4 + (0xF8, 0x1F, 0x3E, 0xFC),
)


async def scn_hdlc_tx(rig, payload=HDLC_PAYLOADS[0]):
  """Flag, payload, FCS-16, flag as NRZI at 1 Mbit/s on uio[0]; the independent decoder reads the pad."""
  code = lct_more.hdlc_nrzi()
  await rig.owner(7, 0, 0)
  await lane_setup(rig, 0, code.tx.table, code.outmap, p=HDLC_P, sel1=lct.SEL_HIT, k=5, lsr_t=1, crc=(0x1021, 16))
  await rig.engine_cfg(0, 2, SHIFTCFG_HDLC_TX)
  await rig.load(0, hdlc_tx_prog())
  words = [8 * len(payload)] + words_lsb_first(payload)
  await feed(rig, words)
  await rig.run_until(lambda: any(o for _, _, o in rig.trace) and rig.uio_oe == 0,
                      60 * HDLC_P * (8 * len(payload) + 64))
  trace = rig.trace
  t0 = next(i for i in range(len(trace)) if trace[i][2] & 1)
  t1 = max(i for i in range(len(trace)) if trace[i][2] & 1)
  nbits = (t1 - t0) // HDLC_P
  levels = [(trace[t0 + k * HDLC_P + HDLC_P // 2][1] & 1) for k in range(1, nbits)]
  want = nrzi_levels(hdlc_frame_bits(hdlc_body_bits(payload)), 0)
  assert levels[:len(want)] == want, (levels, want)
  got, ok = hdlc_decode_levels(levels, 0)
  assert (got, ok) == (bytes(payload), True), (got, ok)
  assert await rig.err() == 0
  return {"payload": list(got), "fcs_ok": ok, "line_bits": len(want)}


def crc_msb_first(bits, width, poly, init):
  """Textbook shift-left CRC register over bits in line order."""
  reg, top = init, 1 << (width - 1)
  for b in bits:
    fb = b ^ (1 if reg & top else 0)
    reg = (reg << 1) & ((1 << width) - 1)
    if fb:
      reg ^= poly
  return reg


class HdlcSource:
  """Drives NRZI line levels onto uio_in[0], one per `p` clocks, then holds the last level."""

  def __init__(self, rig, levels, p):
    self.levels, self.p, self.t0 = levels, p, None
    rig.drive_uio(0, levels[0])
    rig.devices.append(self)

  def begin(self, rig):
    self.t0 = rig.t

  def step(self, rig):
    if self.t0 is None:
      return
    k = (rig.t - self.t0) // self.p
    rig.drive_uio(0, self.levels[min(k, len(self.levels) - 1)])


def hdlc_rx_prog():
  """Receiver on logical input 0. The lane decodes NRZI and drops inserted zeros; the flag is its event.
  Each decoded bit is read from the LSR one at a time and shifted into the ISR (autopush at 32). OSR
  counts the bits since the last flag: a flag after fewer than 8 bits is idle or an opening flag and
  restarts the frame (ISR, CRC); a later flag closes it, and the firmware pushes the partial ISR and the
  CRC register. The seven bits of the closing flag seen as data (0, five 1s, the event bit) are in both."""
  p = Prog()
  p.set("y", 0)
  p.set("x", 0xFFFF)
  p.mov("crc", "none", "x")
  p.lane("state", 1)
  p.lane("clrcnt")
  p.lane("clrevent")
  p.lane("crcon")
  p.mov("osr", "none", "y")
  p.lane("rx")
  p.label("bit").wait(0, "lane", LSR_EMPTY)
  p.mov("x", "none", "lsr")
  p.in_("x", 1)
  p.set("x", 0)
  p.mov("lsr", "none", "x")
  p.out("null", 1)
  p.jmp("event", "flag")
  p.jmp("always", "bit")
  p.label("flag").lane("clrevent")
  p.jmp("!osre", "reinit")
  p.lane("disable")
  p.push()
  p.mov("isr", "none", "crc")
  p.push()
  p.label("end").jmp("always", "end")
  p.label("reinit").set("x", 0xFFFF)
  p.mov("crc", "none", "x")
  p.mov("isr", "none", "y")
  p.mov("osr", "none", "y")
  p.jmp("always", "bit")
  return p.words()


SHIFTCFG_HDLC_RX = 8 | (1 << 14)  # OSR threshold 8 (bit count); ISR right, autopush at 32


async def scn_hdlc_rx(rig, payload=HDLC_PAYLOADS[0], corrupt=False):
  """An independently encoded frame (idle ones, flag, payload, FCS-16, flag) at 1 Mbit/s on uio_in[0]. The
  lane CRC unit runs over the frame and the closing flag's seven bits; a good frame leaves a constant.
  corrupt flips one payload bit after the FCS is computed."""
  body = hdlc_body_bits(payload)
  if corrupt:
    body[3] ^= 1
  frame_bits = len(body)
  levels = nrzi_levels([1] * 24 + hdlc_frame_bits(body) + [1] * 16, 1)
  code = lct_more.hdlc_nrzi()
  await rig.insel(1, 0, 5)
  await rig.insel(1, 1, 6)
  await lane_setup(rig, 1, code.rx.table, code.outmap, p=HDLC_P, s=HDLC_P // 2,
                   sync=(SYNC_HARD, EDGE_EITHER, 1), sel1=lct.SEL_HIT, k=5, lsr_t=32, lsb_first=False,
                   crc=(0x1021, 16))
  await rig.engine_cfg(1, 2, SHIFTCFG_HDLC_RX)
  await rig.load(1, hdlc_rx_prog())
  src = HdlcSource(rig, levels, HDLC_P)
  await rig.start(1)
  src.begin(rig)
  total = frame_bits + 7
  need = total // 32 + 2
  words = []
  for _ in range(400):
    await rig.cycle(HDLC_P * 16)
    words += await rig.rx_drain(1)
    if len(words) >= need:
      break
  assert len(words) == need, (len(words), need)
  k = total % 32
  bits = [(w >> i) & 1 for w in words[:total // 32] for i in range(32)]
  bits += [(words[total // 32] >> (32 - k + i)) & 1 for i in range(k)]
  assert bits[frame_bits:] == [0, 1, 1, 1, 1, 1, 1], bits[frame_bits:]
  data = bytes(value(reversed(bits[i:i + 8])) for i in range(0, frame_bits, 8))
  fcs_ok = hdlc_residue(data) == HDLC_GOOD_RESIDUE
  crc_word = words[-1]
  assert crc_word == crc_msb_first(bits, 16, 0x1021, 0xFFFF), hex(crc_word)
  good = crc_msb_first(hdlc_body_bits(b"\x01"), 16, 0x1021, 0xFFFF)
  assert good == int(format(HDLC_GOOD_RESIDUE, "016b")[::-1], 2) == 0x1D0F
  assert (crc_word == crc_msb_first([0, 1, 1, 1, 1, 1, 1], 16, 0x1021, good)) == fcs_ok
  assert fcs_ok == (not corrupt)
  assert data[:-2] == (bytes(payload) if not corrupt else bytes([payload[0] ^ 8]) + bytes(payload[1:]))
  assert await rig.err() == 0
  return {"payload": list(data[:-2]), "fcs_ok": fcs_ok, "crc_word": crc_word, "words": words}


# ---- 1-Wire master (Maxim AN126, DS18B20 datasheet: standard speed) -----------------------------------------

OW_US = CLOCKS_PER_US  # one engine tick is 1 us with DIV = 60
OW_RESET_LOW_MIN = 480  # us, DS18B20 datasheet "Initialization" and AN126 H
OW_SLOT_MIN, OW_SLOT_MAX = 60, 120  # us, DS18B20 datasheet "Read/Write Time Slots"
OW_WRITE1_LOW_MAX = 15  # us: the device samples 15-60 us after the falling edge
OW_WRITE0_LOW_MIN = 60
OW_READ_VALID = 15  # us the device holds a 0 after the falling edge
OW_PRESENCE_DELAY, OW_PRESENCE_LOW = 30, 120  # us; datasheet ranges 15-60 and 60-240


def dow_crc8(data):
  """Dallas/Maxim CRC-8, x^8 + x^5 + x^4 + 1 reflected (0x8C), initial 0 (Maxim AN27)."""
  crc = 0
  for byte in data:
    for _ in range(8):
      mix = (crc ^ byte) & 1
      crc >>= 1
      if mix:
        crc ^= 0x8C
      byte >>= 1
  return crc


def ow_rom(serial=bytes([0x67, 0x45, 0x23, 0x01, 0x00, 0x9A]), family=0x28, bad_crc=False):
  rom = bytes([family]) + serial
  return rom + bytes([dow_crc8(rom) ^ (0x10 if bad_crc else 0)])


class OneWireBus:
  """Open-drain line on uio[0] with a pull-up and one slave. The slave answers a reset with a presence pulse,
  samples write slots 30 us after the falling edge, and after READ ROM (0x33) returns its 64-bit ROM code,
  least significant bit first, holding a 0 for 15 us from the falling edge. rom = None means no device. The
  master's pull-down intervals are logged for the timing checks."""

  def __init__(self, rig, rom):
    self.rom = rom
    self.mode = "idle"
    self.pull = 0
    self.line_prev = 1
    self.fall_t = 0
    self.until = 0
    self.sample_at = None
    self.cmd, self.nbits = 0, 0
    self.rom_bit = 0
    self.master_low_since = None
    self.master_lows = []
    rig.drive_uio(0, 1)
    rig.devices.append(self)

  def step(self, rig):
    t = rig.t
    master_low = bool(rig.uio_oe & 1) and not rig.uio_out & 1
    if master_low and self.master_low_since is None:
      self.master_low_since = t
    if not master_low and self.master_low_since is not None:
      self.master_lows.append((self.master_low_since, t))
      self.master_low_since = None
    line = 0 if master_low or self.pull else 1
    rig.drive_uio(0, line)
    if self.rom is None:
      return
    fell, rose = self.line_prev == 1 and line == 0, self.line_prev == 0 and line == 1
    self.line_prev = line
    if fell:
      self.fall_t = t
      if self.mode == "cmd":
        self.sample_at = t + 30 * OW_US
      elif self.mode == "rom":
        bit = (self.rom[self.rom_bit // 8] >> (self.rom_bit % 8)) & 1
        self.rom_bit += 1
        if bit == 0:
          self.pull, self.until = 1, t + OW_READ_VALID * OW_US
        if self.rom_bit == 64:
          self.mode = "done"
    if rose and not self.pull and t - self.fall_t >= OW_RESET_LOW_MIN * OW_US:
      self.mode, self.until, self.nbits, self.cmd = "presence_wait", t + OW_PRESENCE_DELAY * OW_US, 0, 0
    if self.mode == "presence_wait" and t >= self.until:
      self.mode, self.pull, self.until = "presence", 1, t + OW_PRESENCE_LOW * OW_US
    elif self.mode == "presence" and t >= self.until:
      self.mode, self.pull = "cmd", 0
    elif self.pull and self.mode in ("rom", "done") and t >= self.until:
      self.pull = 0
    if self.sample_at is not None and t >= self.sample_at:
      self.cmd |= line << self.nbits
      self.nbits += 1
      self.sample_at = None
      if self.nbits == 8:
        self.mode = "rom" if self.cmd == 0x33 else "idle"


def onewire_prog():
  """READ ROM master. DIV = 60 makes one engine tick 1 us. The first FIFO word is the ROM command. Reset
  pulse (481 us), presence sample 69 us after release (pushed: 0 = a device answered), the command byte
  least significant bit first, then 64 read slots (6 us low, release, 69 us per slot). The lane receives
  the slots: a hard sync on each falling edge and a sample 10 us later, the CRC unit checks the ROM
  code (its register is 0 for a good code), and attach pushes the two ROM words. The CRC register
  is pushed last."""
  p = Prog()
  p.set("pindirs", 0)
  p.pull()
  p.set("pindirs", 1)
  p.set("x", 14)
  p.label("rl").jmp("x--", "rl", delay=31)
  p.set("pindirs", 0)
  p.set("x", 0, delay=31)
  p.set("x", 0, delay=31)
  p.set("x", 0, delay=3)
  p.in_("pins", 1)
  p.push()
  p.jmp("pin", "end", pin=0)
  p.set("x", 12)
  p.label("rec").jmp("x--", "rec", delay=31)
  p.set("y", 7)
  p.label("wb").out("x", 1)
  p.jmp("!x", "w0")
  p.set("pindirs", 1, delay=5)
  p.set("pindirs", 0, delay=31)
  p.set("x", 0, delay=29)
  p.jmp("y--", "wb")
  p.jmp("always", "wdone")
  p.label("w0").set("pindirs", 1, delay=31)
  p.set("x", 0, delay=29)
  p.set("pindirs", 0, delay=5)
  p.jmp("y--", "wb")
  p.label("wdone").lane("clrcrc")
  p.lane("crcon")
  p.set("y", 62)
  p.lane("rx")
  p.label("rs").set("pindirs", 1, delay=5)
  p.set("pindirs", 0, delay=31)
  p.set("x", 0, delay=29)
  p.jmp("y--", "rs")
  p.set("pindirs", 1, delay=5)
  p.set("pindirs", 0, delay=31)
  p.lane("disable")
  p.mov("isr", "none", "crc")
  p.push()
  p.label("end").jmp("always", "end")
  return p.words()


OW_LANE_P = 3900  # clocks; shorter than a read slot (69 us = 4140 clocks) so that every falling edge resyncs
OW_SAMPLE = 600  # clocks after the falling edge: 10 us, inside the 6 to 15 us window


async def scn_onewire_read_rom(rig, rom=None, present=True, command=0x33):
  rom = ow_rom() if rom is None else rom
  bus = OneWireBus(rig, rom if present else None)
  code = lct.nrz()
  await rig.owner(7, 0, 0)
  await rig.insel(0, 0, 5)
  await rig.insel(0, 1, 6)
  await lane_setup(rig, 0, code.rx.table, code.outmap, p=OW_LANE_P, s=OW_SAMPLE,
                   sync=(SYNC_HARD, EDGE_FALLING, 1), lsr_t=32, attach=True, crc=(0x31, 8))
  await rig.engine_cfg(0, 60, 1 << 13)
  await rig.load(0, onewire_prog())
  await rig.tx_put(0, command)
  await rig.start(0)
  need = 4 if present else 1
  words = []
  for _ in range(400):
    await rig.cycle(OW_US * 500)
    words += await rig.rx_drain(0)
    if len(words) >= need:
      break
  assert len(words) == need, words
  lows = [(b - a) // OW_US for a, b in bus.master_lows]
  starts = [a for a, _ in bus.master_lows]
  assert lows[0] >= OW_RESET_LOW_MIN, lows[0]
  if not present:
    assert words == [1] and len(lows) == 1
    return {"presence": 1}
  assert words[0] == 0
  assert bus.cmd == command and bus.nbits == 8
  for i in range(8):
    low = lows[1 + i]
    if (command >> i) & 1:
      assert 1 <= low <= OW_WRITE1_LOW_MAX, (i, low)
    else:
      assert OW_WRITE0_LOW_MIN <= low <= OW_SLOT_MAX, (i, low)
  assert len(lows) == 1 + 8 + 64, len(lows)
  assert all(1 <= low <= OW_WRITE1_LOW_MAX for low in lows[9:]), lows[9:]
  for k in range(2, len(starts)):
    assert OW_SLOT_MIN <= (starts[k] - starts[k - 1]) // OW_US <= OW_SLOT_MAX
  assert all((starts[k] - bus.master_lows[k - 1][1]) >= OW_US for k in range(1, len(starts)))
  got = words[1].to_bytes(4, "little") + words[2].to_bytes(4, "little")
  assert got == rom, (got.hex(), rom.hex())
  residue = words[3]
  assert (residue == 0) == (dow_crc8(got) == 0)
  return {"presence": 0, "rom": got.hex(), "family": got[0], "crc_ok": residue == 0, "residue": residue,
          "reset_low_us": lows[0]}
