"""Low-speed USB device firmware (two engines), a host model written from USB 2.0, and the enumeration
scenarios shared by the ISS tests (test_protocols_usbdev.py) and the RTL cocotb tests
(test/test_protocols_usbdev.py).

Engine 0 receives: lane 0 decodes NRZI and bit stuffing, the engine reads each decoded bit, cuts the packet
into 16-bit words, and forwards them to engine 1 with the end-of-packet (EOP) marker. Engine 1 is the
device: it recognises packets, keeps the control-transfer state, and transmits handshakes and data with
lane 1. See the header of usb_device.asm for the word formats.
"""

import isa
import lct
from protocols import Prog, lane_setup, SYNC_HARD, EDGE_EITHER, USB_J, USB_K, USB_SE0, USB_OUTMAP, USB_P

PID_SETUP, PID_IN, PID_OUT = 0x2D, 0x69, 0xE1
PID_DATA0, PID_DATA1 = 0xC3, 0x4B
PID_ACK, PID_NAK, PID_STALL = 0xD2, 0x5A, 0x1E
SYNC = 0x80

HUNT = 2
LSR_EMPTY = isa.LANE_FLAGS["lsr_empty"]
CHUNK_TAG = 0
TRAILER_TAG = 0x100  # plus the number of bits still missing from the last 16-bit word, 15 - r


EOP_STATE = 2


def tx_table():
  """usb_nrzi transmit plus an EOP: state 2 sends SE0, 3 sends SE0, 4 sends J and returns to state 0, so the
  lane's last symbol is J and the next packet starts from idle."""
  t = list(lct.usb_nrzi().tx.table)
  for state, (sym, nxt) in {2: (2, 3), 3: (2, 4), 4: (0, 0)}.items():
    for sel in range(8):
      t[lct.index(state, sel >> 2, (sel >> 1) & 1, sel & 1)] = lct.entry(nxt, sym, 0, lct.CNT_CLEAR)
  return t


def rx_table():
  """NRZI receive with unstuffing; SE0 (both lines low) yields one decoded 1 with the event flag.
  State = previous line level (0 J, 1 K), or HUNT before the first K of a sync. sel1 = counter hit
  (K = 6 ones), sel2 = pin B, sel0 = pin A. In HUNT the counter counts SE0 bit times; six in a row (4 us,
  more than the 2.5 us of USB 2.0, 7.1.7.5) is a bus reset and yields a decoded 1 with the event flag."""
  t = [0] * 128
  se0 = lambda s, hit: lct.index(s, 0, hit, 0)
  for hit in (0, 1):
    for state in (0, 1):
      t[se0(state, hit)] = lct.entry(HUNT, 1, 1, lct.CNT_CLEAR, 1)
      for b in (0, 1):
        for a in (0, 1):
          if b == 0 and a == 0:
            continue
          j = lct.index(state, b, hit, a)
          if hit:
            t[j] = lct.entry(a, 0, 0, lct.CNT_CLEAR)
          elif a == state:
            t[j] = lct.entry(state, 1, 1, lct.CNT_INC)
          else:
            t[j] = lct.entry(a, 0, 1, lct.CNT_CLEAR)
    for b in (0, 1):
      for a in (0, 1):
        j = lct.index(HUNT, b, hit, a)
        t[j] = lct.entry(1, 0, 1, lct.CNT_CLEAR) if a == 1 else lct.entry(HUNT, 0, 0, lct.CNT_CLEAR)
    t[se0(HUNT, hit)] = lct.entry(HUNT, 1, 1, lct.CNT_CLEAR, 1) if hit else lct.entry(HUNT, 0, 0, lct.CNT_INC)
  return t


def rx_build():
  """Engine 0. Words pushed to engine 1: low 16 bits are the tag, high 16 bits the payload.
  Chunk word: tag 1, 16 decoded bits (first bit in bit 16). The first chunk is sync and PID. A packet ends
  with one trailer word: tag 0x100 + (15 - r) where r is the bit count of the last chunk (a partial last
  chunk is pushed first, zero padded), payload the CRC16 register (residue over all bits after the PID).
  After the trailer engine 0 serves engine 1 until it receives a 0 word: a word 1..254 fetches a table
  halfword, 255 followed by the request bytes asks for the SETUP parse; the reply is one word."""
  p = Prog()
  p.label("arm")
  p.lane("disable")
  p.lane("state", HUNT)
  p.lane("clrcnt")
  p.lane("clrevent")
  p.lane("crcoff")
  p.set("x", 0)
  p.mov("isr", "none", "x")
  p.lane("rx")
  p.set("y", 15)
  p.label("pbit")
  p.wait(0, "lane", LSR_EMPTY)
  p.jmp("event", "bus_reset")
  p.mov("x", "none", "lsr")
  p.mov("lsr", "none", "x")
  p.in_("x", 1)
  p.jmp("y--", "pbit")
  tag_and_push(p)
  p.set("x", 0xFFFF)
  p.mov("crc", "none", "x")
  p.lane("crcon")
  p.label("chunk")
  p.set("y", 15)
  p.label("cbit")
  p.wait(0, "lane", LSR_EMPTY)
  p.jmp("event", "eop")
  p.mov("x", "none", "lsr")
  p.mov("lsr", "none", "x")
  p.in_("x", 1)
  p.jmp("y--", "cbit")
  tag_and_push(p)
  p.jmp("always", "chunk")
  p.label("eop")
  p.mov("x", "none", "y")
  p.add("x", -15)
  p.jmp("!x", "trailer")
  p.mov("x", "none", "y")
  p.label("pad")
  p.in_("null", 1)
  p.jmp("x--", "pad")
  tag_and_push(p)
  p.label("trailer")
  p.mov("x", "none", "y")
  p.add("x", TRAILER_TAG)
  p.in_("x", 16)
  p.mov("x", "none", "crc")
  p.in_("x", 16)
  p.push(other=True)
  p.label("serve")
  p.pull()
  p.out("x", 8)
  p.jmp("!x", "arm")
  p.add("x", -255)
  p.jmp("!x", "do_parse")
  p.add("x", 255)
  p.mov("osr", "none", "x")
  p.out("pc", 8)
  p.label("do_parse")
  p.pull()
  p.mov("t", "none", "osr")
  p.pull()
  parse(p)
  p.label("pdone")
  p.push(other=True)
  p.jmp("always", "serve")
  p.label("respond")
  p.mov("isr", "none", "y")
  p.push(other=True)
  p.jmp("always", "serve")
  # Bus reset: a packet with PID byte 0, which no host sends, then a trailer.
  p.label("bus_reset")
  p.set("x", 0)
  p.mov("isr", "none", "x")
  p.push(other=True)
  p.set("x", TRAILER_TAG)
  p.mov("isr", "none", "x")
  p.push(other=True)
  p.jmp("always", "serve")
  p.label("save")
  p.pull()
  p.mov("t", "none", "osr")
  p.jmp("always", "serve")
  p.label("restore")
  p.mov("y", "none", "t")
  p.jmp("always", "respond")
  p.label("table")
  for i in range(0, len(DESCRIPTOR_BYTES), 2):
    p.set("y", DESCRIPTOR_BYTES[i] | (DESCRIPTOR_BYTES[i + 1] << 8))
    p.jmp("always", "respond")
  return p


def tag_and_push(p):
  p.push(other=True)


# ---- Host model (USB 2.0 chapters 7 and 8), independent of the firmware ----------------------------

def crc5(value11):
  reg = 0x1F
  for i in range(11):
    fb = ((value11 >> i) & 1) ^ (reg & 1)
    reg >>= 1
    if fb:
      reg ^= 0x14
  return reg ^ 0x1F


def crc16(data):
  reg = 0xFFFF
  for byte in data:
    for i in range(8):
      fb = ((byte >> i) & 1) ^ (reg & 1)
      reg >>= 1
      if fb:
        reg ^= 0xA001
  return reg ^ 0xFFFF


def pid_byte(pid):
  return pid | ((~pid & 0xF) << 4)


def token(pid, addr, ep):
  v = addr | (ep << 7)
  v |= crc5(v) << 11
  return bytes([pid_byte(pid), v & 0xFF, v >> 8])


def data_packet(pid, payload):
  c = crc16(payload)
  return bytes([pid_byte(pid)]) + bytes(payload) + bytes([c & 0xFF, c >> 8])


def line_symbols(packet):
  """Sync, packet bytes LSB first, bit stuffing after six 1s, NRZI (0 toggles), EOP: two SE0 bit times then J."""
  bits = [(b >> i) & 1 for b in [SYNC] + list(packet) for i in range(8)]
  out, ones = [], 0
  for b in bits:
    out.append(b)
    ones = ones + 1 if b else 0
    if ones == 6:
      out.append(0)
      ones = 0
  level, syms = 0, []
  for b in out:
    if b == 0:
      level ^= 1
    syms.append(USB_K if level else USB_J)
  return syms + [USB_SE0, USB_SE0]


class Host:
  """Drives D+ and D- on uio_in[0:2] and watches the device on uio_out/uio_oe. Times are in clock
  cycles; a low-speed bit is USB_P cycles."""
  TIMEOUT_BITS = 18   # 7.1.19: a host gives up on a response after 16 to 18 bit times of idle
  WINDOW_BITS = (2.0, 6.5)  # 7.1.18: device turnaround, measured from the end of the EOP

  def __init__(self, rig, gap_bits=8):
    self.rig, self.gap_bits = rig, gap_bits
    self.log, self.gaps = [], []
    self.eop_end = None

  def drive(self, sym):
    self.rig.drive_uio(0, sym[0])
    self.rig.drive_uio(1, sym[1])

  async def idle(self, bits):
    self.drive(USB_J)
    await self.rig.cycle(int(bits * USB_P))

  async def send(self, packet):
    for sym in line_symbols(packet):
      self.drive(sym)
      await self.rig.cycle(USB_P)
    self.drive(USB_J)
    self.eop_end = self.rig.t

  def dev_state(self):
    r = self.rig
    if (r.uio_oe & 3) != 3:
      return None
    return (r.uio_out & 1, (r.uio_out >> 1) & 1)

  async def receive(self):
    """Wait for a device packet. Returns (bytes, gap in bit times) or (None, None) on timeout. Raises on
    framing errors (missing stuff bit, bad sync, PID check)."""
    r = self.rig
    self.drive(USB_J)
    limit = self.TIMEOUT_BITS * USB_P
    start = r.t
    while self.dev_state() != USB_K:
      if r.t - start > limit:
        return None, None
      await r.cycle(1)
    gap = (r.t - self.eop_end) / USB_P
    self.gaps.append(gap)
    sop = r.t
    await r.cycle(USB_P // 2)
    bits, prev, ones = [], USB_J, 0
    n = 0
    while True:
      s = self.dev_state()
      assert s is not None, "device released the line before EOP"
      if s == USB_SE0:
        break
      b = 1 if s == prev else 0
      prev = s
      if ones == 6:
        assert b == 0, "stuff bit missing"
        ones = 0
      else:
        ones = ones + 1 if b else 0
        bits.append(b)
      n += 1
      await r.cycle(USB_P)
    se0 = 0
    while self.dev_state() == USB_SE0:
      se0 += 1
      await r.cycle(1)
    j = 0
    while j < USB_P // 2 and self.dev_state() == USB_J:
      j += 1
      await r.cycle(1)
    self.last_eop = (se0, j)
    assert len(bits) % 8 == 0, "partial byte %s" % bits
    data = [sum(bits[8 * k + m] << m for m in range(8)) for k in range(len(bits) // 8)]
    assert data[0] == SYNC, "sync %02x" % data[0]
    pkt = bytes(data[1:])
    assert pkt[0] >> 4 == (~pkt[0]) & 0xF, "PID check"
    self.log.append(("dev", pkt))
    # leave the line idle for the rest of the device's J bit before the host speaks
    await r.cycle(USB_P)
    self.eop_end = r.t - USB_P
    return pkt, gap

  async def bus_reset(self, ms=10):
    """7.1.7.5: the host drives SE0 for at least 10 ms."""
    self.drive(USB_SE0)
    await self.rig.cycle(int(ms * 1e-3 * 1.5e6) * USB_P)
    self.drive(USB_J)

  async def gap(self):
    await self.idle(self.gap_bits)

  async def tx(self, packet):
    self.log.append(("host", bytes(packet)))
    await self.send(packet)

  async def handshake_or_data(self):
    return await self.receive()


# ---- Engine 1: the device -----------------------------------------------------------------------------
# State word in ISR: [2:0] s, [7:3] bytes left, [12:8] offset in the descriptor, [13] descriptor (0 device,
# 1 configuration), [31:16] pending address. T holds the device address.
# s: 0 idle, 1 SETUP token taken (data expected), 2 first IN gets a NAK, 3 data stage (next packet DATA1),
# 4 status IN after SET_ADDRESS, 5 OUT token taken (status data expected),
# 7 request not supported (STALL); 6 unused.
# While the SETUP data packet is received, ISR holds {wValue, bRequest, bmRequestType} and Y the clamped
# wLength; engine 0 parses them (parse). Engine 0's T holds the committed data-stage state: a host ACK
# saves ISR there, and an IN in state 3 restores it before sending, so a repeated IN resends the packet.

S_IDLE, S_SETUP, S_FIRSTIN, S_DATA, S_STATUS_IN, S_OUT, S_STATUS_KEEP, S_STALL = range(8)
OSR_THRESHOLD = 18  # bytes of the longest descriptor; the length clamp loop counts OSR shifts against it
CRC_RESIDUE = 0x1A  # CRC register after a good packet plus the decoded 1 that the SE0 step feeds

DEVICE_DESCRIPTOR = bytes([0x12, 0x01, 0x10, 0x01, 0x00, 0x00, 0x00, 0x08, 0x09, 0x12, 0x01, 0x00,
                           0x00, 0x01, 0x00, 0x00, 0x00, 0x01])
CONFIG_DESCRIPTOR = bytes([0x09, 0x02, 0x12, 0x00, 0x01, 0x01, 0x00, 0x80, 0x32,
                           0x09, 0x04, 0x00, 0x00, 0x00, 0xFF, 0x00, 0x00, 0x00])
DESCRIPTOR_BYTES = DEVICE_DESCRIPTOR + CONFIG_DESCRIPTOR
assert len(DEVICE_DESCRIPTOR) == len(CONFIG_DESCRIPTOR) == 18

RESPONSE_LOOPS = 2  # 64-cycle waits before LANE tx
RESPONSE_EXTRA = 0


def chunk_in(p, bad):
  p.pull()
  p.out("x", 16)
  p.jmp("x--", bad)


def token_match(p):
  p.pull()
  p.out("null", 16)
  p.out("x", 11)
  p.mov("y", "none", "t")
  p.jmp("x!=y", "drain")


def trailer_check(p, name, bad):
  p.pull()
  p.out("x", 16)
  p.add("x", -(TRAILER_TAG + 15))
  p.jmp("!x", name)
  p.jmp("always", bad)
  p.label(name)
  p.out("x", 16)
  p.add("x", -CRC_RESIDUE)


def set_state(p, value):
  p.set("x", value)
  p.mov("isr", "none", "x")


def dev_prog(p_cycles=USB_P):
  p = Prog()
  p.label("main")
  p.pull()
  p.out("null", 16)
  p.out("null", 8)
  p.out("x", 8)
  for pid, last, target in ((PID_SETUP, 0, "h_setup"), (PID_IN, PID_SETUP, "h_in"), (PID_OUT, PID_IN, "h_out"),
                            (PID_DATA0, PID_OUT, "h_data0"), (PID_DATA1, PID_DATA0, "h_data1"),
                            (PID_ACK, PID_DATA1, "h_ack"), (0, PID_ACK, "h_reset")):
    p.add("x", last - pid)
    p.jmp("!x", target)
  p.label("drain")
  p.pull()
  p.out("x", 16)
  p.jmp("!x", "drain")
  p.label("fin")
  p.mov("y", "none", "isr")
  p.set("x", 0)
  p.mov("isr", "none", "x")
  p.push(other=True)
  p.mov("isr", "none", "y")
  p.jmp("always", "main")
  p.label("bad_idle")
  set_state(p, S_IDLE)
  p.jmp("always", "fin")

  p.label("h_setup")
  token_match(p)
  set_state(p, S_SETUP)
  p.jmp("always", "drain")
  p.label("h_out")
  token_match(p)
  set_state(p, S_OUT)
  p.jmp("always", "drain")

  p.label("h_in")
  token_match(p)
  p.pull()
  p.out("x", 16)
  p.add("x", -(TRAILER_TAG + 15))
  p.jmp("!x", "in_go")
  p.jmp("always", "fin")
  p.label("in_go")
  p.mov("osr", "none", "isr")
  p.out("x", 3)
  p.add("x", -S_FIRSTIN)
  p.jmp("!x", "nak_once")
  p.add("x", -1)
  p.jmp("!x", "restore")
  p.add("x", -1)
  p.jmp("!x", "send_data")
  p.add("x", -(S_STALL - S_STATUS_IN))
  p.jmp("!x", "send_stall")
  p.add("x", S_STALL - S_STATUS_KEEP)
  p.jmp("!x", "send_data")      # status of SET_CONFIGURATION: the address stays at the host ACK
  p.jmp("always", "send_nak")
  p.label("nak_once")
  p.mov("x", "none", "isr")
  p.add("x", 1)
  p.mov("isr", "none", "x")
  p.jmp("always", "send_nak")

  # SETUP data: DATA0 with 8 bytes, only after an accepted SETUP token.
  p.label("h_data0")
  p.mov("osr", "none", "isr")
  p.out("x", 3)
  p.add("x", -S_SETUP)
  p.jmp("!x", "d0")
  p.jmp("always", "drain")
  p.label("d0")
  chunk_in(p, "bad_idle")  # bmRequestType, bRequest
  p.out("x", 16)
  p.in_("x", 16)
  chunk_in(p, "bad_idle")  # wValue
  p.out("x", 16)
  p.in_("x", 16)
  chunk_in(p, "bad_idle")  # wIndex
  chunk_in(p, "bad_idle")  # wLength
  p.out("y", 8)
  p.out("x", 8)
  p.jmp("!x", "d0_len")
  p.set("y", 255)
  p.label("d0_len")
  chunk_in(p, "bad_idle")  # CRC16
  trailer_check(p, "d0_tr", "bad_idle")
  p.jmp("!x", "d0_ok")
  p.jmp("always", "bad_idle")
  # Engine 0 parses the request while the ACK goes out: code 255, the clamped wLength, the request word.
  p.label("d0_ok")
  p.mov("osr", "none", "isr")
  p.set("x", 255)
  p.mov("isr", "none", "x")
  p.push(other=True)
  p.mov("isr", "none", "y")
  p.push(other=True)
  p.mov("isr", "none", "osr")
  p.push(other=True)
  p.set("x", PID_ACK | 0x100)
  p.jmp("always", "tx_go")

  # Status data: zero-length DATA1 after an accepted OUT token.
  p.label("h_data1")
  p.mov("osr", "none", "isr")
  p.out("x", 3)
  p.add("x", -S_OUT)
  p.jmp("!x", "d1")
  p.jmp("always", "drain")
  p.label("d1")
  chunk_in(p, "fin")
  trailer_check(p, "d1_tr", "fin")
  p.jmp("!x", "d1_ok")
  p.jmp("always", "fin")
  p.label("d1_ok")
  set_state(p, S_IDLE)

  # ---- Transmit: X = PID byte (bit 0 set: data, bit 8 set: ACK for SETUP data, then parse the request)
  p.label("send_ack")
  p.set("x", PID_ACK)
  p.jmp("always", "tx_go")
  p.label("send_nak")
  p.set("x", PID_NAK)
  p.jmp("always", "tx_go")
  p.label("send_stall")
  p.set("x", PID_STALL)
  p.jmp("always", "tx_go")
  p.label("restore")
  p.label("restore_code")
  p.set("x", 0)
  p.mov("isr", "none", "x")
  p.push(other=True)
  p.pull()
  p.mov("isr", "none", "osr")
  p.label("send_data")
  p.mov("osr", "none", "isr")
  p.out("null", 11)
  p.out("x", 1)
  p.jmp("!x", "pid0")
  p.set("x", PID_DATA0)
  p.jmp("always", "tx_go")
  p.label("pid0")
  p.set("x", PID_DATA1)
  p.label("tx_go")
  p.set("y", RESPONSE_LOOPS - 1)
  p.label("tx_w")
  p.jmp("y--", "tx_w", delay=31)
  p.set("y", SYNC, delay=RESPONSE_EXTRA)
  p.mov("osr", "none", "y")
  p.mov("lsr", "none", "osr")
  p.lane("tx")
  p.wait(1, "lane", LSR_EMPTY)
  p.mov("osr", "none", "x")
  p.mov("lsr", "none", "osr")
  p.out("y", 1)
  p.jmp("!y", "hs")
  p.set("x", 0xFFFF)
  p.mov("crc", "none", "x")
  p.jmp("always", "prep")
  p.label("hs")
  p.out("null", 7)
  p.out("y", 1)
  p.jmp("!y", "hs_end")
  p.pull()
  p.mov("isr", "none", "osr")
  p.label("hs_end")
  p.wait(1, "lane", LSR_EMPTY)
  p.jmp("always", "tx_end")

  # Data bytes: x, y hold the two bytes of the next table halfword; each byte is loaded into the LSR
  # as soon as the previous one has been sent, and the bookkeeping runs while it goes out.
  p.label("sd_wait")
  p.wait(1, "lane", LSR_EMPTY)
  p.lane("crcon")
  p.mov("osr", "none", "x")
  p.mov("lsr", "none", "osr")
  update(p)
  p.jmp("!x", "sd_crc")
  p.wait(1, "lane", LSR_EMPTY)
  p.mov("osr", "none", "y")
  p.mov("lsr", "none", "osr")
  update(p)
  p.mov("osr", "none", "isr")
  p.out("null", 8)
  p.out("x", 3)
  p.jmp("!x", "sd_crc")
  p.label("prep")
  p.mov("osr", "none", "isr")
  p.out("null", 3)
  p.out("x", 5)
  p.jmp("!x", "sd_crc")
  p.mov("osr", "none", "isr")
  p.out("null", 8)
  p.out("x", 5)
  p.out("y", 1)
  p.label("tbl_base_add")
  p.add("x", 0)
  p.jmp("!y", "fetch")
  p.add("x", 18)
  p.label("fetch")
  p.mov("y", "none", "isr")
  p.mov("isr", "none", "x")
  p.push(other=True)
  p.mov("isr", "none", "y")
  p.pull()
  p.label("sd_got")
  p.out("x", 8)
  p.out("y", 8)
  p.jmp("always", "sd_wait")
  p.label("sd_crc")
  p.wait(1, "lane", LSR_EMPTY)
  p.lane("crcoff")
  p.mov("osr", "reverse", "crc")
  p.out("null", 16)
  p.out("x", 16)
  p.mov("osr", "invert", "x")
  p.mov("lsr", "none", "osr")
  p.wait(1, "lane", LSR_EMPTY)
  p.out("null", 8)
  p.mov("lsr", "none", "osr")
  p.wait(1, "lane", LSR_EMPTY)
  p.label("tx_end")
  p.lane("state", EOP_STATE)
  p.set("x", 0, delay=31)
  p.set("x", 0, delay=31)
  p.lane("disable")
  p.jmp("always", "fin")

  # Host ACK (8.6.4): the state the last transmission left becomes the committed copy in engine 0's T, and
  # the status stage of SET_ADDRESS takes the new address only now (9.4.6).
  p.label("h_ack")
  p.mov("y", "none", "isr")
  p.label("save_code")
  p.set("x", 0)
  p.mov("isr", "none", "x")
  p.push(other=True)
  p.mov("isr", "none", "y")
  p.push(other=True)
  p.mov("isr", "none", "y")
  p.mov("osr", "none", "isr")
  p.out("x", 3)
  p.add("x", -S_STATUS_IN)
  p.jmp("!x", "apply")
  p.jmp("always", "drain")
  p.label("apply")
  p.mov("osr", "none", "isr")
  p.out("null", 16)
  p.out("x", 16)
  p.label("h_reset")  # X = 0 here: address 0, idle
  p.mov("t", "none", "x")
  set_state(p, S_IDLE)
  p.jmp("always", "drain")

  return p


def update(p):
  p.mov("x", "none", "isr")
  p.add("x", 248)
  p.mov("isr", "none", "x")
  p.mov("osr", "none", "isr")
  p.out("null", 3)
  p.out("x", 5)


def parse(p):
  """Request word: bmRequestType, bRequest, wValue; T holds the clamped wLength. K = bRequest for a standard
  device-to-host request, bRequest + 0x40 for host-to-device, 255 otherwise."""
  p.out("x", 8)
  p.out("y", 8)
  p.jmp("!x", "pk_out")
  p.add("x", -128)
  p.jmp("!x", "pk_done")
  p.set("y", 255)
  p.jmp("always", "pk_done")
  p.label("pk_out")
  p.add("y", 0x40)
  p.label("pk_done")
  p.mov("x", "none", "y")
  p.add("x", -6)
  p.jmp("!x", "pget")
  p.add("x", 6 - 0x45)
  p.jmp("!x", "pset")
  p.add("x", 0x45 - 0x49)
  p.jmp("!x", "pconf")
  p.label("preq_stall")
  set_state(p, S_STALL)
  p.jmp("always", "pdone")
  # SET_CONFIGURATION 0 or 1 (9.4.7): the only configuration has no endpoints beyond 0, so only the status
  # stage is needed
  p.label("pconf")
  p.out("y", 8)
  p.out("x", 8)
  p.jmp("!x", "pconf_hi")
  p.jmp("always", "preq_stall")
  p.label("pconf_hi")
  p.mov("x", "none", "y")
  p.jmp("!x", "pconf_ok")
  p.add("x", -1)
  p.jmp("!x", "pconf_ok")
  p.jmp("always", "preq_stall")
  p.label("pconf_ok")
  set_state(p, S_STATUS_KEEP)
  p.jmp("always", "pdone")
  p.label("pset")
  p.out("y", 8)
  p.out("x", 8)
  p.jmp("!x", "pset_ok")
  p.jmp("always", "preq_stall")
  p.label("pset_ok")
  p.set("x", S_STATUS_IN)
  p.in_("x", 16)
  p.mov("x", "none", "y")
  p.in_("x", 16)
  p.jmp("always", "pdone")
  p.label("pget")
  p.out("x", 8)
  p.jmp("!x", "pget1")
  p.jmp("always", "preq_stall")
  p.label("pget1")
  p.out("x", 8)
  p.add("x", -1)
  p.jmp("!x", "pdev")
  p.add("x", -1)
  p.jmp("!x", "pcfg")
  p.jmp("always", "preq_stall")
  p.label("pdev")
  p.set("x", S_FIRSTIN)
  p.jmp("always", "plen")
  p.label("pcfg")
  p.set("x", 0x2000 | S_FIRSTIN)
  p.label("plen")
  p.mov("y", "none", "t")
  p.mov("osr", "none", "x")
  p.label("pml")
  p.jmp("!y", "pmd")
  p.add("y", -1)
  p.add("x", 8)
  p.out("null", 1)
  p.jmp("!osre", "pml")
  p.label("pmd")
  p.add("x", 1)  # the committed copy is the data stage: the first IN NAKs and then restores it
  p.mov("t", "none", "x")
  p.add("x", -1)
  p.in_("x", 16)
  p.set("x", 0)
  p.in_("x", 16)


def build_rx():
  return rx_build()


def build_dev():
  base = build_rx().labels["table"]
  p = dev_prog()
  i = p.labels["tbl_base_add"]
  op, _, delay, side, target = p.items[i]
  p.items[i] = (op, isa.add_operand("x", base), delay, side, target)
  rx = build_rx().labels
  for code in ("save", "restore"):
    i = p.labels[code + "_code"]
    op, _, delay, side, target = p.items[i]
    p.items[i] = (op, isa.set_operand("x", rx[code]), delay, side, target)
  return p


# ---- Scenarios ----------------------------------------------------------------------------------------

PID_NAMES = {PID_SETUP: "SETUP", PID_IN: "IN", PID_OUT: "OUT", PID_DATA0: "DATA0", PID_DATA1: "DATA1",
             PID_ACK: "ACK", PID_NAK: "NAK", PID_STALL: "STALL"}


def describe(direction, pkt):
  pid = PID_NAMES.get(pkt[0], "PID %02x" % pkt[0])
  if pkt[0] in (PID_SETUP, PID_IN, PID_OUT):
    v = pkt[1] | (pkt[2] << 8)
    return "%s> %s addr=%d ep=%d crc5=%s" % (direction, pid, v & 0x7F, (v >> 7) & 0xF,
                                              "ok" if crc5(v & 0x7FF) == v >> 11 else "BAD")
  if pkt[0] in (PID_DATA0, PID_DATA1):
    body = pkt[1:-2]
    ok = crc16(body) == pkt[-2] | (pkt[-1] << 8)
    return "%s> %s %s crc16=%s" % (direction, pid, body.hex(" ") or "(zero length)", "ok" if ok else "BAD")
  return "%s> %s" % (direction, pid)


async def configure(rig, sync_div=2):
  await rig.insel(0, 0, 5)
  await rig.insel(0, 1, 6)
  await rig.owner(7, 1, 0)
  await rig.owner(8, 1, 1)
  await lane_setup(rig, 0, rx_table(), USB_OUTMAP, p=USB_P, s=USB_P // 2, sync=(SYNC_HARD, EDGE_EITHER, 1),
                   sel1=lct.SEL_HIT, sel2=lct.SEL_PIN_B, k=6, lsr_t=32, lsb_first=False, crc=(0x8005, 16))
  await lane_setup(rig, 1, tx_table(), USB_OUTMAP, p=USB_P, sel1=lct.SEL_HIT, k=6, lsr_t=8, crc=(0x8005, 16))
  await rig.engine_cfg(0, 2, OSR_THRESHOLD)
  await rig.engine_cfg(1, 2)
  await rig.load(0, build_rx().words())
  await rig.load(1, build_dev().words())
  await rig.start(0)
  await rig.start(1)


class Enumeration:
  def __init__(self, host):
    self.h = host
    self.transcript = []

  async def tx(self, pkt):
    self.transcript.append(describe("H", pkt))
    await self.h.idle(self.h.gap_bits)
    await self.h.tx(pkt)

  async def rx(self):
    pkt, gap = await self.h.receive()
    if pkt is None:
      self.transcript.append("D> (no response in %d bit times)" % Host.TIMEOUT_BITS)
    else:
      lo, hi = Host.WINDOW_BITS
      assert lo <= gap <= hi, "device turnaround %.2f bit times outside %s" % (gap, Host.WINDOW_BITS)
      self.transcript.append(describe("D", pkt) + "  [turnaround %.1f bit]" % gap)
    return pkt

  async def setup_stage(self, addr, request, corrupt=False):
    await self.tx(token(PID_SETUP, addr, 0))
    data = data_packet(PID_DATA0, request)
    if corrupt:
      data = bytes([data[0], data[1] ^ 0x10]) + data[2:]
    await self.tx(data)
    return await self.rx()

  async def control_read(self, addr, request, max_len, drop_acks=()):
    """drop_acks: indices of data packets whose ACK the host withholds, as if the packet arrived corrupted
    (8.6.4); the host then repeats the IN and the device must resend the same packet with the same toggle."""
    ack = await self.setup_stage(addr, request)
    assert ack == bytes([pid_byte(PID_ACK)]), ack
    got, toggle, naks, n, last = b"", PID_DATA1, 0, 0, None
    while True:
      await self.tx(token(PID_IN, addr, 0))
      pkt = await self.rx()
      if pkt == bytes([pid_byte(PID_NAK)]):
        naks += 1
        assert naks < 4
        continue
      assert pkt[0] == toggle, "data toggle %02x" % pkt[0]
      assert crc16(pkt[1:-2]) == pkt[-2] | (pkt[-1] << 8)
      if last is not None:
        assert pkt == last, "retry sent %s, first try %s" % (pkt.hex(), last.hex())
      elif n in drop_acks:
        self.transcript.append("H  (ACK withheld)")
        last = pkt
        await self.h.idle(Host.TIMEOUT_BITS)
        continue
      last, n = None, n + 1
      await self.tx(bytes([pid_byte(PID_ACK)]))
      got += pkt[1:-2]
      toggle = PID_DATA0 if toggle == PID_DATA1 else PID_DATA1
      if len(pkt) - 3 < 8 or len(got) >= max_len:
        break
    await self.tx(token(PID_OUT, addr, 0))
    await self.tx(data_packet(PID_DATA1, b""))
    ack = await self.rx()
    assert ack == bytes([pid_byte(PID_ACK)]), ack
    return got

  async def set_address(self, addr, new, drop_ack=False):
    """drop_ack: withhold the ACK of the status packet; the device must keep the old address until the
    status stage completes (9.4.6) and answer the repeated IN."""
    await self.control_write(addr, bytes([0x00, 0x05, new, 0x00, 0x00, 0x00, 0x00, 0x00]), drop_ack)

  async def control_write(self, addr, request, drop_ack=False):
    """A request without data stage: SETUP, then a status stage of IN tokens until the zero-length DATA1."""
    ack = await self.setup_stage(addr, request)
    assert ack == bytes([pid_byte(PID_ACK)]), ack
    while True:
      await self.tx(token(PID_IN, addr, 0))
      pkt = await self.rx()
      if pkt == bytes([pid_byte(PID_NAK)]):
        continue
      if drop_ack:
        assert pkt == data_packet(PID_DATA1, b""), pkt
        self.transcript.append("H  (ACK withheld)")
        await self.h.idle(Host.TIMEOUT_BITS)
        drop_ack = False
        continue
      break
    assert pkt == data_packet(PID_DATA1, b""), pkt
    await self.tx(bytes([pid_byte(PID_ACK)]))


def get_descriptor(kind, index, length):
  return bytes([0x80, 0x06, index, kind, 0x00, 0x00, length & 0xFF, length >> 8])


def set_configuration(value):
  return bytes([0x00, 0x09, value, 0x00, 0x00, 0x00, 0x00, 0x00])


async def scn_enumerate(rig, new_addr=7, recovery_bits=100):
  await configure(rig)
  host = Host(rig)
  await host.idle(10)
  e = Enumeration(host)
  d8 = await e.control_read(0, get_descriptor(1, 0, 8), 8)
  await e.set_address(0, new_addr)
  await host.idle(recovery_bits)
  d18 = await e.control_read(new_addr, get_descriptor(1, 0, 18), 18)
  c9 = await e.control_read(new_addr, get_descriptor(2, 0, 9), 9)
  c18 = await e.control_read(new_addr, get_descriptor(2, 0, c9[2]), c9[2])
  await e.control_write(new_addr, set_configuration(1))
  d8b = await e.control_read(new_addr, get_descriptor(1, 0, 8), 8)  # the value 1 must not become the address
  assert d8 == DEVICE_DESCRIPTOR[:8] and d18 == DEVICE_DESCRIPTOR and d8b == d8
  assert c9 == CONFIG_DESCRIPTOR[:9] and c18 == CONFIG_DESCRIPTOR
  assert await rig.err() == 0
  return {"transcript": e.transcript, "device": d18, "config": c18, "gaps": [round(g * USB_P) for g in host.gaps]}


async def scn_negative(rig):
  """Packets the device must not answer: SETUP data with a bad CRC16, tokens and SETUP for another address.
  Then a request it does not support (STALL), and a good enumeration step to show it recovered."""
  await configure(rig)
  host = Host(rig)
  await host.idle(10)
  e = Enumeration(host)
  ack = bytes([pid_byte(PID_ACK)])
  assert await e.setup_stage(0, get_descriptor(1, 0, 8), corrupt=True) is None
  await e.tx(token(PID_IN, 0, 0))
  assert await e.rx() == bytes([pid_byte(PID_NAK)])  # no SETUP was accepted: the idle device NAKs
  assert await e.setup_stage(5, get_descriptor(1, 0, 8)) is None
  await e.tx(token(PID_IN, 5, 0))
  assert await e.rx() is None
  await e.tx(token(PID_IN, 0, 1))
  assert await e.rx() is None
  for request in (bytes([0x80, 0x00, 0, 0, 0, 0, 2, 0]), set_configuration(2)):
    assert await e.setup_stage(0, request) == ack
    await e.tx(token(PID_IN, 0, 0))
    assert await e.rx() == bytes([pid_byte(PID_STALL)])
  d8 = await e.control_read(0, get_descriptor(1, 0, 8), 8)
  assert d8 == DEVICE_DESCRIPTOR[:8]
  assert await rig.err() == 0
  return {"transcript": e.transcript, "gaps": [round(g * USB_P) for g in host.gaps]}


async def scn_retry(rig, new_addr=7):
  """Lost handshakes (8.6.4): the host withholds the ACK of the status packet of SET_ADDRESS and of the first,
  a middle, and the last data packet of descriptor reads; each time it repeats the IN and expects the
  same packet again."""
  await configure(rig)
  host = Host(rig)
  await host.idle(10)
  e = Enumeration(host)
  d8 = await e.control_read(0, get_descriptor(1, 0, 8), 8, drop_acks=(0,))
  await e.set_address(0, new_addr, drop_ack=True)
  await host.idle(100)
  d18 = await e.control_read(new_addr, get_descriptor(1, 0, 18), 18, drop_acks=(1, 2))
  c18 = await e.control_read(new_addr, get_descriptor(2, 0, 18), 18, drop_acks=(0,))
  assert d8 == DEVICE_DESCRIPTOR[:8] and d18 == DEVICE_DESCRIPTOR and c18 == CONFIG_DESCRIPTOR
  assert await rig.err() == 0
  return {"transcript": e.transcript, "gaps": [round(g * USB_P) for g in host.gaps]}


async def scn_bus_reset(rig, reset_ms=10):
  """Bus reset (7.1.7.5, 9.1.1.3): the host resets the attached device, enumerates it to address 9, starts a
  descriptor read, and resets it again in the middle of the data stage. The device must answer only at
  address 0 afterwards and enumerate again from the start."""
  await configure(rig)
  host = Host(rig)
  await host.idle(10)
  e = Enumeration(host)
  e.transcript.append("H  bus reset %d ms" % reset_ms)
  await host.bus_reset(reset_ms)
  await host.idle(10)
  await e.control_read(0, get_descriptor(1, 0, 8), 8)
  await e.set_address(0, 9)
  await host.idle(100)
  assert await e.setup_stage(9, get_descriptor(1, 0, 18)) == bytes([pid_byte(PID_ACK)])
  pkt = bytes([pid_byte(PID_NAK)])
  while pkt == bytes([pid_byte(PID_NAK)]):
    await e.tx(token(PID_IN, 9, 0))
    pkt = await e.rx()
  assert pkt[0] == PID_DATA1, pkt
  await e.tx(bytes([pid_byte(PID_ACK)]))
  e.transcript.append("H  bus reset %d ms" % reset_ms)
  await host.bus_reset(reset_ms)
  await host.idle(10)
  await e.tx(token(PID_IN, 9, 0))
  assert await e.rx() is None
  await e.tx(token(PID_IN, 0, 0))
  assert await e.rx() == bytes([pid_byte(PID_NAK)])
  d8 = await e.control_read(0, get_descriptor(1, 0, 8), 8)
  await e.set_address(0, 9)
  await host.idle(100)
  d18 = await e.control_read(9, get_descriptor(1, 0, 18), 18)
  assert d8 == DEVICE_DESCRIPTOR[:8] and d18 == DEVICE_DESCRIPTOR
  assert await rig.err() == 0
  return {"transcript": e.transcript, "gaps": [round(g * USB_P) for g in host.gaps]}
