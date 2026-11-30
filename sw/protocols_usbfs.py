"""Full-speed USB device firmware (12 Mbit/s, 5 clocks per bit at 60 MHz, two engines), a host model written
from USB 2.0 chapters 7 and 8, and the enumeration scenarios shared by the ISS tests (test_protocols_usbfs.py)
and the RTL cocotb tests (test/test_protocols_usbfs.py).

Engine 0 receives. Lane 0 decodes NRZI and drops stuff bits; the engine counts decoded bits from the lane event
flag (it never reads a bit), cuts the packet into 32-bit words, and pushes them to engine 1. Engine 1 is the
device: it recognises packets, keeps the control-transfer state, and transmits with lane 1 from replies built
ahead of time (descriptor packets with their CRC16 are constants in a table). The word formats and the
timing budget are in the header of examples/usbfs_rx.asm and examples/usbfs_dev.asm.
"""

import isa
import lct
from protocols import Prog, lane_setup, SYNC_HARD, EDGE_EITHER, crc_reference
import protocols_usbdev as ld

P = 5                                   # clocks per bit
FS_J, FS_K, FS_SE0 = (1, 0), (0, 1), (0, 0)   # (D+, D-)
FS_OUTMAP = [FS_J, FS_K, FS_SE0, FS_SE0]
HUNT, FIRST = 2, 3
RESET_TAG = 0x7F                        # low byte of the word that reports a bus reset

PID_SETUP, PID_IN, PID_OUT, PID_SOF = 0x2D, 0x69, 0xE1, 0xA5
PID_DATA0, PID_DATA1 = 0xC3, 0x4B
PID_ACK, PID_NAK, PID_STALL = 0xD2, 0x5A, 0x1E
SYNC = 0x80

DEVICE_DESCRIPTOR = bytes([0x12, 0x01, 0x00, 0x02, 0x00, 0x00, 0x00, 0x08, 0x66, 0x66, 0x01, 0x00,
                           0x00, 0x01, 0x00, 0x00, 0x00, 0x01])
CONFIG_DESCRIPTOR = bytes([0x09, 0x02, 0x12, 0x00, 0x01, 0x01, 0x00, 0x80, 0x32,
                           0x09, 0x04, 0x00, 0x00, 0x00, 0xFF, 0x00, 0x00, 0x00])
assert len(DEVICE_DESCRIPTOR) == len(CONFIG_DESCRIPTOR) == 18


# ---- References written from USB 2.0 (8.3.5, 8.3.6) -----------------------------------------------

def crc5(value11):
  """Token CRC5: x^5 + x^2 + 1, register preset to ones, data LSB first, result inverted."""
  reg = 0x1F
  for i in range(11):
    fb = ((value11 >> i) & 1) ^ (reg & 1)
    reg >>= 1
    if fb:
      reg ^= 0x14
  return reg ^ 0x1F


def crc16(data):
  """Data CRC16: x^16 + x^15 + x^2 + 1, preset to ones, bytes LSB first, result inverted."""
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


def stuffed_bits(packet, sync=True):
  bits = [(b >> i) & 1 for b in ([SYNC] if sync else []) + list(packet) for i in range(8)]
  out, ones = [], 0
  for b in bits:
    out.append(b)
    ones = ones + 1 if b else 0
    if ones == 6:
      out.append(0)
      ones = 0
  return out


def line_symbols(packet):
  """Sync, packet bytes LSB first, bit stuffing after six 1s, NRZI (0 toggles), then SE0 for two bit times."""
  level, syms = 0, []
  for b in stuffed_bits(packet):
    if b == 0:
      level ^= 1
    syms.append(FS_K if level else FS_J)
  return syms + [FS_SE0, FS_SE0]


# ---- Lane tables ----------------------------------------------------------------------------------

def rx_table():
  """NRZI receive with unstuffing. State = previous D+ level (0 after K, 1 after J), HUNT between packets, or
  FIRST after the K that starts a sync. sel0 = pin A (D+), sel1 = counter hit (K = 6 ones), sel2 = pin B (D-).
  SE0 ends the packet silently (HUNT, no event); decoded bits carry the event flag, a stuff bit does not.
  The first hard resync can leave the strobe on the edge cycle itself, so the first K bit is sampled twice;
  a K sampled again in FIRST is that repeat (a legal sync has J as its second bit) and is dropped."""
  t = [0] * 128
  for hit in (0, 1):
    for b in (0, 1):
      for a in (0, 1):
        for state in (0, 1, HUNT, FIRST):
          if state == HUNT:
            e = lct.entry(FIRST, 0, 1, lct.CNT_CLEAR, 1) if (a, b) == (0, 1) else lct.entry(HUNT, 0, 0, lct.CNT_CLEAR)
          elif a == b:
            e = lct.entry(HUNT, 0, 0, lct.CNT_CLEAR)
          elif state == FIRST:
            e = lct.entry(0, 0, 0, lct.CNT_CLEAR) if a == 0 else lct.entry(1, 0, 1, lct.CNT_CLEAR, 1)
          elif hit:
            e = lct.entry(HUNT, 0, 0, lct.CNT_CLEAR) if a == state else lct.entry(a, 0, 0, lct.CNT_CLEAR)
          elif a == state:
            e = lct.entry(state, 1, 1, lct.CNT_INC, 1)
          else:
            e = lct.entry(a, 0, 1, lct.CNT_CLEAR, 1)
          t[lct.index(state, b, hit, a)] = e
  return t


def tx_table():
  return ld.tx_table()


# ---- Engine 0: receiver ---------------------------------------------------------------------------

def rx_build():
  """Words pushed to engine 1 (little-endian, first received bit in bit 0): every full 32 bits of the packet
  from the first sync bit (token: sync, PID, address and endpoint, CRC5; data: sync, PID, ...), then at the
  end of packet (EOP) the META word, the CRC16 register (zero-extended), then IRQ flag 0. The CRC register
  after the last bit depends on the bits and on their number, so engine 1 checks a packet by comparing it with
  the constant of the packet it expects; a handshake (16 bits) has no word of its own and is recognised by
  its META alone. SE0 for 150 clocks without a packet pushes the word RESET_TAG alone and sets IRQ 0 again.
  The engine is re-armed (word counter, CRC preset, event flag) before the line returns to J, so a host that
  waits only the 2 bit times of 7.1.18.1 is heard."""
  p = Prog()
  p.lane("state", HUNT)
  p.lane("crcon")
  p.lane("rx")
  p.jmp("always", "arm")
  p.label("got")
  p.lane("clrevent")
  p.mov("isr", "none", "lsr")
  p.jmp("y--", "spin")
  p.push(block=False, other=True)
  p.set("y", 31)
  p.label("spin")
  p.jmp("event", "got")
  p.jmp("pin", "spin", pin=1)
  p.jmp("event", "got")
  p.jmp("pin", "spin", pin=0)
  p.jmp("event", "got")
  p.jmp("pin", "spin", pin=1)
  p.mov("isr", "none", "crc")
  p.push(block=False, other=True)
  p.irq("set", 0)
  p.label("arm")
  p.set("y", 31)
  p.set("x", 0xFFFF)
  p.mov("crc", "none", "x")
  p.lane("clrevent")
  p.set("x", 50)
  p.label("wj")
  p.jmp("pin", "spin", pin=0)
  p.jmp("pin", "spin", pin=1)
  p.jmp("x--", "wj")
  p.set("x", RESET_TAG)
  p.mov("isr", "none", "x")
  p.push(block=False, other=True)
  p.irq("set", 0)
  p.wait(1, "pin", 0)
  p.jmp("always", "spin")
  return p


# ---- Host model (USB 2.0 chapters 7 and 8), independent of the firmware ---------------------------

class Bus:
  """The two data lines: the device drives them when both output enables are set, otherwise the host does
  (idle J). The result goes to uio_in[1:0], so the chip hears its own transmission as a receiver does."""

  def __init__(self, rig):
    self.rig = rig
    self.host = FS_J
    rig.devices.append(self)
    self.apply()

  def device_state(self):
    r = self.rig
    if (r.uio_oe & 3) != 3:
      return None
    return (r.uio_out & 1, (r.uio_out >> 1) & 1)

  def apply(self):
    s = self.device_state() or self.host
    self.rig.drive_uio(0, s[0])
    self.rig.drive_uio(1, s[1])

  def step(self, rig):
    self.apply()


class Host:
  TIMEOUT_BITS = 18            # 7.1.19.1: a host gives up on a response after 16 to 18 bit times of idle
  WINDOW = (2 * P, int(6.5 * P))    # 7.1.18.1, 7.1.19.1: turnaround from the end of EOP, in clocks

  def __init__(self, rig, gap=40):
    self.rig, self.gap_clocks = rig, gap
    self.bus = Bus(rig)
    self.gaps, self.eop_end = [], None
    self.ppm = 0
    self.log = []
    self.eop_shapes = []

  def drive(self, sym):
    self.bus.host = sym
    self.bus.apply()

  async def idle(self, clocks):
    self.drive(FS_J)
    await self.rig.cycle(clocks)

  async def send(self, packet):
    """Each line state is held for a whole number of clocks that follows the host bit period (P clocks scaled
    by 1 + ppm / 1e6), so a host that is a little fast or slow shifts the bit edges against the lane phase."""
    t = 0.0
    for sym in line_symbols(packet):
      self.drive(sym)
      n = round(t + P * (1 + self.ppm * 1e-6)) - round(t)
      t += P * (1 + self.ppm * 1e-6)
      await self.rig.cycle(n)
    self.drive(FS_J)
    self.eop_end = self.rig.t

  async def tx(self, packet):
    self.log.append(("host", bytes(packet)))
    await self.send(packet)

  async def receive(self):
    """Wait for a device packet. Returns (packet, gap in clocks) or (None, None) when nothing starts within
    the host timeout. Checks bit timing (every line state lasts whole bit times, SE0 two bit times), NRZI,
    stuffing, sync, PID check, and the CRC16 of data packets."""
    r = self.rig
    self.drive(FS_J)
    start = r.t
    while self.bus.device_state() != FS_K:
      if r.t - start > self.TIMEOUT_BITS * P:
        return None, None
      await r.cycle(1)
    t0 = len(r.trace) - 1
    gap = t0 - self.eop_end + 1
    self.gaps.append(gap)
    while (r.uio_oe & 3) == 3:
      await r.cycle(1)
    t1 = len(r.trace) - 1   # first cycle after the device released the lines
    states = [((out & 1, (out >> 1) & 1)) for _, out, _ in r.trace[t0:t1]]
    runs = []
    for s in states:
      if runs and runs[-1][0] == s:
        runs[-1][1] += 1
      else:
        runs.append([s, 1])
    assert runs[-1][0] == FS_J and runs[-2][0] == FS_SE0, "no EOP: %s" % runs[-3:]
    assert runs[-2][1] == 2 * P, "EOP SE0 lasts %d clocks" % runs[-2][1]
    assert P <= runs[-1][1] <= 2 * P, "J after EOP lasts %d clocks" % runs[-1][1]
    self.eop_shapes.append((runs[-2][1], runs[-1][1]))
    bits, prev = [], FS_J
    for s, n in runs[:-2]:
      assert n % P == 0, "line state %s lasts %d clocks, not whole bit times" % (s, n)
      assert s != prev and s in (FS_J, FS_K)
      bits += [0] + [1] * (n // P - 1)
      prev = s
    out, ones = [], 0
    for b in bits:
      if ones == 6:
        assert b == 0, "stuff bit missing"
        ones = 0
        continue
      ones = ones + 1 if b else 0
      out.append(b)
    assert len(out) % 8 == 0, "partial byte %s runs %s" % (out, runs)
    data = [sum(out[8 * k + m] << m for m in range(8)) for k in range(len(out) // 8)]
    assert data[0] == SYNC, "sync %02x" % data[0]
    pkt = bytes(data[1:])
    assert pkt[0] >> 4 == (~pkt[0]) & 0xF, "PID check"
    if pkt[0] in (PID_DATA0, PID_DATA1):
      assert crc16(pkt[1:-2]) == pkt[-2] | (pkt[-1] << 8), "CRC16 of the device packet"
    self.log.append(("dev", pkt))
    return pkt, gap

  async def bus_reset(self, clocks):
    self.drive(FS_SE0)
    await self.rig.cycle(clocks)
    self.drive(FS_J)
    self.eop_end = self.rig.t


# ---- Constants derived from the specification ------------------------------------------------------

def bits_lsb_first(data):
  return [(b >> i) & 1 for b in data for i in range(8)]


def rx_residue(pid, payload):
  """Lane CRC register (R27, width 16, 0x8005, preset ones, fed with every decoded bit from the first sync bit)
  after a good packet and its CRC16. It depends on the PID and on the length, not on the data."""
  return crc_reference(bits_lsb_first([SYNC] + list(data_packet(pid, payload))), 16, 0x8005, 0xFFFF)


RES_SETUP_DATA = rx_residue(PID_DATA0, bytes(8))     # DATA0 with 8 bytes after a SETUP token
RES_STATUS_DATA = rx_residue(PID_DATA1, b"")         # zero-length DATA1 after an OUT token
RES_ACK = crc_reference(bits_lsb_first([SYNC, pid_byte(PID_ACK)]), 16, 0x8005, 0xFFFF)   # host handshake


def x16(pid):
  return SYNC | (pid_byte(pid) << 8)


def units_of(pid, payload):
  """16-bit transmit units of a packet: sync and PID, the payload halfwords, the CRC16. LSB is sent first."""
  c = crc16(payload)
  b = [SYNC, pid_byte(pid)] + list(payload) + [c & 0xFF, c >> 8]
  return [b[i] | (b[i + 1] << 8) for i in range(0, len(b), 2)]


# ---- Engine 1: the device -------------------------------------------------------------------------
# State S in the lane 1 CRC register (the transmit lane never feeds it): [7:0] table address of the packet
# the next IN is answered with, [9:8] o: 0 ignore OUT data, 1 accept it (ACK, then idle), 2 NAK it once;
# [13:10] c: what a host ACK means, 0 nothing, 1 and 2 advance to the next data packet (13 table words on),
# 3 last data packet, 4 status of SET_ADDRESS (apply the address held in ISR), 5 first packet of a 9-byte
# configuration read (continue with t_cfg9b). ISR holds the request {wValue, bRequest, bmRequestType} of the
# last SETUP. T holds the device address. Descriptors are sent in 8-byte packets, first DATA1, then
# alternating. wLength is honoured where hosts use it: 9 for the configuration descriptor; otherwise the
# whole descriptor is sent and the host stops reading when it has wLength bytes.

DJ = 0      # extra clocks between the end of the host EOP and LANE tx (see the timing table)
BLOCK = 13  # table words of a full data packet: six units and the terminator


def S_of(tbl, o=0, c=0):
  return tbl | (o << 8) | (c << 10)


HALF_DELAYS = (31, 3)  # delays after the half unit of t_cfg9b is loaded, placing the EOP after its 8 bits


def dev_build(A, half_delays=HALF_DELAYS):
  """A maps labels to addresses (all 0 on the first pass); returns the Prog."""
  p = Prog()
  assert A["t_nak"] == 0
  S_STALL = S_of(A["t_stall"])
  S_IDLE = 0
  S_SIN = S_of(A["t_zlp"], 0, 4)
  S_D0, S_C0 = S_of(A["t_dev0"], 1, 1), S_of(A["t_cfg0"], 1, 1)
  # wLength 9 (the configuration header read by Linux): the first 8 bytes, then t_cfg9b with byte 8 alone
  S_C9, S_C9B = S_of(A["t_cfg0"], 1, 5), S_of(A["t_cfg9b"], 1, 3)
  S_DOUTB, S_DOUT = S_of(A["t_nak"], 2), S_of(A["t_nak"], 1)
  U_ACK, U_NAK, U_STALL = x16(PID_ACK), x16(PID_NAK), x16(PID_STALL)

  p.label("t_nak")
  p.set("x", U_NAK)
  p.jmp("always", "rfirst")
  p.jmp("always", "eops")
  p.label("main")
  p.pull()
  p.label("disp")
  p.out("x", 16)
  p.label("disp2")
  p.add("x", -x16(PID_IN))
  p.jmp("!x", "h_in")
  p.add("x", x16(PID_IN) - x16(PID_OUT))
  p.jmp("!x", "h_out")
  p.add("x", (x16(PID_OUT) - x16(PID_SETUP)) // 2)
  p.add("x", (x16(PID_OUT) - x16(PID_SETUP)) // 2)
  p.jmp("!x", "h_setup")
  p.add("x", x16(PID_SETUP) - RESET_TAG)
  p.jmp("!x", "h_reset")
  p.add("x", RESET_TAG - RES_ACK)
  p.jmp("!x", "h_ack")
  p.label("junk")
  p.label("sync_drain")
  p.wait(1, "irq", 0)
  p.irq("clear", 0)
  p.set("y", 3)
  p.label("drain")
  p.pull(block=False)
  p.jmp("y--", "drain")
  p.pull(block=False)
  p.jmp("always", "main")

  # IN token: reply with the packet the state names
  p.label("h_in")
  p.out("x", 11)
  p.mov("y", "none", "t")
  p.jmp("x!=y", "junk")
  p.mov("osr", "none", "crc")
  p.out("y", 8)

  # Reply transmission. x = first unit (single unit) or y = table address (several units)
  p.label("repN")
  p.wait(1, "irq", 0)
  p.irq("clear", 0)
  p.mov("osr", "none", "y")
  p.out("pc", 8)
  p.label("rfirst")
  p.mov("lsr", "none", "x")
  p.add("y", 2)
  p.wait(1, "pin", 0, delay=DJ)
  p.lane("tx")
  p.pull(block=False)
  p.label("fetch")
  p.mov("osr", "none", "y")
  p.out("pc", 8)
  p.label("emit")
  p.wait(1, "lane", isa.LANE_FLAGS["lsr_empty"])
  p.mov("lsr", "none", "x")
  p.add("y", 2)
  p.jmp("always", "fetch")
  p.label("eops")
  p.wait(1, "lane", isa.LANE_FLAGS["lsr_empty"])
  p.label("eops2")
  p.lane("state", 2, delay=17)
  p.lane("disable")
  p.lane("state", 0)
  p.jmp("always", "sync_drain")

  # Single-unit reply after the host EOP has been consumed
  p.label("ack_go")
  p.wait(1, "pin", 0, delay=DJ)
  p.lane("tx")
  p.pull(block=False)
  p.jmp("always", "eops")

  # OUT and SETUP tokens: the data packet that follows is taken inline. What the reply will be is decided
  # now, while the host is still sending, and waits in LSR (the unit) and ISR (the next state)
  p.label("h_out")
  p.out("x", 11)
  p.mov("y", "none", "t")
  p.jmp("x!=y", "junk")
  p.mov("osr", "none", "crc")
  p.out("null", 8)
  p.out("x", 2)
  p.jmp("!x", "sync_drain")
  p.add("x", -1)
  p.jmp("!x", "o_ack")
  p.set("x", U_NAK)
  p.mov("lsr", "none", "x")
  p.set("x", S_DOUT)
  p.mov("isr", "none", "x")
  p.jmp("always", "o_go")
  p.label("o_ack")
  p.set("x", U_ACK)
  p.mov("lsr", "none", "x")
  p.set("x", S_IDLE)
  p.mov("isr", "none", "x")
  p.label("o_go")
  p.set("x", x16(PID_DATA1))
  p.jmp("always", "tok_next")
  p.label("h_setup")
  p.out("x", 11)
  p.mov("y", "none", "t")
  p.jmp("x!=y", "junk")
  p.set("x", U_ACK)
  p.mov("lsr", "none", "x")
  p.set("x", x16(PID_DATA0))
  p.label("tok_next")
  p.wait(1, "irq", 0)
  p.irq("clear", 0)
  p.pull(block=False)
  p.pull()
  p.out("y", 16)
  p.jmp("x!=y", "tok_bad")
  p.add("x", -x16(PID_DATA1))
  p.jmp("!x", "o_eop")
  p.jmp("always", "d_setup")
  p.label("tok_bad")
  p.mov("x", "none", "y")
  p.jmp("always", "disp2")

  p.label("o_eop")
  p.wait(1, "irq", 0)
  p.irq("clear", 0)
  p.pull(block=False)
  p.out("x", 16)
  p.set("y", RES_STATUS_DATA)
  p.jmp("x!=y", "main")
  p.mov("crc", "none", "isr")
  p.jmp("always", "ack_go")

  # SETUP data: the request is parsed while the ACK goes out
  p.label("d_setup")
  p.out("x", 16)
  p.in_("x", 16)
  p.wait(1, "irq", 0)
  p.irq("clear", 0)
  p.pull(block=False)
  p.out("x", 16)
  p.in_("x", 16)
  p.pull(block=False)
  p.out("y", 16)
  p.pull(block=False)
  p.out("x", 16)
  p.add("x", -RES_SETUP_DATA)
  p.jmp("x--", "main")
  p.wait(1, "pin", 0, delay=DJ)
  p.lane("tx")
  p.mov("osr", "none", "isr")
  p.out("x", 16)
  p.add("x", -0x0680)
  p.jmp("!x", "p_get")
  p.add("x", 0x0680 - 0x0500)
  p.jmp("!x", "p_set")
  p.add("x", 0x0500 - 0x0900)
  p.jmp("!x", "p_cfg")
  p.label("p_stall")
  p.set("x", S_STALL)
  p.jmp("always", "p_done")
  p.label("p_cfg")
  p.mov("x", "none", "t")
  p.in_("x", 16)
  p.label("p_set")
  p.set("x", S_SIN)
  p.jmp("always", "p_done")
  p.label("p_get")
  p.out("null", 8)
  p.out("x", 8)
  p.add("x", -1)
  p.jmp("!x", "p_dev")
  p.add("x", -1)
  p.jmp("x--", "p_stall")
  p.mov("x", "none", "y")
  p.set("y", S_C0)
  p.add("x", -9)
  p.jmp("x--", "p_got")
  p.set("y", S_C9)
  p.jmp("always", "p_got")
  p.label("p_dev")
  p.set("y", S_D0)
  p.label("p_got")
  p.mov("x", "none", "y")
  p.label("p_done")
  p.mov("crc", "none", "x")
  p.jmp("always", "eops")

  # META equal to the CRC register of sync and ACK PID: a host ACK. It advances the data stage or, after the
  # status stage of SET_ADDRESS, applies the new address
  p.label("h_ack")
  p.wait(1, "irq", 0)
  p.irq("clear", 0)
  p.pull(block=False)
  p.mov("osr", "none", "crc")
  p.out("null", 10)
  p.out("x", 4)
  p.jmp("!x", "main")
  p.add("x", -3)
  p.jmp("!x", "ack_last")
  p.add("x", -1)
  p.jmp("!x", "ack_sin")
  p.add("x", -1)
  p.jmp("!x", "ack_c9")
  p.mov("x", "none", "crc")
  p.add("x", BLOCK + (1 << 10))
  p.mov("crc", "none", "x")
  p.jmp("always", "main")
  p.label("ack_c9")
  p.set("x", S_C9B)
  p.jmp("always", "ack_set")
  p.label("ack_last")
  p.set("x", S_DOUTB)
  p.label("ack_set")
  p.mov("crc", "none", "x")
  p.jmp("always", "main")
  p.label("ack_sin")
  p.mov("osr", "none", "isr")
  p.out("null", 16)
  p.out("x", 7)
  p.mov("t", "none", "x")
  p.lane("clrcrc")
  p.jmp("always", "main")

  p.label("h_reset")
  p.set("t", 0)
  p.lane("clrcrc")
  p.jmp("always", "sync_drain")

  # Reply packets, built ahead of time: one SET and one JMP per 16-bit unit, then the terminator
  def packet(name, pid, payload, then=None):
    u = units_of(pid, payload)
    p.label(name)
    p.set("x", u[0])
    p.jmp("always", "rfirst")
    for w in u[1:]:
      p.set("x", w)
      p.jmp("always", "emit")
    if then is not None:
      p.set("x", then)
      p.mov("crc", "none", "x")
    p.jmp("always", "eops")

  for name, desc in (("dev", DEVICE_DESCRIPTOR), ("cfg", CONFIG_DESCRIPTOR)):
    packet("t_%s0" % name, PID_DATA1, desc[0:8])
    packet("t_%s1" % name, PID_DATA0, desc[8:16])
    packet("t_%s2" % name, PID_DATA1, desc[16:18])
  packet("t_zlp", PID_DATA1, b"")
  p.label("t_stall")
  p.set("x", U_STALL)
  p.jmp("always", "rfirst")
  p.jmp("always", "eops")
  # DATA0 with one byte: 40 bits, so the last 16-bit unit holds only the CRC high byte. After it is loaded,
  # the EOP state is set after its 8 bits (and their stuff bits) have gone out, not when the LSR is empty.
  c = crc16(CONFIG_DESCRIPTOR[8:9])
  b = [SYNC, pid_byte(PID_DATA0), CONFIG_DESCRIPTOR[8], c & 0xFF, c >> 8]
  p.label("t_cfg9b")
  p.set("x", b[0] | (b[1] << 8))
  p.jmp("always", "rfirst")
  p.set("x", b[2] | (b[3] << 8))
  p.jmp("always", "emit")
  p.set("x", b[4] | 0xFF00)      # the unsent byte is 1s: a step after the EOP that shifts one keeps J
  p.jmp("always", "emit")
  p.set("x", 0, delay=half_delays[0])
  p.jmp("always", "eops2", delay=half_delays[1])
  return p


TABLES = ("t_nak", "t_stall", "t_zlp", "t_cfg9b", "t_dev0", "t_dev1", "t_dev2", "t_cfg0",
          "t_cfg1", "t_cfg2")


def build_dev(half_delays=HALF_DELAYS):
  first = dev_build({k: 0 for k in TABLES}, half_delays)
  second = dev_build(first.labels, half_delays)
  assert second.labels == first.labels
  assert second.labels["t_dev1"] - second.labels["t_dev0"] == BLOCK
  assert second.labels["t_dev2"] - second.labels["t_dev1"] == BLOCK
  assert second.labels["t_cfg1"] - second.labels["t_cfg0"] == BLOCK
  assert second.labels["t_cfg2"] - second.labels["t_cfg1"] == BLOCK
  assert max(second.labels.values()) < 256 and len(second.words()) <= 256, len(second.words())
  return second


def build_rx():
  return rx_build()


# ---- Scenarios ------------------------------------------------------------------------------------

async def configure(rig, gap=40, dev=None, ppm=0):
  """Set up both engines, lanes, and pads. dev replaces the device firmware (a test drain for engine 1); the
  host bit period is 5 clocks scaled by 1 + ppm / 1e6 (negative: a fast host)."""
  host = Host(rig, gap)
  host.ppm = ppm
  for e in (0, 1):
    await rig.insel(e, 0, 5)
    await rig.insel(e, 1, 6)
  await rig.owner(7, 1, 0)
  await rig.owner(8, 1, 1)
  await lane_setup(rig, 0, rx_table(), FS_OUTMAP, p=P, s=2, sync=(SYNC_HARD, EDGE_EITHER, 1),
                   sel1=lct.SEL_HIT, sel2=lct.SEL_PIN_B, k=6, lsr_t=32, lsb_first=True, crc=(0x8005, 16))
  await lane_setup(rig, 1, tx_table(), FS_OUTMAP, p=P, sel1=lct.SEL_HIT, k=6, lsr_t=16, lsb_first=True,
                   crc=(0, 32))
  await rig.engine_cfg(0, 1)
  await rig.engine_cfg(1, 1)
  await rig.load(0, build_rx().words())
  dev = dev or build_dev()
  await rig.load(1, dev.words())
  await rig.write(0x4004 + 0x100, [dev.labels["main"]])
  await rig.start(0)
  await rig.start(1)
  return host


PID_NAMES = {PID_SETUP: "SETUP", PID_IN: "IN", PID_OUT: "OUT", PID_SOF: "SOF", PID_DATA0: "DATA0",
             PID_DATA1: "DATA1", PID_ACK: "ACK", PID_NAK: "NAK", PID_STALL: "STALL"}


def describe(direction, pkt):
  name = PID_NAMES.get(pkt[0], "PID %02x" % pkt[0])
  if pkt[0] in (PID_SETUP, PID_IN, PID_OUT, PID_SOF):
    v = pkt[1] | (pkt[2] << 8)
    return "%s> %s addr=%d ep=%d crc5=%s" % (direction, name, v & 0x7F, (v >> 7) & 0xF,
                                              "ok" if crc5(v & 0x7FF) == v >> 11 else "BAD")
  if pkt[0] in (PID_DATA0, PID_DATA1):
    body = pkt[1:-2]
    ok = crc16(body) == pkt[-2] | (pkt[-1] << 8)
    return "%s> %s %s crc16=%s" % (direction, name, body.hex(" ") or "(zero length)", "ok" if ok else "BAD")
  return "%s> %s" % (direction, name)


ACK_PKT, NAK_PKT, STALL_PKT = (bytes([pid_byte(x)]) for x in (PID_ACK, PID_NAK, PID_STALL))


class Enumeration:
  """Control transfers as a USB 2.0 host performs them (5.5, 8.5.3): SETUP and DATA0 with the request, a
  data stage of IN tokens that start with DATA1 and toggle, and a status stage in the other direction."""

  def __init__(self, host):
    self.h = host
    self.transcript = []

  async def tx(self, pkt):
    self.transcript.append(describe("H", pkt))
    await self.h.idle(self.h.gap_clocks)
    await self.h.tx(pkt)

  async def rx(self):
    pkt, gap = await self.h.receive()
    if pkt is None:
      self.transcript.append("D> (no response in %d bit times)" % Host.TIMEOUT_BITS)
    else:
      lo, hi = Host.WINDOW
      assert lo <= gap <= hi, "device turnaround %d clocks outside %s" % (gap, Host.WINDOW)
      self.transcript.append(describe("D", pkt) + "  [turnaround %d clocks]" % gap)
    return pkt

  async def setup_stage(self, addr, request, corrupt=False):
    await self.tx(token(PID_SETUP, addr, 0))
    data = data_packet(PID_DATA0, request)
    if corrupt:
      data = bytes([data[0], data[1] ^ 0x10]) + data[2:]
    await self.tx(data)
    return await self.rx()

  async def control_read(self, addr, request, max_len, drop_acks=(), drop_status_ack=False):
    """drop_acks: indices of data packets whose ACK the host withholds, as if the packet arrived corrupted
    (8.6.4); the host then repeats the IN and the device must resend the same packet with the same toggle."""
    ack = await self.setup_stage(addr, request)
    assert ack == ACK_PKT, ack
    got, toggle, naks, n, last = b"", PID_DATA1, 0, 0, None
    while len(got) < max_len:
      await self.tx(token(PID_IN, addr, 0))
      pkt = await self.rx()
      if pkt == NAK_PKT:
        naks += 1
        assert naks < 4
        continue
      assert pkt[0] == toggle, "data toggle %02x" % pkt[0]
      assert len(pkt) - 3 <= max_len - len(got), "babble: %d data bytes, %d wanted" % (len(pkt) - 3, max_len - len(got))
      if last is not None:
        assert pkt == last, "retry sent %s, first try %s" % (pkt.hex(), last.hex())
      elif n in drop_acks:
        self.transcript.append("H  (ACK withheld)")
        last = pkt
        await self.h.idle(Host.TIMEOUT_BITS * P)
        continue
      last, n = None, n + 1
      await self.tx(bytes([pid_byte(PID_ACK)]))
      got += pkt[1:-2]
      toggle = PID_DATA0 if toggle == PID_DATA1 else PID_DATA1
      if len(pkt) - 3 < 8:
        break
    got = got[:max_len]
    naks = 0
    while True:
      await self.tx(token(PID_OUT, addr, 0))
      await self.tx(data_packet(PID_DATA1, b""))
      ack = await self.rx()
      if ack == NAK_PKT:
        naks += 1
        assert naks < 4
        continue
      break
    assert ack == ACK_PKT, ack
    return got

  async def control_write(self, addr, request, drop_ack=False):
    """A request without data stage (SET_ADDRESS, SET_CONFIGURATION): status stage is an IN. drop_ack
    withholds the ACK of the status packet; the device must keep its old address until the status stage
    completes (9.4.6) and answer the repeated IN."""
    ack = await self.setup_stage(addr, request)
    assert ack == ACK_PKT, ack
    while True:
      await self.tx(token(PID_IN, addr, 0))
      pkt = await self.rx()
      if pkt == NAK_PKT:
        continue
      assert pkt == data_packet(PID_DATA1, b""), pkt
      if drop_ack:
        self.transcript.append("H  (ACK withheld)")
        await self.h.idle(Host.TIMEOUT_BITS * P)
        drop_ack = False
        continue
      break
    await self.tx(ACK_PKT)


def get_descriptor(kind, index, length):
  return bytes([0x80, 0x06, index, kind, 0x00, 0x00, length & 0xFF, length >> 8])


def set_address(addr):
  return bytes([0x00, 0x05, addr, 0, 0, 0, 0, 0])


def set_configuration(value):
  return bytes([0x00, 0x09, value, 0, 0, 0, 0, 0])


async def finish(rig, host, e, **extra):
  assert await rig.err() == 0
  r = {"transcript": e.transcript, "gaps": list(host.gaps)}
  r.update(extra)
  return r


async def scn_enumerate(rig, new_addr=7, gap=40, ppm=0):
  host = await configure(rig, gap, ppm=ppm)
  await host.idle(100)
  e = Enumeration(host)
  d64 = await e.control_read(0, get_descriptor(1, 0, 64), 64)     # Linux's first read
  d8 = await e.control_read(0, get_descriptor(1, 0, 8), 8)
  await e.control_write(0, set_address(new_addr))
  await host.idle(200)
  d18 = await e.control_read(new_addr, get_descriptor(1, 0, 18), 18)
  c9 = await e.control_read(new_addr, get_descriptor(2, 0, 9), 9)
  c18 = await e.control_read(new_addr, get_descriptor(2, 0, 255), 255)
  await e.control_write(new_addr, set_configuration(1))    # the value 1 must not become the address
  d18 = await e.control_read(new_addr, get_descriptor(1, 0, 18), 18)
  assert d64 == d18 == DEVICE_DESCRIPTOR and d8 == DEVICE_DESCRIPTOR[:8]
  assert c9 == CONFIG_DESCRIPTOR[:9] and c18 == CONFIG_DESCRIPTOR
  return await finish(rig, host, e, device=d18, config=c18)


async def scn_retry(rig, new_addr=7):
  """Lost handshakes (8.6.4): the host withholds the ACK of the first, a middle, and the last data packet of
  descriptor reads and of the status packet of SET_ADDRESS; each time it repeats the IN and expects the
  same packet again."""
  host = await configure(rig)
  await host.idle(100)
  e = Enumeration(host)
  d8 = await e.control_read(0, get_descriptor(1, 0, 8), 8, drop_acks=(0,))
  await e.control_write(0, set_address(new_addr), drop_ack=True)
  await host.idle(200)
  d18 = await e.control_read(new_addr, get_descriptor(1, 0, 18), 18, drop_acks=(1, 2))
  c18 = await e.control_read(new_addr, get_descriptor(2, 0, 18), 18, drop_acks=(0,))
  c9 = await e.control_read(new_addr, get_descriptor(2, 0, 9), 9, drop_acks=(0, 1))
  assert d8 == DEVICE_DESCRIPTOR[:8] and d18 == DEVICE_DESCRIPTOR and c18 == CONFIG_DESCRIPTOR
  assert c9 == CONFIG_DESCRIPTOR[:9]
  return await finish(rig, host, e)


async def scn_negative(rig):
  """Packets the device must not answer: SETUP data with a bad CRC16, tokens and SETUP for another address or
  endpoint, SOF, a token with a bad CRC5 is not checked (limit). Then a request it does not support (STALL),
  and a good enumeration step to show it recovered."""
  host = await configure(rig)
  await host.idle(100)
  e = Enumeration(host)
  assert await e.setup_stage(0, get_descriptor(1, 0, 8), corrupt=True) is None
  await e.tx(token(PID_IN, 0, 0))
  assert await e.rx() == NAK_PKT       # no SETUP was accepted: the idle device NAKs
  assert await e.setup_stage(5, get_descriptor(1, 0, 8)) is None
  await e.tx(token(PID_IN, 5, 0))
  assert await e.rx() is None
  await e.tx(token(PID_IN, 0, 1))
  assert await e.rx() is None
  await e.tx(token(PID_SOF, 0x55, 0x3))
  assert await e.rx() is None
  await e.tx(token(PID_SOF, 0, 0))
  assert await e.rx() is None
  assert await e.setup_stage(0, bytes([0x80, 0x00, 0, 0, 0, 0, 2, 0])) == ACK_PKT
  await e.tx(token(PID_IN, 0, 0))
  assert await e.rx() == STALL_PKT
  d8 = await e.control_read(0, get_descriptor(1, 0, 8), 8)
  assert d8 == DEVICE_DESCRIPTOR[:8]
  return await finish(rig, host, e)


async def scn_busy(rig):
  """The device NAKs the first status OUT after the last data packet (not ready); a host that asks again gets
  the ACK. A status OUT in the middle of the data stage (the host stops reading early) is accepted at once."""
  host = await configure(rig)
  await host.idle(100)
  e = Enumeration(host)
  assert await e.setup_stage(0, get_descriptor(1, 0, 18)) == ACK_PKT
  got, toggle = b"", PID_DATA1
  for _ in range(3):
    await e.tx(token(PID_IN, 0, 0))
    pkt = await e.rx()
    assert pkt[0] == toggle
    got += pkt[1:-2]
    await e.tx(ACK_PKT)
    toggle = PID_DATA0 if toggle == PID_DATA1 else PID_DATA1
  assert got == DEVICE_DESCRIPTOR
  for expect in (NAK_PKT, ACK_PKT):
    await e.tx(token(PID_OUT, 0, 0))
    await e.tx(data_packet(PID_DATA1, b""))
    assert await e.rx() == expect       # OUT while the device is not ready, then again
  assert await e.setup_stage(0, get_descriptor(1, 0, 8)) == ACK_PKT
  await e.tx(token(PID_IN, 0, 0))
  assert (await e.rx())[1:-2] == DEVICE_DESCRIPTOR[:8]
  await e.tx(ACK_PKT)
  await e.tx(token(PID_OUT, 0, 0))
  await e.tx(data_packet(PID_DATA1, b""))
  assert await e.rx() == ACK_PKT       # early status stage
  return await finish(rig, host, e)


async def scn_bus_reset(rig, reset_clocks=3000):
  """Bus reset (7.1.7.5, 9.1.1.3): the host resets the attached device, enumerates it to address 9, starts a
  descriptor read, and resets it again in the middle of the data stage. The device must answer only at
  address 0 afterwards and enumerate again from the start. Shorter than the 10 ms of 7.1.7.5, to keep the
  simulation short; the device recognises SE0 of 150 clocks (2.5 us)."""
  host = await configure(rig)
  await host.idle(100)
  e = Enumeration(host)
  e.transcript.append("H  bus reset %d clocks" % reset_clocks)
  await host.bus_reset(reset_clocks)
  await host.idle(100)
  await e.control_read(0, get_descriptor(1, 0, 8), 8)
  await e.control_write(0, set_address(9))
  await host.idle(200)
  assert await e.setup_stage(9, get_descriptor(1, 0, 18)) == ACK_PKT
  pkt = NAK_PKT
  while pkt == NAK_PKT:
    await e.tx(token(PID_IN, 9, 0))
    pkt = await e.rx()
  assert pkt[0] == PID_DATA1, pkt
  await e.tx(ACK_PKT)
  e.transcript.append("H  bus reset %d clocks" % reset_clocks)
  await host.bus_reset(reset_clocks)
  await host.idle(100)
  await e.tx(token(PID_IN, 9, 0))
  assert await e.rx() is None
  await e.tx(token(PID_IN, 0, 0))
  assert await e.rx() == NAK_PKT
  d8 = await e.control_read(0, get_descriptor(1, 0, 8), 8)
  await e.control_write(0, set_address(9))
  await host.idle(200)
  d18 = await e.control_read(9, get_descriptor(1, 0, 18), 18)
  assert d8 == DEVICE_DESCRIPTOR[:8] and d18 == DEVICE_DESCRIPTOR
  return await finish(rig, host, e)


async def scn_stuffing(rig):
  """Addresses 63 and 127 put six 1s in a row into SET_ADDRESS (address byte) and token fields: the receiver
  drops the stuff bit, and the host checks that the device stuffs its own packets (the descriptors do)."""
  host = await configure(rig)
  await host.idle(100)
  e = Enumeration(host)
  addr = 0
  for new in (63, 127):
    await e.control_write(addr, set_address(new))
    await host.idle(200)
    addr = new
    d = await e.control_read(addr, get_descriptor(1, 0, 18), 18)
    assert d == DEVICE_DESCRIPTOR
  return await finish(rig, host, e)


async def scn_gaps(rig):
  """Host inter-packet gaps from the 2 bit times of 7.1.18.1 upward and every phase of the host bit clock
  against the engine loops: SETUP, DATA0 and the rest of a descriptor read for each gap."""
  host = await configure(rig)
  await host.idle(100)
  e = Enumeration(host)
  for gap in range(2 * P, 2 * P + 2 * P + 1):
    host.gap_clocks = gap
    d = await e.control_read(0, get_descriptor(1, 0, 18), 18)
    assert d == DEVICE_DESCRIPTOR
  return await finish(rig, host, e)


async def scn_random(rig, seed=1, n=40):
  """Random 8-byte SETUP data (heavy and light bit stuffing, every bit phase of the host clock against the
  engine loops): the device must ACK each one, which needs every decoded bit counted and the CRC16 correct."""
  import random
  rnd = random.Random(seed)
  host = await configure(rig)
  await host.idle(100)
  e = Enumeration(host)
  host.gap_clocks = 2 * P
  for i in range(n):
    kind = i % 4
    payload = bytes(rnd.choice((0xFF, 0x00, 0x7F, 0xFE, rnd.randrange(256))) if kind else rnd.randrange(256)
                    for _ in range(8))
    host.gap_clocks = 2 * P + rnd.randrange(12)
    await host.idle(rnd.randrange(60))
    assert await e.setup_stage(0, payload) == ACK_PKT, payload.hex()
  assert await rig.err() == 0
  return {"transcript": e.transcript[-8:], "gaps": sorted(set(host.gaps)), "seed": seed}


async def scn_long(rig):
  """Packets that do not fit the frame (a 16-byte SETUP data, a 64-byte OUT data) are not answered and do not
  upset the following transfers; the words that do not fit are dropped, which sets tx_overflow."""
  host = await configure(rig)
  await host.idle(100)
  e = Enumeration(host)
  await e.tx(token(PID_SETUP, 0, 0))
  await e.tx(data_packet(PID_DATA0, bytes(range(16))))
  assert await e.rx() is None
  await e.tx(token(PID_SETUP, 0, 0))
  await e.tx(data_packet(PID_DATA0, bytes([0xFF]) * 64))
  assert await e.rx() is None
  err = await rig.err()
  await e.tx(token(PID_OUT, 0, 0))
  await e.tx(data_packet(PID_DATA1, bytes(64)))
  assert await e.rx() is None
  d = await e.control_read(0, get_descriptor(1, 0, 18), 18)
  assert d == DEVICE_DESCRIPTOR
  return {"transcript": e.transcript, "gaps": list(host.gaps), "err": err}


async def scn_bad_status(rig):
  """A status OUT whose data CRC16 is wrong is not acknowledged and does not end the transfer; the repeat is."""
  host = await configure(rig)
  await host.idle(100)
  e = Enumeration(host)
  assert await e.setup_stage(0, get_descriptor(1, 0, 8)) == ACK_PKT
  await e.tx(token(PID_IN, 0, 0))
  assert (await e.rx())[0] == PID_DATA1
  await e.tx(ACK_PKT)
  bad = bytearray(data_packet(PID_DATA1, b""))
  bad[1] ^= 0x01
  await e.tx(token(PID_OUT, 0, 0))
  await e.tx(bytes(bad))
  assert await e.rx() is None
  await e.tx(token(PID_OUT, 0, 0))
  await e.tx(data_packet(PID_DATA1, b""))
  assert await e.rx() == ACK_PKT
  return await finish(rig, host, e)


def fastest_reply_prog():
  """Engine 1 with nothing to decide: wait for SE0 and then J on D+, enable the transmitter, send an ACK. The
  reply time of this program is the shortest the hardware allows (synchronizers, engine, lane, pad flop)."""
  p = Prog()
  p.label("main")
  p.set("x", x16(PID_ACK))
  p.mov("lsr", "none", "x")
  p.wait(0, "pin", 0)
  p.wait(1, "pin", 0)
  p.lane("tx")
  p.wait(1, "lane", isa.LANE_FLAGS["lsr_empty"])
  p.lane("state", 2, delay=17)
  p.lane("disable")
  p.jmp("always", "main")
  return p


async def scn_fastest_reply(rig):
  """Turnaround of the fastest possible reply, from J at the pads to the first K driven (7.1.18.1: not below 2 bit
  times). Checks the cycle count the timing table in the firmware notes is built from."""
  host = await configure(rig, dev=fastest_reply_prog())
  await host.idle(100)
  await host.bus_reset(2 * P)      # SE0 for two bit times then J: an EOP
  pkt, gap = await host.receive()
  assert pkt == ACK_PKT, pkt
  return {"gap": gap, "gaps": [gap], "transcript": []}
