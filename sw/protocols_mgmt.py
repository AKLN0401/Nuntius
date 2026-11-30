"""Management protocols as firmware: MDIO (IEEE 802.3 clause 22 station management master) and
Modbus RTU master over a UART.

Same structure as protocols.py: firmware, external device models, scenarios. Each scenario is
`async def name(rig)` and returns a dict of observables; the RTL test requires the same dict from the
ISS. Each device model is written from the cited standard, not from the firmware. Observables never
contain absolute times, because host access takes different numbers of clocks on the ISS and on the RTL.
"""

import lct
from protocols import Prog, lane_setup
from protocols_bitbang import collect, feed
from protocols_serial import EdgeLog, Proc, uniq, us

# ---- MDIO ----------------------------------------------------------------------------------------
# Source: IEEE 802.3-2018 clause 22.2.4 (management frame) and 22.3.4 (MDC/MDIO timing). A frame is a
# preamble of 32 ones, ST 01, OP (10 read, 01 write), PHYAD (5 bits) and REGAD (5 bits) MSB first, a
# 2-bit turnaround (read: the station releases MDIO and the PHY drives 0 in the second bit; write: the
# station sends 10) and 16 data bits MSB first. MDC is at most 2.5 MHz (400 ns period, 160 ns minimum
# high and low); MDIO is sampled on the rising edge of MDC and the PHY changes it within 300 ns after a
# rising edge. Registers (22.2.4): 0 control, 1 status, 2 and 3 PHY identifier, 16 to 31 vendor specific.

MDC_MIN_PERIOD = 24  # clocks: 400 ns at 60 MHz
MDC_MIN_PHASE = 10  # clocks: 160 ns is 9.6 clocks
MDIO_PHY = 5
SHIFTCFG_MDIO = (1 << 5) | (1 << 13)  # OSR and ISR shift left
PHY_DEFAULTS = {0: 0x1140, 1: 0x782D, 2: 0x001C, 3: 0xC816}
PHY_VENDOR_REG = 16
PHY_SELF_CLEARING = 0x8200  # control bit 15 (reset) and bit 9 (restart auto-negotiation)


def mdio_prog():
  """Commands from the TX FIFO. A header word has n - 1 in bits 31:27, 1 in bit 26 for a read and 1 in
  bit 25 to release MDIO after a write. A write is followed by a data word (n bits, left aligned,
  MSB first) and a read pushes the n sampled bits. Logical outputs: 0 MDIO, 1 MDC; pindirs bit 0 is the
  MDIO output enable; logical input 0 is MDIO. MDC is 24 clocks per bit at DIV 1."""
  p = Prog()
  p.set("pins", 0)
  p.set("pindirs", 0)
  p.label("cmd").pull()
  p.out("x", 5)
  p.out("y", 1)
  p.jmp("!y", "wcmd")
  p.set("pindirs", 0)
  p.set("y", 0)
  p.mov("isr", "none", "y")
  p.label("rbit").set("pins", 0, delay=10)
  p.in_("pins", 1)
  p.set("pins", 2, delay=10)
  p.jmp("x--", "rbit")
  p.set("pins", 0, delay=12)
  p.push()
  p.jmp("always", "cmd")
  p.label("wcmd").out("y", 1)
  p.mov("t", "none", "y")
  p.pull()
  p.set("pins", 1)
  p.set("pindirs", 1)
  p.label("wbit").out("y", 1)
  p.mov("pins", "none", "y", delay=7)
  p.add("y", 2)
  p.mov("pins", "none", "y", delay=10)
  p.add("y", -2)
  p.mov("pins", "none", "y")
  p.jmp("x--", "wbit")
  p.mov("y", "none", "t")
  p.jmp("!y", "cmd")
  p.set("pindirs", 0)
  p.jmp("always", "cmd")
  return p.words()


def mdio_hdr(n, read=False, release=False):
  return ((n - 1) << 27) | (int(read) << 26) | (int(release) << 25)


def mdio_frame_bits(op, phy, reg, data=0):
  """Bits after the preamble as the standard lays them out; None marks a bit the station releases."""
  bits = [0, 1]
  bits += [1, 0] if op == "R" else [0, 1]
  bits += [(phy >> i) & 1 for i in range(4, -1, -1)]
  bits += [(reg >> i) & 1 for i in range(4, -1, -1)]
  bits += [None, 0] if op == "R" else [1, 0]
  bits += [(data >> i) & 1 for i in range(15, -1, -1)]
  return bits


def mdio_words(op):
  """FIFO words for one operation: ("R", phy, reg) or ("W", phy, reg, value)."""
  kind, phy, reg = op[:3]
  ones = [mdio_hdr(32), 0xFFFFFFFF]
  head = (0b01 << 12) | ((0b10 if kind == "R" else 0b01) << 10) | (phy << 5) | reg
  if kind == "R":
    return ones + [mdio_hdr(14, release=True), head << 18, mdio_hdr(18, read=True)]
  return ones + [mdio_hdr(32, release=True), (head << 18) | (0b10 << 16) | op[3]]


class MdioPhy:
  """PHY at address addr on uio[0] (MDIO) with MDC on pad 0. It answers a frame only after 32 ones. MDIO
  is pulled up when nobody drives it; the PHY changes MDIO delay clocks after a rising edge of MDC."""

  def __init__(self, rig, addr, delay=16):
    self.addr, self.delay = addr, delay
    self.regs = dict(PHY_DEFAULTS)
    self.regs[PHY_VENDOR_REG] = 0
    self.prev_mdc = 0
    self.prev_host = None
    self.ones = 0
    self.state = "idle"
    self.bits = []
    self.k = 0
    self.reg = 0
    self.sched = []
    self.drive = None
    self.driven = []
    self.log = []
    self.frames = 0
    self.contention = 0
    self.changes_while_high = 0
    self.errors = []
    self.last_rise = self.last_fall = None
    self.min_period = self.min_high = self.min_low = 1 << 30
    rig.drive_uio(0, 1)
    rig.devices.append(self)

  def step(self, rig):
    t = rig.t
    while self.sched and self.sched[0][0] <= t:
      self.drive = self.sched.pop(0)[1]
    mdc = rig.pad_out(0)
    host = (rig.uio_out & 1) if rig.uio_oe & 1 else None
    if host is not None and self.drive is not None:
      self.contention += 1
    line = host if host is not None else (1 if self.drive is None else self.drive)
    rig.drive_uio(0, line)
    if mdc and self.prev_mdc and host is not None and self.prev_host is not None and host != self.prev_host:
      self.changes_while_high += 1
    if mdc and not self.prev_mdc:
      if self.last_rise is not None and t - self.last_rise < 100:
        self.min_period = min(self.min_period, t - self.last_rise)
      if self.last_fall is not None and t - self.last_fall < 100:
        self.min_low = min(self.min_low, t - self.last_fall)
      self.last_rise = t
      self.rising(line, t)
    if self.prev_mdc and not mdc:
      if self.last_rise is not None and t - self.last_rise < 100:
        self.min_high = min(self.min_high, t - self.last_rise)
      self.last_fall = t
    self.prev_mdc, self.prev_host = mdc, host

  def rising(self, bit, t):
    if self.state == "idle":
      if bit:
        self.ones += 1
      elif self.ones >= 32:
        self.state, self.bits = "head", [0]
      else:
        self.ones = 0
    elif self.state == "head":
      self.bits.append(bit)
      if len(self.bits) == 14:
        self.head(self.bits)
    elif self.state == "skip":
      self.k += 1
      if self.k == 18:
        self.finish()
    elif self.state == "read":
      self.k += 1
      if self.k == 1:
        self.sched.append((t + self.delay, 0))
      elif self.k <= 17:
        self.sched.append((t + self.delay, (self.value >> (17 - self.k)) & 1))
      else:
        self.sched.append((t + self.delay, None))
        self.finish()
    elif self.state == "write":
      self.k += 1
      self.bits.append(bit)
      if self.k == 18:
        if self.bits[:2] != [1, 0]:
          self.errors.append("write turnaround %r" % (self.bits[:2],))
        value = sum(b << (15 - i) for i, b in enumerate(self.bits[2:]))
        self.write(self.reg, value)
        self.finish()

  def head(self, bits):
    st, op = bits[0:2], bits[2:4]
    phy = sum(b << (4 - i) for i, b in enumerate(bits[4:9]))
    self.reg = sum(b << (4 - i) for i, b in enumerate(bits[9:14]))
    self.k = 0
    if st != [0, 1] or op not in ([1, 0], [0, 1]):
      self.finish()
    elif phy != self.addr:
      self.state = "skip"
    elif op == [1, 0]:
      self.value = self.regs.get(self.reg, 0)
      self.driven.append(self.value)
      self.log.append(("read", self.reg))
      self.state = "read"
    else:
      self.bits = []
      self.state = "write"

  def write(self, reg, value):
    self.log.append(("write", reg, value))
    if reg == 0:
      if value & 0x8000:
        self.regs = dict(PHY_DEFAULTS)
        self.regs[PHY_VENDOR_REG] = 0
      else:
        self.regs[0] = value & ~PHY_SELF_CLEARING
    elif reg == PHY_VENDOR_REG:
      self.regs[reg] = value

  def finish(self):
    self.state, self.ones, self.frames = "idle", 0, self.frames + 1


MDIO_READ_ID = [("R", MDIO_PHY, 2), ("R", MDIO_PHY, 3), ("R", MDIO_PHY, 0), ("R", MDIO_PHY, 1)]
MDIO_WRITE_READBACK = [("W", MDIO_PHY, PHY_VENDOR_REG, 0xA55A), ("R", MDIO_PHY, PHY_VENDOR_REG),
                       ("W", MDIO_PHY, 0, 0x0140), ("R", MDIO_PHY, 0),
                       ("W", MDIO_PHY, 0, 0x8000), ("R", MDIO_PHY, 0),
                       ("W", MDIO_PHY, 2, 0x1234), ("R", MDIO_PHY, 2)]
MDIO_ABSENT = [("R", MDIO_PHY + 4, 2), ("R", MDIO_PHY, 2), ("W", MDIO_PHY + 4, PHY_VENDOR_REG, 0x1111),
               ("R", MDIO_PHY, PHY_VENDOR_REG)]


async def scn_mdio(rig, ops=MDIO_READ_ID, div=1, delay=16):
  """The chip as station management master. A read result is (PHY present, data): the PHY drives 0 in
  the second turnaround bit, and a bus that floats high gives (False, 0xFFFF). A frame to an address
  with no PHY must not change any register."""
  phy = MdioPhy(rig, MDIO_PHY, delay)
  await rig.owner(0, 0, 1)
  await rig.owner(7, 0, 0)
  await rig.insel(0, 0, 5)
  await rig.engine_cfg(0, div, SHIFTCFG_MDIO)
  await rig.load(0, mdio_prog())
  words = []
  for op in ops:
    words += mdio_words(op)
  nreads = sum(op[0] == "R" for op in ops)
  await rig.start(0)
  got = []
  await feed(rig, words, got)
  await collect(rig, got, nreads, 200 * 24 * div * len(ops) * 4)
  await rig.run_until(lambda: phy.frames == len(ops), 200 * 24 * div * 4)
  results = [((w >> 16) & 1 == 0, w & 0xFFFF) for w in got]
  driven = iter(phy.driven)
  for op, (present, data) in zip([o for o in ops if o[0] == "R"], results):
    if op[1] == MDIO_PHY:
      assert present and data == next(driven), (op, present, hex(data))
    else:
      assert not present and data == 0xFFFF, (op, present, hex(data))
  assert all((w >> 17) & 1 for w in got), "first turnaround bit is released"
  assert phy.contention == 0 and phy.changes_while_high == 0 and not phy.errors, (phy.contention, phy.errors)
  assert phy.min_period >= MDC_MIN_PERIOD and phy.min_high >= MDC_MIN_PHASE and phy.min_low >= MDC_MIN_PHASE, \
      (phy.min_period, phy.min_high, phy.min_low)
  assert await rig.err() == 0
  return {"reads": results, "log": phy.log, "regs": phy.regs}


# ---- Modbus RTU master -----------------------------------------------------------------------------
# Sources: Modbus over Serial Line Specification and Implementation Guide V1.02 (2006), sections 2.5
# (RTU frame: address, PDU, CRC-16 sent low byte first), 2.5.1.1 (8E1 default, 8N2 without parity;
# 11 bits per character), 2.5.1.1 (a character gap over 1.5 characters makes the frame incomplete, a
# silence of 3.5 characters ends a frame; above 19200 baud the fixed times 750 us and 1.75 ms apply)
# and Appendix B (CRC: initial 0xFFFF, polynomial 0xA001 reflected). Modbus Application Protocol V1.1b3
# section 6.3 (Read Holding Registers 0x03: request function, start address, quantity 1 to 125; response
# function, byte count, register values high byte first; exceptions are function + 0x80 with code 01
# illegal function, 02 illegal data address, 03 illegal data value).

MB_UNIT = 1
MB_REGS = [0x022B, 0x0000, 0x0064, 0xFFFF, 0x1234, 0xABCD, 0x0001, 0x8000,
           0x7FFF, 0x00FF, 0x5A5A, 0xA5A5, 0x0F0F, 0xF0F0, 0x3C3C, 0xC3C3]
MB_BITS = 11
MB_RX_OVERHEAD = 12  # ticks from the stop-bit sample to the first WAIT tick
MB_RX_TO_END = 15  # ticks from the stop-bit sample's first timeout to the second WAIT


def modbus_crc16(data):
  crc = 0xFFFF
  for byte in data:
    crc ^= byte
    for _ in range(8):
      crc = (crc >> 1) ^ 0xA001 if crc & 1 else crc >> 1
  return crc


def modbus_frame(data):
  crc = modbus_crc16(data)
  return bytes(data) + bytes([crc & 0xFF, crc >> 8])


def modbus_read_request(start, qty, unit=MB_UNIT):
  return bytes([unit, 0x03, start >> 8, start & 0xFF, qty >> 8, qty & 0xFF])


def modbus_serve(pdu, regs):
  """Response PDU of a server holding registers 0 to len(regs) - 1 (section 6.3)."""
  fc = pdu[0]
  if fc != 0x03:
    return bytes([fc | 0x80, 0x01])
  start, qty = (pdu[1] << 8) | pdu[2], (pdu[3] << 8) | pdu[4]
  if not 1 <= qty <= 0x7D:
    return bytes([0x83, 0x03])
  if start + qty > len(regs):
    return bytes([0x83, 0x02])
  out = bytes([0x03, 2 * qty])
  for r in regs[start:start + qty]:
    out += bytes([r >> 8, r & 0xFF])
  return out


def mb_times(bit, fixed):
  """(t1.5, t3.5) in clocks. fixed applies above 19200 baud."""
  if fixed:
    return us(750), us(1750)
  return int(16.5 * bit), int(38.5 * bit)


def mb_tx_char(p, parity, b):
  """One character from OSR bits 7:0, LSB first, b ticks per bit; even parity or a second stop bit."""
  if not parity:
    lp = uniq("tx")
    p.set("pins", 0, delay=b - 2)
    p.set("x", 7)
    p.label(lp).out("pins", 1, delay=b - 2)
    p.jmp("x--", lp)
    p.set("pins", 1, delay=b - 1)
    p.set("pins", 1, delay=b - 1)
    return
  e, ec, o, oc, par0, par1, stop = (uniq(n) for n in ("e", "ec", "o", "oc", "p0", "p1", "st"))
  p.set("pins", 0, delay=b - 3)
  p.set("x", 7)
  p.label(e).out("y", 1)
  p.mov("pins", "none", "y", delay=b - 4)
  p.jmp("!y", ec)
  p.jmp("x--", o)
  p.jmp("always", par1)
  p.label(ec).jmp("x--", e)
  p.jmp("always", par0)
  p.label(o).out("y", 1)
  p.mov("pins", "none", "y", delay=b - 4)
  p.jmp("!y", oc)
  p.jmp("x--", e)
  p.jmp("always", par0)
  p.label(oc).jmp("x--", o)
  p.jmp("always", par1)
  p.label(par1).set("pins", 1, delay=b - 2)
  p.jmp("always", stop)
  p.label(par0).set("pins", 0, delay=b - 1)
  p.label(stop).set("pins", 1, delay=b - 1)


def mb_crc_init(p):
  p.set("y", 0)
  p.mov("y", "invert", "y")
  p.mov("crc", "none", "y")


def mb_first_sample(b):
  """Ticks from the start-bit edge to the first data sample, at 1.33 bit times. Sampling early leaves the
  rest of the stop bit for the character's bookkeeping, so the next start edge is never missed."""
  return (4 * b) // 3


def mb_rx_char(p, parity, b):
  """One character, sampled mid-bit. T carries the character's flags: bit 0 parity error, bit 1 stop bit
  not 1, bit 2 gap over 1.5 characters (set by the caller). Pushes flags << 24 | byte << 16 and feeds the
  byte to the CRC unit. Falls through after the push."""
  stopok = uniq("ok")
  d0 = mb_first_sample(b) - 4
  if parity:
    e, e1, o, o1, odd, even = (uniq(n) for n in ("e", "e1", "o", "o1", "odd", "even"))
    p.set("x", 8, delay=d0)
    p.label(e).in_("pins", 1)
    p.jmp("pin", e1, pin=0)
    p.jmp("x--", e, delay=b - 3)
    p.jmp("always", even)
    p.label(e1).jmp("x--", o, delay=b - 3)
    p.jmp("always", odd)
    p.label(o).in_("pins", 1)
    p.jmp("pin", o1, pin=0)
    p.jmp("x--", o, delay=b - 3)
    p.jmp("always", odd)
    p.label(o1).jmp("x--", e, delay=b - 3)
    p.jmp("always", even)
    p.label(odd).mov("x", "none", "t")
    p.add("x", 1)
    p.mov("t", "none", "x")
    p.label(even)
    skip = 23
  else:
    lp = uniq("rx")
    p.set("x", 7, delay=d0)
    p.label(lp).in_("pins", 1, delay=b - 2)
    p.jmp("x--", lp)
    skip = 24
  p.jmp("pin", stopok, pin=0)
  p.mov("x", "none", "t")
  p.add("x", 2)
  p.mov("t", "none", "x")
  p.label(stopok).mov("osr", "none", "isr")
  p.out("null", skip)
  p.out("y", 8)
  p.mov("lsr", "none", "y")
  p.set("x", 0)
  p.mov("isr", "none", "x")
  p.in_("y", 8)
  p.mov("x", "none", "t")
  p.in_("x", 8)
  p.push()


def mb_ticks(fmt, b, div, fixed):
  """(startup silence, T1, T2) in ticks, counted from the first stop bit's sample."""
  first = mb_first_sample(b)
  rem = MB_BITS * b - (first + 9 * b + 1 if fmt == "8E1" else first + 8 * b)
  t15, t35 = mb_times(b * div, fixed)
  g1, g35 = t15 / div, t35 / div
  t1 = round(rem + g1) - MB_RX_OVERHEAD
  t2 = round(rem + g35) + 2 - MB_RX_TO_END - t1
  return round(g35) + 2, t1, t2


def modbus_prog(fmt="8E1", b=25, div=125, fixed=False):
  """Request and response in one engine. The host sends the request bytes (address and PDU) as words,
  with bit 8 set on the last; the firmware appends the CRC. Each response character is pushed as
  flags << 24 | byte << 16 (flags: bit 0 parity, bit 1 stop bit, bit 2 gap over 1.5 characters), then the
  frame ends after 3.5 characters of silence with a word whose bit 31 is set and bits 30:15 hold the CRC
  register after all received bytes (0 for a good frame). The CRC lane is lane 0 in TX mode."""
  parity = fmt == "8E1"
  idle, t1, t2 = mb_ticks(fmt, b, div, fixed)
  p = Prog()
  p.set("pins", 1)
  p.lane("crcon")
  p.lane("tx")
  p.set("t", idle)
  p.wait(1, "irq", 0, tmo=True)
  p.label("req")
  mb_crc_init(p)
  p.label("dbyte").pull()
  p.mov("lsr", "none", "osr")
  mb_tx_char(p, parity, b)
  p.out("y", 1)
  p.jmp("!y", "dbyte")
  p.mov("osr", "reverse", "crc")
  p.out("null", 16)
  mb_tx_char(p, parity, b)
  mb_tx_char(p, parity, b)
  mb_crc_init(p)
  p.wait(0, "pin", 0)
  p.label("rxok").set("t", 0)
  p.label("rxc")
  mb_rx_char(p, parity, b)
  p.label("wnext").set("t", t1)
  p.wait(0, "pin", 0, tmo=True)
  p.jmp("to", "long")
  p.jmp("always", "rxok")
  p.label("long").set("t", t2)
  p.wait(0, "pin", 0, tmo=True)
  p.jmp("to", "fend")
  p.set("t", 4)
  p.jmp("always", "rxc")
  p.label("fend").mov("x", "none", "crc")
  p.set("y", 1)
  p.in_("x", 16)
  p.in_("y", 1)
  p.push()
  p.jmp("always", "req")
  return p.words()


class ModbusSlave:
  """Server on the line. The master's TX is pad 0 and the server drives ui_in[3]. It checks each request
  character (start, even parity or two stop bits, edges on bit boundaries), the gap between characters
  (at most 1.5 characters), the CRC, and the silence before the request (at least 3.5 characters after
  the previous response). A request is answered when 3.5 characters of silence end it. plan has one
  entry per request: None, ("crc",), or ("gap", chars, index) for a pause of that many characters before
  the response byte at that index."""

  def __init__(self, rig, fmt, bit, fixed, plan, regs=MB_REGS, unit=MB_UNIT):
    self.fmt, self.bit, self.plan, self.regs, self.unit = fmt, bit, list(plan), regs, unit
    self.t15, self.t35 = mb_times(bit, fixed)
    self.edges = EdgeLog(rig, lambda r: r.pad_out(0))
    self.requests, self.sent, self.errors = [], [], []
    self.starts = []
    self.last_end = None
    self.max_gap = 0
    self.min_silence = None
    rig.drive_ui(3, 1)
    self.proc = Proc(rig, self.run(rig))

  def levels(self, byte):
    bits = [(byte >> i) & 1 for i in range(8)]
    tail = [sum(bits) % 2, 1] if self.fmt == "8E1" else [1, 1]
    return [0] + bits + tail

  def run(self, rig):
    line = lambda: rig.pad_out(0)
    yield lambda: line() == 1
    for fault in self.plan:
      chars, first, prev_end = [], None, None
      yield lambda: line() == 0
      while True:
        ts = rig.t
        if first is None:
          first = ts
        elif ts - prev_end > self.max_gap:
          self.max_gap = ts - prev_end
        self.starts.append(ts)
        samples = []
        for k in range(MB_BITS):
          target = ts + int((k + 0.5) * self.bit)
          yield lambda: rig.t >= target
          samples.append(line())
        if samples[0] != 0 or samples[10] != 1 or samples[9] != (sum(samples[1:9]) % 2 if self.fmt == "8E1" else 1):
          self.errors.append("character framing %r" % (samples,))
        chars.append(sum(b << i for i, b in enumerate(samples[1:9])))
        prev_end = ts + MB_BITS * self.bit
        yield lambda: rig.t >= prev_end
        deadline = prev_end + self.t35
        yield lambda: line() == 0 or rig.t >= deadline
        if line() == 1:
          break
      if self.last_end is not None:
        silence = first - self.last_end
        self.min_silence = silence if self.min_silence is None else min(self.min_silence, silence)
      req = bytes(chars)
      self.requests.append(req)
      if modbus_crc16(req) != 0 or req[0] != self.unit:
        self.errors.append("request %s" % req.hex())
        return
      resp = modbus_frame(bytes([self.unit]) + modbus_serve(req[1:-2], self.regs))
      self.sent.append((resp, fault))
      if fault and fault[0] == "crc":
        resp = resp[:-1] + bytes([resp[-1] ^ 1])
      for i, byte in enumerate(resp):
        if fault and fault[0] == "gap" and fault[2] == i:
          yield int(fault[1] * MB_BITS * self.bit)
        for level in self.levels(byte):
          rig.drive_ui(3, level)
          yield self.bit
      rig.drive_ui(3, 1)
      self.last_end = rig.t

  def edge_errors(self):
    """Edges of the master's TX that are not on a bit boundary of their character."""
    bad = 0
    for ts in self.starts:
      for t, _ in self.edges.edges:
        if ts <= t < ts + MB_BITS * self.bit:
          r = (t - ts) % self.bit
          if min(r, self.bit - r) > self.bit // 4:
            bad += 1
    return bad


def mb_split(words):
  """Group RX words into (character words, trailer word) per response."""
  frames, cur = [], []
  for w in words:
    if w >> 31:
      frames.append((cur, w))
      cur = []
    else:
      cur.append(w)
  return frames


def mb_result(chars, trailer):
  data = bytes((w >> 16) & 0xFF for w in chars)
  flags = 0
  for w in chars:
    flags |= w >> 24
  residue = (trailer >> 15) & 0xFFFF
  out = {"bytes": data.hex(), "flags": flags, "residue": residue}
  if flags & 3:
    out["status"] = "char_error"
  elif flags & 4:
    out["status"] = "gap_error"
  elif residue != 0 or len(data) < 5:
    out["status"] = "crc_error"
  elif data[1] & 0x80:
    out["status"] = "exception"
    out["exception"] = data[2]
  else:
    out["status"] = "ok"
    out["regs"] = [(data[3 + 2 * i] << 8) | data[4 + 2 * i] for i in range(data[2] // 2)]
  return out


MB_READS = ((0, 10, None), (0, 1, None))


async def scn_modbus_read(rig, fmt="8E1", div=125, b=25, fixed=False, reads=MB_READS):
  """The chip as Modbus RTU master: for each (start, quantity, fault) a Read Holding Registers request
  to unit 1, then the response check. The second and later requests are queued before the previous
  response ends, so the 3.5-character gap before them comes from the firmware."""
  plan = [r[2] for r in reads]
  slave = ModbusSlave(rig, fmt, div * b, fixed, plan)
  await rig.owner(0, 0, 0)
  await rig.insel(0, 0, 0)
  await rig.engine_cfg(0, div, 0)
  code = lct.nrz()
  await lane_setup(rig, 0, code.tx.table, code.outmap, p=1, lsr_t=8, lsb_first=True, crc=(0x8005, 16),
                   pin_a=6, pin_b=7)
  await rig.load(0, modbus_prog(fmt, b, div, fixed))
  await rig.start(0)
  pending = []
  for start, qty, _ in reads:
    req = modbus_read_request(start, qty)
    assert modbus_frame(req)[-2:] == bytes([modbus_crc16(req) & 0xFF, modbus_crc16(req) >> 8])
    pending += [byte | (0x100 if i == len(req) - 1 else 0) for i, byte in enumerate(req)]
  got = []
  for _ in range(60 * len(reads) * 300):
    if len(mb_split(got)) == len(reads):
      break
    lv = await rig.levels()
    if pending and lv["tx0"] < rig.fifo_depth:
      await rig.tx_put(0, pending.pop(0))
    got += await rig.rx_drain(0)
    await rig.cycle(div * b * 4)
  frames = mb_split(got)
  assert len(frames) == len(reads), (len(frames), len(reads))
  results = [mb_result(c, t) for c, t in frames]
  assert not slave.errors and slave.edge_errors() == 0, (slave.errors, slave.edge_errors())
  assert slave.requests == [modbus_frame(modbus_read_request(s, q)) for s, q, _ in reads], slave.requests
  assert slave.max_gap <= slave.t15, (slave.max_gap, slave.t15)
  assert slave.min_silence is None or slave.min_silence >= slave.t35, (slave.min_silence, slave.t35)
  for (start, qty, fault), (resp, _), res in zip(reads, slave.sent, results):
    if fault and fault[0] == "crc":
      want = "crc_error"
    elif fault and fault[0] == "gap" and fault[1] * MB_BITS * slave.bit > slave.t15:
      want = "gap_error"
    elif resp[1] & 0x80:
      want = "exception"
    else:
      want = "ok"
    assert res["status"] == want, (res, want)
    if want == "ok":
      assert res["regs"] == MB_REGS[start:start + qty], res
    if want == "exception":
      assert res["exception"] == resp[2], res
  assert await rig.err() == 0
  return {"fmt": fmt, "results": results, "requests": [r.hex() for r in slave.requests]}
