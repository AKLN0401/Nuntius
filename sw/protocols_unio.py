"""Microchip UNI/O single-wire bus (11AA / 11LC serial EEPROM) as firmware: the chip as the bus master.

Same structure as protocols_mgmt.py: firmware, external device model, scenarios. Each scenario is
`async def name(rig)` and returns a dict of observables; the RTL test requires the same dict from the ISS. The
device model and the sample decoder are written from the description below, never from the firmware.
Observables never contain absolute times, because host access takes different numbers of clocks on the ISS and
on the RTL.

Source of the description: the Microchip 11AA010 / 11LC010 datasheet as recalled from memory; the datasheet
itself was not read for this file and the details below are not checked against it:
  line      one open-drain wire with a pull-up; idle high. Standby pulse: line high for at least tSTBY (600 us)
            before a start header
  bit       Manchester, each bit one period T (10 us to 100 us): a 1 is low in the first half and high in the
            second, a 0 is high then low. Bytes are sent MSB first
  header    a low pulse of at least tHDR (5 us), then the byte 0x55 (its alternating edges let the device measure
            T), then MAK and no SAK: the slaves are still synchronizing to the bit period
  ack       after every byte (sent by either side) the master sends MAK (1, more bytes follow) or NoMAK (0, last
            byte), then the slave sends SAK (1) in the next bit slot; no SAK means the line stays high through
            that slot. The slave answers the device address and every later byte this way, but not the start header
  sequence  header, device address 0xA0, command, then command fields
  commands  READ 0x03 (address byte, then slave data bytes, address increments), WREN 0x96 and WRDI 0x91 (no
            fields, master ends with NoMAK), WRITE 0x6C (address byte, then data bytes within a 16-byte page that
            wraps; the write starts after the final NoMAK and SAK), RDSR 0x05 (status byte: bit 0 write in
            progress, bit 1 write enable latch)
  memory    128 bytes (11AA010: 1 address byte). WRITE is rejected (no SAK at the command byte) unless WREN set
            the latch; the latch clears after a write. During a write only RDSR is answered; tWC is 5 ms
            maximum (the model uses a shorter value, see TWC_CLOCKS)

Choices that are this design's: a slot (half bit, Te) is 30 engine ticks, so T = 60 clocks x DIV: DIV 10 to 100
gives 10 us to 100 us; the model measures T from the header and accepts 1 % beyond the stated range for clock
jitter. The firmware streams the whole transaction without looking at SAK: the host decodes every SAK afterwards
and the model ends its side at the first missing one.
"""

from protocols import Prog
from protocols_bitbang import collect, feed
from protocols_serial import Proc

CLK = 60  # clocks per microsecond
SLOT_TICKS = 30
SHIFTCFG_UNIO = (1 << 5) | (1 << 6) | (1 << 13) | (1 << 14)  # shift left, autopull and autopush at 32
DEV_ADDR = 0xA0
CMD_READ, CMD_WREN, CMD_WRDI, CMD_WRITE, CMD_RDSR = 0x03, 0x96, 0x91, 0x6C, 0x05
HEADER = 0x55
TSTBY = 600 * CLK
THDR = 5 * CLK
MIN_PERIOD, MAX_PERIOD = 594, 6060  # 10 us and 100 us with 1 % margin
TWC_CLOCKS = 150000  # 2.5 ms, scaled from the 5 ms maximum
PAGE = 16
SIZE = 128


# ---- Firmware ----------------------------------------------------------------------------------------
# Engine 0, logical pin 0 on uio[0] with output value 0, so pindirs bit 0 = 1 pulls the line low; logical input
# 0 is the same pad. One half bit (slot) per loop: the output-enable bit for the slot comes from the OSR (autopull,
# MSB first), the line level is sampled in the middle of the slot, and every 32 samples are pushed (autopush,
# first sample in bit 31). The host builds the output-enable bits and decodes the samples.

def unio_prog():
  p = Prog()
  p.set("pins", 0)
  p.set("pindirs", 0)
  p.label("slot").out("pindirs", 1, delay=13)
  p.in_("pins", 1)
  p.jmp("always", "slot", delay=14)
  return p.words()


# ---- Host side: transaction layout and sample decoder ------------------------------------------------

def enc_bit(b):
  """Output-enable slots of one Manchester bit (1 pulls the line low)."""
  return [1, 0] if b else [0, 1]


def enc_byte(v):
  return [s for i in range(7, -1, -1) for s in enc_bit((v >> i) & 1)]


def unio_items(kind, addr=0, data=(), n=1, dev=DEV_ADDR):
  """A transaction as items: ("m", byte, mak) sent by the master, ("s", mak) read from the slave. Each item is
  followed by a SAK slot."""
  items = [("m", HEADER, 1), ("m", dev, 1)]
  if kind == "WREN":
    return items + [("m", CMD_WREN, 0)]
  if kind == "WRDI":
    return items + [("m", CMD_WRDI, 0)]
  if kind == "RDSR":
    return items + [("m", CMD_RDSR, 1), ("s", 0)]
  if kind == "READ":
    return items + [("m", CMD_READ, 1), ("m", addr, 1)] + [("s", int(i < n - 1)) for i in range(n)]
  assert kind == "WRITE"
  return items + [("m", CMD_WRITE, 1), ("m", addr, 1)] + [("m", b, int(i < len(data) - 1)) for i, b in enumerate(data)]


def item_slots(it):
  if it[0] == "m":
    return enc_byte(it[1]) + enc_bit(it[2]) + [0, 0]
  return [0] * 16 + enc_bit(it[1]) + [0, 0]


def txn_slots(items):
  """Slots of one transaction: the 2-slot header low pulse, then every item."""
  return [1, 1] + [s for it in items for s in item_slots(it)]


def decode_pair(a, b):
  return b if a != b else None


def decode_txn(samples, start, items):
  """Master's view of one transaction from the 1 = high samples, starting at its first slot. Per item
  (byte or None, SAK): SAK is True for a low-to-high bit, False when the line stays high through the slot."""
  pos, out = start + 2, []
  for it in items:
    byte = 0
    for i in range(8):
      bit = decode_pair(samples[pos + 2 * i], samples[pos + 2 * i + 1])
      byte = None if byte is None or bit is None else (byte << 1) | bit
    pos += 16
    pos += 2
    a, b = samples[pos], samples[pos + 1]
    out.append((byte, True if (a, b) == (0, 1) else False if (a, b) == (1, 1) else None))
    pos += 2
  return out


# ---- Device model ------------------------------------------------------------------------------------

class UnioEeprom:
  """11AA010 on uio[0]. It measures T from the header edges, then samples every master bit at T/4 and 3T/4
  of its slot and drives its own bits on the slot grid started by the header. Errors it flags: standby pulse too
  short (only when the frame is a complete 0x55 header), header low too short, bit period out of range, an invalid
  Manchester bit, a missing header MAK, and the master driving during a slave slot. A frame it cannot continue is
  dropped; the model then ignores the bus until the next standby pulse. respond=False leaves only the wire."""

  def __init__(self, rig, init=None, twc=TWC_CLOCKS, respond=True):
    self.mem = [0xFF] * SIZE
    for a, v in (init or {}).items():
      self.mem[a] = v
    self.twc = twc
    self.wel = False
    self.busy_end = 0
    self.drive_low = False
    self.host_low = False
    self.line = 1
    self.high_since = rig.t
    self.log, self.errors, self.contention = [], [], 0
    rig.drive_uio(0, 1)
    rig.devices.append(self)
    if respond:
      Proc(rig, self.run(rig))

  def step(self, rig):
    self.host_low = bool(rig.uio_oe & 1) and not rig.uio_out & 1
    line = 0 if self.host_low or self.drive_low else 1
    if line and not self.line:
      self.high_since = rig.t
    self.line = line
    rig.drive_uio(0, line)

  def read_bit(self, rig, t0, T, k):
    yield t0 + k * T + T // 4 - rig.t
    a = self.line
    yield t0 + k * T + 3 * T // 4 - rig.t
    return decode_pair(a, self.line)

  def read_byte(self, rig, t0, T, k, n=8):
    """n bits from slot k, MSB first; returns the byte or None."""
    byte = 0
    for i in range(n):
      bit = yield from self.read_bit(rig, t0, T, k + i)
      if bit is None:
        return None
      byte = (byte << 1) | bit
    return byte

  def send_bit(self, rig, t0, T, k, bit):
    yield t0 + k * T - rig.t
    self.drive_low = bool(bit)
    yield t0 + k * T + T // 4 - rig.t
    self.contention += self.host_low
    yield t0 + k * T + T // 2 - rig.t
    self.drive_low = not bit
    yield t0 + k * T + 3 * T // 4 - rig.t
    self.contention += self.host_low
    yield t0 + (k + 1) * T - rig.t
    self.drive_low = False

  def run(self, rig):
    while True:
      yield lambda: self.line == 0
      t_fall, armed = rig.t, rig.t - self.high_since >= TSTBY
      yield lambda: self.line == 1
      t_rise = rig.t
      if t_rise - t_fall < THDR:
        if armed:
          self.errors.append("header low")
        continue
      yield lambda: self.line == 0 or rig.t - t_rise > MAX_PERIOD
      T = 2 * (rig.t - t_rise)
      if not MIN_PERIOD <= T <= MAX_PERIOD:
        if armed:
          self.errors.append("bit period")
        continue
      if armed:
        yield from self.transaction(rig, t_rise, T)
      else:
        byte = yield from self.read_byte(rig, t_rise, T, 1, 7)
        if byte == HEADER:
          self.errors.append("standby")

  def transaction(self, rig, t0, T):
    """One frame; returns when the frame ends or the device stops answering."""
    byte = yield from self.read_byte(rig, t0, T, 1, 7)  # bit 0 is the high-to-low edge that gave T
    if byte != HEADER:
      self.errors.append("header byte")
      return
    self.k = 8
    mak = yield from self.read_bit(rig, t0, T, 8)
    if mak != 1:
      self.errors.append("header MAK")
      return
    yield from self.sak(rig, t0, T, 9, False)  # slaves are still synchronizing to the bit period
    self.k = 10
    dev = yield from self.master_byte(rig, t0, T)
    if dev is None or dev[0] != DEV_ADDR or dev[1] != 1:
      yield from self.sak(rig, t0, T, self.k, False)
      self.log.append(("not addressed", dev))
      return
    yield from self.sak(rig, t0, T, self.k, True)
    self.k += 1
    cmd = yield from self.master_byte(rig, t0, T)
    if cmd is None:
      return
    cmd, mak = cmd
    ok = {CMD_WREN: mak == 0, CMD_WRDI: mak == 0, CMD_READ: mak == 1, CMD_RDSR: mak == 1,
          CMD_WRITE: mak == 1 and self.wel}.get(cmd, False)
    if self.busy_now(rig) and cmd != CMD_RDSR:
      ok = False
    yield from self.sak(rig, t0, T, self.k, ok)
    self.k += 1
    if not ok:
      self.log.append(("rejected", cmd))
      return
    if cmd in (CMD_WREN, CMD_WRDI):
      self.wel = cmd == CMD_WREN
      self.log.append(("WREN",) if self.wel else ("WRDI",))
    elif cmd == CMD_RDSR:
      yield from self.slave_bytes(rig, t0, T, lambda: (int(self.busy_now(rig)) | (int(self.wel) << 1)))
      self.log.append(("RDSR",))
    elif cmd == CMD_READ:
      a = yield from self.master_byte(rig, t0, T)
      if a is None or a[1] != 1:
        return
      yield from self.sak(rig, t0, T, self.k, True)
      self.k += 1
      self.addr = a[0] % SIZE
      self.log.append(("READ", self.addr))

      def next_byte():
        v = self.mem[self.addr]
        self.addr = (self.addr + 1) % SIZE
        return v
      yield from self.slave_bytes(rig, t0, T, next_byte)
    else:
      a = yield from self.master_byte(rig, t0, T)
      if a is None or a[1] != 1:
        return
      yield from self.sak(rig, t0, T, self.k, True)
      self.k += 1
      base, data = a[0] % SIZE, []
      while True:
        d = yield from self.master_byte(rig, t0, T)
        if d is None:
          return
        yield from self.sak(rig, t0, T, self.k, True)
        self.k += 1
        data.append(d[0])
        if d[1] == 0:
          break
      for i, v in enumerate(data):
        self.mem[(base & ~(PAGE - 1)) | ((base + i) & (PAGE - 1))] = v
      self.wel = False
      self.busy_end = rig.t + self.twc
      self.log.append(("WRITE", base, tuple(data)))

  def busy_now(self, rig):
    return rig.t < self.busy_end

  def master_byte(self, rig, t0, T):
    """Byte and MAK bit from slot self.k; None if a bit is not valid Manchester. self.k stays on the SAK slot."""
    b = yield from self.read_byte(rig, t0, T, self.k)
    mak = yield from self.read_bit(rig, t0, T, self.k + 8)
    self.k += 9
    if b is None or mak is None:
      self.errors.append("manchester")
      return None
    return b, mak

  def sak(self, rig, t0, T, k, ack):
    if ack:
      yield from self.send_bit(rig, t0, T, k, 1)
    else:
      yield t0 + (k + 1) * T - rig.t

  def slave_bytes(self, rig, t0, T, source):
    """Send bytes from source() until the master answers NoMAK; each is followed by MAK/NoMAK and our SAK."""
    while True:
      v = source()
      for i in range(7, -1, -1):
        yield from self.send_bit(rig, t0, T, self.k + 7 - i, (v >> i) & 1)
      mak = yield from self.read_bit(rig, t0, T, self.k + 8)
      yield from self.sak(rig, t0, T, self.k + 9, True)
      self.k += 10
      if mak != 1:
        return


# ---- Scenario ----------------------------------------------------------------------------------------

def standby_slots(div):
  return -(-TSTBY // (SLOT_TICKS * div)) + 2


UNIO_BASIC = [("READ", 0, 4), ("WREN",), ("WRITE", 0x21, (0xDE, 0xAD, 0xBE)), ("RDSR",), ("IDLE", 100),
              ("RDSR",), ("READ", 0x20, 6)]
UNIO_INIT = {0: 0x11, 1: 0x22, 2: 0x33, 3: 0x44, 0x20: 0x55}


async def scn_unio(rig, ops=UNIO_BASIC, div=40, present=True, twc=TWC_CLOCKS, init=UNIO_INIT):
  """The chip as UNI/O master. ops: ("READ", addr, n [, dev]), ("WREN",), ("WRDI",), ("WRITE", addr, bytes),
  ("RDSR",), ("IDLE", slots) extra idle, ("GAP", slots) idle instead of the standby pulse before the next
  transaction. Each transaction gives a list of (byte, SAK) per item as the master saw them: SAK True,
  False (the slave left the line high), or None (not Manchester)."""
  dev = UnioEeprom(rig, init, twc, respond=present)
  await rig.owner(7, 0, 0)
  await rig.insel(0, 0, 5)
  await rig.engine_cfg(0, div, SHIFTCFG_UNIO)
  await rig.load(0, unio_prog())
  slots, txns, gap = [], [], standby_slots(div)
  for op in ops:
    if op[0] == "IDLE":
      slots += [0] * op[1]
    elif op[0] == "GAP":
      gap = op[1]
    else:
      kw = {"READ": lambda: dict(addr=op[1], n=op[2], dev=op[3] if len(op) > 3 else DEV_ADDR),
            "WRITE": lambda: dict(addr=op[1], data=op[2]), "WREN": dict, "WRDI": dict, "RDSR": dict}[op[0]]
      items = unio_items(op[0], **kw())
      slots += [0] * gap
      gap = standby_slots(div)
      txns.append((len(slots), items))
      slots += txn_slots(items)
  slots += [0] * (-len(slots) % 32)
  words = [sum(s << (31 - i) for i, s in enumerate(slots[j:j + 32])) for j in range(0, len(slots), 32)]
  await rig.start(0)
  got = []
  await feed(rig, words, got)
  await collect(rig, got, len(words), len(slots) * SLOT_TICKS * div + 200000)
  samples = [(w >> (31 - i)) & 1 for w in got for i in range(32)]
  out = {"txns": [decode_txn(samples, s, items) for s, items in txns]}
  assert await rig.err() == 0
  if present:
    out.update(mem=dev.mem, wel=dev.wel, log=dev.log, errors=sorted(set(dev.errors)), contention=dev.contention)
  return out
