"""Protocol firmware, external device models, and scenarios, shared by the ISS tests
(test_protocols.py) and the RTL cocotb tests (test/test.py).

Each scenario is `async def name(rig)`: it configures the chip through the host interface, runs the
firmware, and checks the pads with decoders written from the protocol definitions, not from the
firmware. It returns a dict of observables; the RTL test requires the same dict from the ISS.
"""

import isa
import lct


class Prog:
  """Tiny assembler: instructions in order, labels for jump targets."""

  def __init__(self):
    self.items = []
    self.labels = {}

  def label(self, name):
    if name in self.labels:
      raise ValueError("duplicate label " + name)
    self.labels[name] = len(self.items)
    return self

  def _add(self, op, operand, delay, side, target=None):
    self.items.append((op, operand, delay, side, target))
    return self

  def set(self, dst, imm, delay=0, side=None):
    return self._add("SET", isa.set_operand(dst, imm), delay, side)

  def add(self, dst, simm, delay=0, side=None):
    return self._add("ADD", isa.add_operand(dst, simm), delay, side)

  def jmp(self, cond, target, delay=0, side=None, pin=0):
    return self._add("JMP", isa.jmp(cond, 0, pin), delay, side, target)

  def wait(self, pol, src, idx, tmo=False, delay=0, side=None):
    return self._add("WAIT", isa.wait(pol, src, idx, tmo), delay, side)

  def in_(self, src, n, delay=0, side=None):
    return self._add("IN", isa.shift_operand(isa.IN_SRCS[src], n), delay, side)

  def out(self, dst, n, delay=0, side=None):
    return self._add("OUT", isa.shift_operand(isa.OUT_DSTS[dst], n), delay, side)

  def push(self, iffull=False, block=True, other=False, delay=0, side=None):
    return self._add("PUSH", isa.push(iffull, block, other), delay, side)

  def pull(self, ifempty=False, block=True, delay=0, side=None):
    return self._add("PULL", isa.pull(ifempty, block), delay, side)

  def mov(self, dst, op, src, delay=0, side=None):
    return self._add("MOV", isa.mov(dst, op, src), delay, side)

  def lane(self, op, arg=0, delay=0, side=None):
    return self._add("LANE", isa.lane(op, arg), delay, side)

  def irq(self, op, idx, delay=0, side=None):
    return self._add("IRQ", isa.irq(op, idx), delay, side)

  def words(self):
    out = []
    for op, operand, delay, side, target in self.items:
      if target is not None:
        operand |= self.labels[target]
      out.append(isa.encode(op, operand, delay=delay, side=side))
    return out


# ---- Devices ---------------------------------------------------------------------------------

class UartSource:
  """Drives bytes (8N1, LSB first) onto ui_in[bit] at bit_cycles per bit; idle high."""

  def __init__(self, rig, bit, bit_cycles, data, start_at=0, gap_bits=2):
    self.bit, self.bit_cycles = bit, bit_cycles
    levels = []
    for byte in data:
      levels += [0] + [(byte >> i) & 1 for i in range(8)] + [1] * (1 + gap_bits)
    self.levels = levels
    self.start_at = start_at
    self.t0 = None
    rig.drive_ui(bit, 1)
    rig.devices.append(self)

  def begin(self, rig):
    self.t0 = rig.t

  @property
  def done(self):
    return False

  def step(self, rig):
    if self.t0 is None:
      return
    k = (rig.t - self.t0 - self.start_at) // self.bit_cycles
    v = self.levels[k] if 0 <= k < len(self.levels) else 1
    rig.drive_ui(self.bit, v)


class UartSink:
  """Decodes 8N1 LSB-first from a pad (output pad number), sampling mid-bit."""

  def __init__(self, rig, pad, bit_cycles):
    self.pad, self.bit_cycles = pad, bit_cycles
    self.bytes = []
    self.framing_errors = 0
    self.prev = 0  # pads read 0 until the firmware drives idle: that is not a start bit
    self.count = None
    self.cur = []
    rig.devices.append(self)

  def step(self, rig):
    v = rig.pad_out(self.pad)
    if self.count is None:
      if self.prev == 1 and v == 0:
        self.count = 0
        self.cur = []
    else:
      self.count += 1
      if self.count >= self.bit_cycles // 2 and (self.count - self.bit_cycles // 2) % self.bit_cycles == 0:
        self.cur.append(v)
        if len(self.cur) == 10:
          if self.cur[0] != 0 or self.cur[9] != 1:
            self.framing_errors += 1
          self.bytes.append(sum(b << i for i, b in enumerate(self.cur[1:9])))
          self.count = None
    self.prev = v


# ---- UART firmware ---------------------------------------------------------------------------

def uart_tx_prog(b, discard=0):
  """8N1 transmitter on logical pin 0; b ticks per bit (b >= 2). Bytes come from the TX FIFO;
  discard = 24 skips the zeros below a byte held in bits 31:24 (an RX word from the other engine)."""
  p = Prog()
  p.set("pins", 1)
  p.label("next").pull()
  if discard:
    p.out("null", discard)
  p.set("x", 7)
  p.set("pins", 0, delay=b - 1)
  p.label("bit").out("pins", 1, delay=b - 2)
  p.jmp("x--", "bit")
  p.set("pins", 1, delay=b - 2)
  p.jmp("always", "next")
  return p.words()


def uart_rx_prog(b, other=False):
  """8N1 receiver on logical input 0: wait for the start edge, sample mid-bit. ISR is right-shifting
  (a byte lands in bits 31:24): autopush to the own RX FIFO, or PUSH to the other engine's TX FIFO."""
  p = Prog()
  p.label("idle").wait(0, "pin", 0)
  p.set("x", 7, delay=max(0, (3 * b) // 2 - 2))
  p.label("bit").in_("pins", 1, delay=b - 2)
  p.jmp("x--", "bit")
  if other:
    p.push(block=True, other=True)
  p.jmp("always", "idle")
  return p.words()


SHIFTCFG_UART_RX_AUTOPUSH = (8 << 8) | (1 << 14)  # ISR threshold 8, shift right, autopush
UART_BAUD_DIV = 260  # with b = 2 ticks per bit: 520 clocks per bit, 115 385 baud at 60 MHz


async def scn_uart_tx(rig, b=8, div=10, data=(0xA5, 0x00, 0xFF, 0x3C)):
  bit_cycles = b * div
  sink = UartSink(rig, 0, bit_cycles)
  await rig.owner(0, 0, 0)
  await rig.engine_cfg(0, div)
  await rig.load(0, uart_tx_prog(b))
  for d in data[:2]:
    await rig.tx_put(0, d)
  await rig.start(0)
  for d in data[2:]:
    await rig.cycle(bit_cycles * 11)
    await rig.tx_put(0, d)
  await rig.run_until(lambda: len(sink.bytes) == len(data), bit_cycles * 14 * len(data))
  assert sink.bytes == list(data), sink.bytes
  assert sink.framing_errors == 0
  return {"bytes": sink.bytes}


async def scn_uart_rx(rig, b=8, div=10, data=(0x55, 0xA5, 0x00, 0xFF, 0x01, 0x80)):
  bit_cycles = b * div
  await rig.insel(0, 0, 0)  # logical input 0 <- ui_in[3]
  await rig.engine_cfg(0, div, SHIFTCFG_UART_RX_AUTOPUSH)
  await rig.load(0, uart_rx_prog(b))
  src = UartSource(rig, 3, bit_cycles, data)
  await rig.start(0)
  src.begin(rig)
  got = []
  for _ in range(len(data)):
    await rig.cycle(bit_cycles * 12)
    got += [w >> 24 for w in await rig.rx_drain(0)]
  assert got == list(data), got
  return {"bytes": got}


# ---- SPI master ------------------------------------------------------------------------------

class SpiSlave:
  """SPI target model for any mode. MISO drives ui_in[miso_bit]. Each CS_n-low window carries whole
  bytes; window k answers with reply[k]."""

  def __init__(self, rig, cpol, cpha, reply, sck_pad=1, mosi_pad=0, cs_pad=2, miso_bit=3):
    self.cpol, self.cpha, self.reply = cpol, cpha, list(reply)
    self.pads = (sck_pad, mosi_pad, cs_pad)
    self.miso_bit = miso_bit
    self.prev_sck, self.prev_cs = cpol, 0  # pads read 0 until the firmware drives idle
    self.windows = []  # received bytes per window
    self.errors = []
    self.bits = []
    self.tx = []
    self.ptr = 0
    rig.drive_ui(miso_bit, 0)
    rig.devices.append(self)

  def step(self, rig):
    sck_pad, mosi_pad, cs_pad = self.pads
    sck, mosi, cs = rig.pad_out(sck_pad), rig.pad_out(mosi_pad), rig.pad_out(cs_pad)
    if self.prev_cs == 1 and cs == 0:
      if sck != self.cpol:
        self.errors.append("SCK not idle at CS fall, t=%d" % rig.t)
      k = len(self.windows)
      byte = self.reply[k] if k < len(self.reply) else 0
      self.tx = [(byte >> (7 - i)) & 1 for i in range(8)]
      self.bits, self.ptr = [], 0
      self.windows.append([])
      if self.cpha == 0:
        rig.drive_ui(self.miso_bit, self.tx[0])
    if cs == 0 and self.windows:
      leading = self.prev_sck == self.cpol and sck != self.cpol
      trailing = self.prev_sck != self.cpol and sck == self.cpol
      sample = leading if self.cpha == 0 else trailing
      shift = trailing if self.cpha == 0 else leading
      if sample:
        self.bits.append(mosi)
        if len(self.bits) == 8:
          self.windows[-1].append(sum(b << (7 - i) for i, b in enumerate(self.bits)))
          self.bits = []
      if shift:
        if self.cpha == 0:
          self.ptr += 1
        i = self.ptr
        rig.drive_ui(self.miso_bit, self.tx[i] if i < 8 else 0)
        if self.cpha == 1:
          self.ptr += 1
    if self.prev_cs == 0 and cs == 1:
      if self.bits:
        self.errors.append("CS rose mid-byte, t=%d" % rig.t)
      rig.drive_ui(self.miso_bit, 0)
    self.prev_sck, self.prev_cs = sck, cs


def spi_master_prog(cpol, cpha, h):
  """Byte-per-select SPI master, MSB first. Logical outputs: pin 0 MOSI, 1 SCK, 2 CS_n; logical
  input 0 is MISO. Half a bit is about h ticks. The OSR is left-shifting (byte in bits 31:24)."""
  def st(sck, mosi, cs=0):
    return mosi | (sck << 1) | (cs << 2)
  lead = cpol ^ 1
  p = Prog()
  p.set("pins", st(cpol, 0, 1))
  p.label("main").pull()
  p.set("x", 7)
  p.set("pins", st(cpol, 0), delay=h - 1)
  p.label("bit").out("y", 1)
  p.jmp("!y", "b0")
  for b in (1, 0):
    p.label("b%d" % b)
    if cpha == 0:
      p.set("pins", st(cpol, b), delay=h - 1)
      p.in_("pins", 1)
      p.set("pins", st(lead, b), delay=h - 2)
    else:
      p.set("pins", st(lead, b), delay=h - 1)
      p.in_("pins", 1)
      p.set("pins", st(cpol, b), delay=h - 2)
    p.jmp("x--", "bit")
    if b == 1:
      p.jmp("always", "fin")
  p.label("fin").set("pins", st(cpol, 0), delay=h - 1)
  p.set("pins", st(cpol, 0, 1))
  p.jmp("always", "main")
  return p.words()


SHIFTCFG_SPI = (1 << 5) | (8 << 8) | (1 << 13) | (1 << 14)  # OSR and ISR shift left, autopush at 8


async def scn_spi_master(rig, cpol=0, cpha=0, h=6, div=4,
                         sent=(0xA5, 0x3C, 0x00, 0xFF, 0x81), reply=(0x5A, 0xC3, 0xFF, 0x00, 0x18)):
  slave = SpiSlave(rig, cpol, cpha, reply)
  for pad, lp in ((0, 0), (1, 1), (2, 2)):
    await rig.owner(pad, 0, lp)
  await rig.insel(0, 0, 0)
  await rig.engine_cfg(0, div, SHIFTCFG_SPI)
  await rig.load(0, spi_master_prog(cpol, cpha, h))
  await rig.tx_put(0, sent[0] << 24)
  await rig.start(0)
  got = []
  n = len(sent)
  for k in range(1, n):
    await rig.run_until(lambda: len(slave.windows) == k and rig.pad_out(2) == 1 and len(slave.windows[-1]) == 1,
                        200 * div * h)
    got += [w & 0xFF for w in await rig.rx_drain(0)]
    await rig.tx_put(0, sent[k] << 24)
  await rig.run_until(lambda: len(slave.windows) == n and rig.pad_out(2) == 1, 200 * div * h)
  await rig.cycle(20)
  got += [w & 0xFF for w in await rig.rx_drain(0)]
  assert not slave.errors, slave.errors
  assert [w[0] for w in slave.windows if w] == list(sent), slave.windows
  assert [len(w) for w in slave.windows] == [1] * n
  assert got == list(reply), got
  return {"slave_rx": slave.windows, "master_rx": got}


# ---- I2C master ------------------------------------------------------------------------------

class I2cBus:
  """Wired-AND SDA and SCL on uio[0] and uio[1] with pull-ups. The master pulls a line low with
  output value 0 and output enable 1 (spec: open drain on a bidirectional pad)."""

  def __init__(self, rig, slave):
    self.slave = slave
    rig.drive_uio(0, 1)
    rig.drive_uio(1, 1)
    rig.devices.append(self)

  def step(self, rig):
    def master_low(bit):
      return (rig.uio_oe >> bit) & 1 and not (rig.uio_out >> bit) & 1
    sda = 0 if master_low(0) or self.slave.pull else 1
    scl = 0 if master_low(1) else 1
    rig.drive_uio(0, sda)
    rig.drive_uio(1, scl)
    self.slave.bus_step(rig.t, sda, scl)


class I2cSlave:
  """Target at a 7-bit address: ACKs its address, stores written bytes, and returns reply bytes on
  reads. Logs events and measures SCL pulse widths for the timing check."""

  def __init__(self, address, reply):
    self.address, self.reply = address, list(reply)
    self.log = []
    self.pull = 0
    self.mode = "idle"
    self.prev_sda, self.prev_scl = 1, 1
    self.edge_t = 0
    self.low_widths, self.high_widths, self.periods = [], [], []
    self.rise_t = None
    self.bitcnt, self.shreg = 0, 0
    self.rd_byte, self.rd_clk, self.rd_next = 0, 0, 0
    self.rw = 0

  def bus_step(self, t, sda, scl):
    p_sda, p_scl = self.prev_sda, self.prev_scl
    self.prev_sda, self.prev_scl = sda, scl
    if scl and p_scl and p_sda and not sda:
      self.mode, self.bitcnt, self.shreg, self.pull = "addr", 0, 0, 0
      self.log.append("S")
      return
    if scl and p_scl and not p_sda and sda:
      self.mode, self.pull = "idle", 0
      self.log.append("P")
      return
    if self.mode == "idle":
      return
    if scl and not p_scl:
      if self.rise_t is not None:
        self.periods.append(t - self.rise_t)
        self.low_widths.append(t - self.edge_t)
      self.rise_t = t
      self.edge_t = t
      self.on_rise(sda)
    elif not scl and p_scl:
      self.high_widths.append(t - self.edge_t)
      self.edge_t = t
      self.on_fall()

  def on_rise(self, sda):
    if self.mode in ("addr", "wdata"):
      if self.bitcnt < 8:
        self.shreg = (self.shreg << 1) | sda
        self.bitcnt += 1
      else:
        self.bitcnt = 9
    elif self.mode == "rdata":
      self.rd_clk += 1
      if self.rd_clk == 9:
        master_ack = int(sda == 0)
        self.log.append(("R", self.rd_byte, master_ack))
        self.rd_ack = master_ack

  def on_fall(self):
    if self.mode in ("addr", "wdata"):
      if self.bitcnt == 8:
        if self.mode == "addr":
          addr, self.rw = self.shreg >> 1, self.shreg & 1
          ack = int(addr == self.address)
          self.log.append(("A", addr, "WR"[self.rw], ack))
          if not ack:
            self.mode = "idle"
            return
        else:
          ack = 1
          self.log.append(("W", self.shreg, ack))
        self.pull = 1
      elif self.bitcnt == 9:
        self.pull = 0
        self.bitcnt, self.shreg = 0, 0
        if self.mode == "addr":
          self.mode = "rdata" if self.rw else "wdata"
          if self.rw:
            self.start_read_byte()
    elif self.mode == "rdata":
      if self.rd_clk < 8:
        self.pull = int(((self.rd_byte >> (7 - self.rd_clk)) & 1) == 0)
      elif self.rd_clk == 8:
        self.pull = 0
      else:
        if self.rd_ack:
          self.start_read_byte()
        else:
          self.mode = "idle"
          self.pull = 0

  def start_read_byte(self):
    self.rd_byte = self.reply[self.rd_next] if self.rd_next < len(self.reply) else 0xFF
    self.rd_next += 1
    self.rd_clk = 0
    self.pull = int((self.rd_byte >> 7) & 1 == 0)


I2C_START, I2C_STOP, I2C_SEND, I2C_RECV = 0, 1, 2, 3


def i2c_cmd(kind, byte=0, ack=0):
  return (kind << 30) | (ack << 29) | (byte << 21)


def i2c_master_prog(lo, hi):
  """Commands arrive as TX FIFO words (i2c_cmd). SEND pushes the target's ACK bit (0 = ACK), RECV
  pushes the byte. lo and hi are SCL low and high times in ticks. Logical outputs stay 0; pindirs
  bit 0 pulls SDA low, bit 1 pulls SCL low; logical input 0 is SDA."""
  p = Prog()
  p.set("pindirs", 0)
  p.label("cmd").pull()
  p.out("y", 2)
  p.out("x", 1)
  p.mov("t", "none", "x")
  p.jmp("!y", "start")
  p.add("y", -1)
  p.jmp("!y", "stop")
  p.add("y", -1)
  p.jmp("!y", "send")
  # receive a byte
  p.set("x", 7)
  p.label("rbit").set("pindirs", 0b10, delay=lo - 1)
  p.set("pindirs", 0b00, delay=hi - 3)
  p.in_("pins", 1)
  p.jmp("x--", "rbit")
  p.push()
  p.mov("y", "none", "t")
  p.jmp("!y", "nack")
  p.set("pindirs", 0b11, delay=lo - 1)
  p.set("pindirs", 0b01, delay=hi - 3)
  p.jmp("always", "rend")
  p.label("nack").set("pindirs", 0b10, delay=lo - 1)
  p.set("pindirs", 0b00, delay=hi - 3)
  p.label("rend").set("pindirs", 0b10)
  p.jmp("always", "cmd")
  # send a byte, then read the ACK
  p.label("send").set("x", 7)
  p.label("sbit").out("y", 1)
  p.jmp("!y", "s0")
  p.set("pindirs", 0b10, delay=lo - 1)
  p.set("pindirs", 0b00, delay=hi - 4)
  p.jmp("x--", "sbit")
  p.jmp("always", "sack")
  p.label("s0").set("pindirs", 0b11, delay=lo - 1)
  p.set("pindirs", 0b01, delay=hi - 4)
  p.jmp("x--", "sbit")
  p.label("sack").set("pindirs", 0b10, delay=lo - 1)
  p.set("pindirs", 0b00, delay=hi - 3)
  p.in_("pins", 1)
  p.push()
  p.set("pindirs", 0b10)
  p.jmp("always", "cmd")
  # START (also repeated START) and STOP
  p.label("start").set("pindirs", 0b10, delay=lo - 1)
  p.set("pindirs", 0b00, delay=lo - 1)
  p.set("pindirs", 0b01, delay=hi - 1)
  p.set("pindirs", 0b11)
  p.jmp("always", "cmd")
  p.label("stop").set("pindirs", 0b11, delay=lo - 1)
  p.set("pindirs", 0b01, delay=hi - 1)
  p.set("pindirs", 0b00, delay=hi - 1)
  p.jmp("always", "cmd")
  return p.words()


SHIFTCFG_I2C = (1 << 5) | (1 << 13)  # OSR and ISR shift left, no autopull or autopush

# (name, div, low ticks, high ticks, min SCL low and high in clock cycles at 60 MHz, from UM10204)
I2C_MODES = {
  "standard": (13, 26, 24, 282, 240),
  "fast": (5, 18, 14, 78, 36),
}


async def scn_i2c(rig, mode="standard"):
  div, lo, hi, min_low, min_high = I2C_MODES[mode]
  slave = I2cSlave(0x50, [0xA5, 0x5A])
  I2cBus(rig, slave)
  await rig.owner(7, 0, 0)  # uio[0] = SDA <- logical 0
  await rig.owner(8, 0, 1)  # uio[1] = SCL <- logical 1
  await rig.insel(0, 0, 5)  # logical input 0 <- uio_in[0]
  await rig.engine_cfg(0, div, SHIFTCFG_I2C)
  await rig.load(0, i2c_master_prog(lo, hi))
  cmds = [
    i2c_cmd(I2C_START), i2c_cmd(I2C_SEND, 0xA0), i2c_cmd(I2C_SEND, 0x12), i2c_cmd(I2C_SEND, 0x34),
    i2c_cmd(I2C_START), i2c_cmd(I2C_SEND, 0xA1), i2c_cmd(I2C_RECV, ack=1), i2c_cmd(I2C_RECV, ack=0),
    i2c_cmd(I2C_STOP),
    i2c_cmd(I2C_START), i2c_cmd(I2C_SEND, 0xA2), i2c_cmd(I2C_STOP),
  ]
  await rig.start(0)
  got = []
  for c in cmds:
    while (await rig.levels())["tx0"] >= rig.fifo_depth:
      await rig.cycle(100)
      got += await rig.rx_drain(0)
    await rig.tx_put(0, c)
  await rig.run_until(lambda: slave.log[-3:] == ["S", ("A", 0x51, "W", 0), "P"], 100 * div * (lo + hi))
  await rig.cycle(200)
  got += await rig.rx_drain(0)
  expected_log = [
    "S", ("A", 0x50, "W", 1), ("W", 0x12, 1), ("W", 0x34, 1),
    "S", ("A", 0x50, "R", 1), ("R", 0xA5, 1), ("R", 0x5A, 0), "P",
    "S", ("A", 0x51, "W", 0), "P",
  ]
  assert slave.log == expected_log, slave.log
  assert got == [0, 0, 0, 0, 0xA5, 0x5A, 1], got
  assert min(slave.low_widths) >= min_low, (min(slave.low_widths), min_low)
  assert min(slave.high_widths) >= min_high, (min(slave.high_widths), min_high)
  assert min(slave.periods) >= min_low + min_high
  return {"log": slave.log, "rx": got}


# ---- Lanes: configuration, CRC, USB low speed, Manchester -------------------------------------

LANE_TIMER, LANE_SYNC, LANE_LCTCFG, LANE_OUTMAP, LANE_CRCPOLY, LANE_CRCW, LANE_LSRCFG = (
  0x00, 0x04, 0x08, 0x0C, 0x10, 0x14, 0x18)
SYNC_NONE, SYNC_HARD, SYNC_BOUNDED = 0, 1, 2
EDGE_RISING, EDGE_FALLING, EDGE_EITHER = 0, 1, 2


def entry(next_state, out_sym, adv, cnt_op=0, event=0):
  return lct.entry(next_state, out_sym, adv, cnt_op, event)


async def lane_setup(rig, e, table, outmap, p, s=0, sync=(SYNC_NONE, EDGE_RISING, 1), sel1=0, sel2=0,
                     k=0, pin_a=0, pin_b=1, lsr_t=32, lsb_first=True, attach=False, crc=None):
  """Program one lane while its engine is halted. outmap: out_sym -> (A, B), always driven."""
  await rig.write(0x2000 + 0x1000 * e, table)
  await rig.lane_cfg(e, LANE_TIMER, p | (s << 16))
  await rig.lane_cfg(e, LANE_SYNC, sync[0] | (sync[1] << 2) | (sync[2] << 4))
  await rig.lane_cfg(e, LANE_LCTCFG, pin_a | (pin_b << 4) | (sel1 << 8) | (sel2 << 10) | (k << 16))
  om = 0
  for sym, (a, b) in enumerate(outmap):
    om |= (4 | (b << 1) | a) << (3 * sym)
  await rig.lane_cfg(e, LANE_OUTMAP, om)
  await rig.lane_cfg(e, LANE_LSRCFG, (lsr_t & 31) | ((0 if lsb_first else 1) << 5) | (int(attach) << 6))
  if crc:
    await rig.lane_cfg(e, LANE_CRCPOLY, crc[0])
    await rig.lane_cfg(e, LANE_CRCW, crc[1])


def bits_lsb_first(data):
  return [(byte >> i) & 1 for byte in data for i in range(8)]


def crc_reference(bits, width, poly, init):
  """Textbook MSB-first CRC register (spec R27), independent of the lane code."""
  reg, top, mask = init, 1 << (width - 1), (1 << width) - 1
  for b in bits:
    fb = b ^ (1 if reg & top else 0)
    reg = (reg << 1) & mask
    if fb:
      reg ^= poly
  return reg


CRC_CASES = {
  "crc5_usb": (5, 0x05, 0x1F, 11),
  "crc15_can": (15, 0x4599, 0x0000, 15),
  "crc16_usb": (16, 0x8005, 0xFFFF, 32),
  "crc32_ethernet": (32, 0x04C11DB7, 0xFFFFFFFF, 32),
  "crc8": (8, 0x07, 0x00, 8),
  "crc1_parity": (1, 0x01, 0x00, 32),
}


def crc_prog(p_cycles):
  p = Prog()
  p.pull()
  p.mov("crc", "none", "osr")
  p.pull()
  p.mov("lsr", "none", "osr")
  p.lane("crcon")
  p.lane("tx")
  p.wait(1, "lane", isa.LANE_FLAGS["lsr_empty"])
  p.set("x", 0, delay=19)
  p.lane("disable")
  p.mov("isr", "none", "crc")
  p.push()
  p.label("end").jmp("always", "end")
  return p.words()


async def scn_crc(rig, case, data=0xC3A5F00F):
  width, poly, init, nbits = CRC_CASES[case]
  code = lct.nrz()
  await lane_setup(rig, 0, code.tx.table, code.outmap, p=4, lsr_t=nbits, crc=(poly, width))
  await rig.load(0, crc_prog(4))
  await rig.engine_cfg(0, 2)
  await rig.tx_put(0, init)
  await rig.tx_put(0, data)
  await rig.start(0)
  await rig.run_until(lambda: False if rig.t < 3000 else True, 4000)
  words = await rig.rx_drain(0)
  want = crc_reference(bits_lsb_first(data.to_bytes(4, "little"))[:nbits], width, poly, init)
  assert words == [want], (case, [hex(w) for w in words], hex(want))
  return {"crc": words}


def usb_crc16(data):
  """USB CRC16 as the specification gives it (reflected, init 0xFFFF, inverted), sent low byte first."""
  crc = 0xFFFF
  for b in data:
    crc ^= b
    for _ in range(8):
      crc = (crc >> 1) ^ 0xA001 if crc & 1 else crc >> 1
  return crc ^ 0xFFFF


def usb_crc5(value11):
  crc = 0x1F
  for i in range(11):
    bit = (value11 >> i) & 1
    crc = (crc >> 1) ^ 0x14 if (crc & 1) ^ bit else crc >> 1
  return crc ^ 0x1F


USB_J, USB_K, USB_SE0 = (0, 1), (1, 0), (0, 0)  # (D+, D-) as the lane's A and B pins


def usb_line_symbols(data):
  """Independent transmitter: bits LSB first, a 0 after six 1s, NRZI (0 toggles), then EOP."""
  bits = [(b >> i) & 1 for b in data for i in range(8)]
  stuffed, ones = [], 0
  for b in bits:
    stuffed.append(b)
    ones = ones + 1 if b else 0
    if ones == 6:
      stuffed.append(0)
      ones = 0
  level, syms = 0, []
  for b in stuffed:
    if b == 0:
      level ^= 1
    syms.append(USB_K if level else USB_J)
  return syms + [USB_SE0, USB_SE0, USB_J]


def usb_decode(trace, bit_cycles, pad_a=0, pad_b=1):
  """Independent receiver on the uio_out/uio_oe trace: samples mid-bit from the first driven cycle,
  NRZI-decodes, drops stuff bits, stops at SE0. Returns (bytes, bits left over, se0 cycles, j after)."""
  def state(i):
    _, out, oe = trace[i]
    if not (oe >> pad_a) & 1 or not (oe >> pad_b) & 1:
      return None
    return ((out >> pad_a) & 1, (out >> pad_b) & 1)
  t0 = next(i for i in range(len(trace)) if state(i) is not None)
  bits, prev, ones, k = [], USB_J, 0, 1
  while True:
    i = t0 + k * bit_cycles + bit_cycles // 2
    s = state(i)
    assert s is not None, "line released before EOP at cycle %d" % i
    if s == USB_SE0:
      eop = i
      break
    b = 1 if s == prev else 0
    prev = s
    k += 1
    if ones == 6:
      assert b == 0, "stuff bit missing at cycle %d" % i
      ones = 0
      continue
    ones = ones + 1 if b else 0
    bits.append(b)
  se0 = 0
  i = eop
  while state(i - 1) == USB_SE0:
    i -= 1
  while state(i) == USB_SE0:
    se0 += 1
    i += 1
  j = 0
  while i < len(trace) and state(i) == USB_J:
    j += 1
    i += 1
  data = [sum(bits[8 * n + m] << m for m in range(8)) for n in range(len(bits) // 8)]
  return data, len(bits) % 8, se0, j


USB_P = 40  # clocks per bit: 1.5 Mbit/s at 60 MHz


def usb_tx_prog(p):
  """DATA packet from the TX FIFO: the first word is the number of data words, then the words (four
  bytes each, low byte first). The lane
  sends sync and PID, then the data with the CRC unit on, then the CRC16 the chip computed, then
  the engine drives EOP (SE0 SE0 J) on the released pads. LSR threshold 8: one byte per load."""
  prog = Prog()

  def load_byte(imm):
    prog.set("x", imm)
    prog.mov("osr", "none", "x")
    prog.mov("lsr", "none", "osr")

  def wait_empty():
    prog.wait(1, "lane", isa.LANE_FLAGS["lsr_empty"])

  prog.pull()
  prog.out("y", 32)
  prog.add("y", -1)
  load_byte(0x80)
  prog.lane("tx")
  wait_empty()
  load_byte(0xC3)
  wait_empty()
  prog.set("x", 0xFFFF)
  prog.mov("crc", "none", "x")
  prog.lane("crcon")
  prog.label("data").pull()
  for k in range(4):
    prog.mov("lsr", "none", "osr")
    wait_empty()
    if k < 3:
      prog.out("null", 8)
  prog.jmp("y--", "data")
  prog.lane("crcoff")
  prog.mov("osr", "reverse", "crc")
  prog.out("null", 16)
  prog.out("x", 16)
  prog.mov("osr", "invert", "x")
  prog.mov("lsr", "none", "osr")
  wait_empty()
  prog.out("null", 8)
  prog.mov("lsr", "none", "osr")
  wait_empty()
  prog.set("x", 0, delay=p // 2 - 2)
  prog.lane("disable")
  prog.set("pindirs", 0b11)
  prog.set("pins", 0b00, delay=31)
  prog.set("pins", 0b00, delay=p - 34)
  prog.set("pins", 0b10, delay=p // 2 - 1)
  prog.set("pindirs", 0)
  prog.label("end").jmp("always", "end")
  return prog.words()


USB_OUTMAP = [USB_J, USB_K, USB_SE0, USB_SE0]


async def scn_usb_tx(rig, payload=(0x00, 0xFF, 0xFF, 0x7E, 0x01, 0x80, 0xFC, 0x55)):
  code = lct.usb_nrzi()
  await rig.owner(7, 0, 0)
  await rig.owner(8, 0, 1)
  await lane_setup(rig, 0, code.tx.table, USB_OUTMAP, p=USB_P, sel1=lct.SEL_HIT, k=6, lsr_t=8, crc=(0x8005, 16))
  await rig.engine_cfg(0, 2)
  await rig.load(0, usb_tx_prog(USB_P))
  assert len(payload) % 4 == 0
  words = [int.from_bytes(bytes(payload[i:i + 4]), "little") for i in range(0, len(payload), 4)]
  await rig.tx_put(0, len(payload) // 4)
  early = min(len(words), rig.fifo_depth - 1)
  for w in words[:early]:
    await rig.tx_put(0, w)
  await rig.start(0)
  for w in words[early:]:
    await rig.tx_put_when_space(0, w)
  await rig.run_until(lambda: rig.t > 40 and rig.uio_oe == 0 and len(rig.trace) > 0
                      and any(o for _, _, o in rig.trace), 200 * USB_P * (len(payload) + 6))
  await rig.cycle(USB_P * 3)
  data, extra, se0, j = usb_decode(rig.trace, USB_P)
  crc = usb_crc16(payload)
  want = [0x80, 0xC3] + list(payload) + [crc & 0xFF, crc >> 8]
  assert data == want, ([hex(b) for b in data], [hex(b) for b in want])
  assert extra == 0, extra
  assert 2 * USB_P - 6 <= se0 <= 2 * USB_P + 6, se0
  assert USB_P - 6 <= j <= USB_P + 6, j
  return {"packet": data, "se0": se0, "j": j}


class UsbSource:
  """Drives a packet (independent encoder) onto uio_in[0] (D+) and uio_in[1] (D-)."""

  def __init__(self, rig, data, bit_cycles, offset=0):
    self.syms, self.bit_cycles, self.t0 = usb_line_symbols(data), bit_cycles, None
    self.offset = offset
    self.set(rig, USB_J)
    rig.devices.append(self)

  def set(self, rig, sym):
    rig.drive_uio(0, sym[0])
    rig.drive_uio(1, sym[1])

  def begin(self, rig):
    self.t0 = rig.t

  def step(self, rig):
    if self.t0 is None:
      return
    k = int((rig.t - self.t0 - self.offset) // self.bit_cycles)
    self.set(rig, self.syms[k] if 0 <= k < len(self.syms) else USB_J)


USB_HUNT = 2


def usb_rx_table():
  """NRZI receive with unstuffing. State = previous line level, or USB_HUNT before the first
  transition out of idle, which is the first bit (a 0) of the sync byte."""
  t = [0] * 128
  for sel1 in (0, 1):
    t[lct.index(USB_HUNT, 0, sel1, 0)] = entry(USB_HUNT, 0, 0, 2)
    t[lct.index(USB_HUNT, 0, sel1, 1)] = entry(1, 0, 1, 2)
  for level in (0, 1):
    for a in (0, 1):
      t[lct.index(level, 0, 1, a)] = entry(a, 0, 0, 2)  # stuff bit: drop
      t[lct.index(level, 0, 0, a)] = entry(level, 1, 1, 1) if a == level else entry(a, 0, 1, 2)
  return t


async def scn_usb_rx(rig, payload=(0x00, 0xFF, 0xFF, 0x7E, 0x01, 0x80, 0xFC, 0x55)):
  crc = usb_crc16(payload)
  packet = [0x80, 0xC3] + list(payload) + [crc & 0xFF, crc >> 8]
  await rig.insel(1, 0, 5)  # engine 1 logical input 0 <- uio_in[0]
  await rig.insel(1, 1, 6)
  await lane_setup(rig, 1, usb_rx_table(), USB_OUTMAP, p=USB_P, s=USB_P // 2,
                   sync=(SYNC_HARD, EDGE_EITHER, 1), sel1=lct.SEL_HIT, k=6, lsr_t=32, attach=True)
  await rig.engine_cfg(1, 2)
  prog = Prog()
  prog.lane("state", USB_HUNT)
  prog.lane("rx")
  prog.label("end").jmp("always", "end")
  await rig.load(1, prog.words())
  src = UsbSource(rig, packet, USB_P)
  await rig.start(1)
  await rig.cycle(100)
  src.begin(rig)
  got = []
  while len(got) < len(packet):
    await rig.cycle(USB_P * 4)
    for w in await rig.rx_drain(1):
      got += list(w.to_bytes(4, "little"))
  await rig.halt(1)
  assert await rig.err() == 0
  assert got[:len(packet)] == packet, ([hex(b) for b in got], [hex(b) for b in packet])
  return {"packet": got[:len(packet)]}


# ---- Manchester (IEEE 802.3 style) ---------------------------------------------------------------

def manchester_tx_prog():
  p = Prog()
  p.lane("tx")
  p.wait(1, "lane", isa.LANE_FLAGS["underrun"])
  p.lane("disable")
  p.label("end").jmp("always", "end")
  return p.words()


def manchester_decode(trace, p, nbits, uio_bit=0):
  """Independent decoder: half-symbol k is sampled mid-way, k = 0 being the idle symbol before
  the first step. Each bit is a complementary pair; the bit is the second half (a 1 rises)."""
  def level(i):
    _, out, oe = trace[i]
    assert (oe >> uio_bit) & 1, "pad released at cycle %d" % i
    return (out >> uio_bit) & 1
  t0 = next(i for i in range(len(trace)) if (trace[i][2] >> uio_bit) & 1)
  bits = []
  for n in range(nbits):
    first = level(t0 + p * (1 + 2 * n) + p // 2)
    second = level(t0 + p * (2 + 2 * n) + p // 2)
    assert first != second, "no mid-bit transition in bit %d" % n
    bits.append(second)
  return [sum(bits[8 * i + m] << m for m in range(8)) for i in range(nbits // 8)]


async def scn_manchester_tx(rig, p=3, payload=(0xDE, 0xAD, 0xBE, 0xEF)):
  """Preamble, SFD, payload, and an Ethernet FCS (zlib.crc32) as one Manchester frame. p clocks
  per half bit: p = 3 is 10 Mbit/s at 60 MHz."""
  import zlib
  code = lct.manchester()
  fcs = zlib.crc32(bytes(payload))
  frame = [0x55] * 7 + [0xD5] + list(payload) + [(fcs >> (8 * i)) & 0xFF for i in range(4)]
  await rig.owner(7, 0, 0)
  await lane_setup(rig, 0, code.tx.table, code.outmap, p=p, lsr_t=32, attach=True)
  await rig.engine_cfg(0, 1)
  await rig.load(0, manchester_tx_prog())
  frame_words = [int.from_bytes(bytes(frame[i:i + 4]), "little") for i in range(0, len(frame), 4)]
  assert len(frame) % 4 == 0
  depth = rig.fifo_depth
  for w in frame_words[:depth]:
    await rig.tx_put(0, w)
  await rig.start(0)
  t_start = rig.t
  # Word k is popped at t_start + 64 p k; the host sends it once word k - depth has left the FIFO.
  for k in range(depth, len(frame_words)):
    await rig.cycle(max(0, t_start + 64 * p * (k - depth) + 100 - rig.t))
    await rig.tx_put(0, frame_words[k])
  await rig.run_until(lambda: any(o for _, _, o in rig.trace) and rig.uio_oe == 0, 40 * p * len(frame))
  got = manchester_decode(rig.trace, p, 8 * len(frame))
  assert got == frame, ([hex(b) for b in got], [hex(b) for b in frame])
  assert zlib.crc32(bytes(got[8:-4])) == int.from_bytes(bytes(got[-4:]), "little")
  assert await rig.err() == 0
  return {"frame": got}


# ---- Crossbar, host interface, engine-to-engine ---------------------------------------------------

XB_OWNERS = {  # pad -> (engine, logical pin); pads 5 and 11 stay unowned; pads 1 and 9 fan out one pin
  0: (0, 1), 1: (0, 2), 2: (1, 3), 3: (0, 4), 4: (1, 5), 6: (1, 7), 7: (0, 0), 8: (1, 1), 9: (0, 2),
  10: (1, 2), 12: (0, 6), 13: (1, 0), 14: (0, 7),
}
XB_OUTS = {0: 0xC9, 1: 0x3A}
XB_OES = {0: 0x6B, 1: 0xD2}


async def scn_crossbar_outputs(rig):
  for pad, (e, lp) in XB_OWNERS.items():
    await rig.owner(pad, e, lp)
  for e in (0, 1):
    prog = Prog()
    prog.set("pins", XB_OUTS[e])
    prog.set("pindirs", XB_OES[e])
    prog.label("end").jmp("always", "end")
    await rig.load(e, prog.words())
  await rig.start(0)
  await rig.start(1)
  await rig.cycle(40)
  uo = uio = oe = 0
  for pad in range(15):
    e, lp = XB_OWNERS.get(pad, (None, None))
    if e is None:
      continue
    val = (XB_OUTS[e] >> lp) & 1
    en = (XB_OES[e] >> lp) & 1
    if pad <= 6:
      uo |= val << pad
    else:
      uio |= val << (pad - 7)
      oe |= en << (pad - 7)
  assert (rig.uo, rig.uio_out, rig.uio_oe) == (uo, uio, oe), (hex(rig.uo), hex(rig.uio_out), hex(rig.uio_oe))
  return {"uo": rig.uo, "uio_out": rig.uio_out, "uio_oe": rig.uio_oe}


XB_INSEL = {0: [0, 1, 2, 3, 4, 5, 6, 7], 1: [12, 11, 10, 9, 8, 7, 6, 5]}


async def scn_crossbar_inputs(rig, patterns=(0x0000, 0x1FFF, 0x0AAA, 0x1555, 0x0123, 0x1ED4)):
  """Each logical input of each engine reads its selected pad: 13 pads, ui_in[3..7] then uio_in[0..7]."""
  for e in (0, 1):
    for lp, pad in enumerate(XB_INSEL[e]):
      await rig.insel(e, lp, pad)
    prog = Prog()
    prog.in_("pins", 8)
    prog.push()
    prog.label("end").jmp("always", "end")
    await rig.load(e, prog.words())
  got = []
  for pat in patterns:
    rig.ui = (pat & 0x1F) << 3
    rig.uio_in = (pat >> 5) & 0xFF
    await rig.cycle(4)
    for e in (0, 1):
      await rig.write(0x4004 + 0x100 * e, [0])
      await rig.start(e)
    await rig.cycle(20)
    for e in (0, 1):
      await rig.halt(e)
    for e in (0, 1):
      words = await rig.rx_drain(e)
      assert len(words) == 1, words
      want = sum(((pat >> pad) & 1) << lp for lp, pad in enumerate(XB_INSEL[e]))
      assert words[0] >> 24 == want, (e, hex(pat), hex(words[0]), hex(want))
      got.append(words[0] >> 24)
  return {"inputs": got}


async def scn_host_errors(rig):
  """Each sticky error is raised by its cause, reads back alone, and clears (spec R7-R9)."""
  async def expect(name, bit):
    err = await rig.err()
    assert err == 1 << bit, (name, hex(err))
    assert (await rig.status()) & 8, name  # STATUS[3]: any sticky error
    await rig.write(0x8004, [err])
    assert await rig.err() == 0, name
    assert not (await rig.status()) & 8, name

  spin = Prog()
  spin.label("top").jmp("always", "top")
  await rig.load(0, spin.words())
  assert await rig.err() == 0
  assert await rig.rx_pop(0) == 0
  await expect("rx_underflow", 8)
  for w in range(rig.fifo_depth + 1):
    await rig.tx_put(0, 0x100 + w)
  assert (await rig.levels())["tx0"] == rig.fifo_depth
  await expect("tx_overflow", 7)
  await rig.write(0x4008, [0])
  await expect("bad_div", 4)
  await rig.lane_cfg(0, LANE_TIMER, 0)
  await expect("lane_cfg", 5)
  await rig.write(0x4000, [3])
  await expect("cfg_err (CTRL with two bits)", 2)
  await rig.write(0x4000, [1])
  await rig.cycle(10)
  await rig.write(0x0000, [0x12345678])
  await expect("imem_wr_run", 0)
  await rig.write(0x2000, [1])
  await expect("lct_wr_run", 1)
  await rig.write(0x4008, [3])
  await expect("cfg_err (DIV while running)", 2)
  assert await rig.read(0x0000) == [0]  # R8: instruction memory reads 0 while running
  await rig.halt(0)
  await rig.cycle(4)
  bad = Prog()
  bad.set("x", 1)
  words = bad.words() + [11 << 27]
  await rig.load(0, words)
  await rig.write(0x4004, [0])
  await rig.start(0)
  await rig.cycle(10)
  await rig.halt(0)
  await expect("illegal_instr", 3)
  over = Prog()
  for _ in range(5):
    over.push(block=False)
  over.label("end").jmp("always", "end")
  await rig.load(0, over.words())
  await rig.write(0x4004, [0])
  await rig.start(0)
  await rig.cycle(20)
  await rig.halt(0)
  await expect("rx_overflow", 6)
  return {"checked": 7}


async def scn_uart_bridge(rig, b=8, rx_div=5, tx_div=40, data=(0x11, 0xA5, 0x5A, 0xFF, 0x00, 0x81)):
  """Engine 0 receives UART at 40 clocks per bit and PUSHes each byte to engine 1, which sends it
  at 320 clocks per bit. The slower sender fills the 4-word FIFO, so the last PUSH blocks until a
  word is sent; nothing is dropped."""
  rx_cycles, tx_cycles = b * rx_div, b * tx_div
  sink = UartSink(rig, 0, tx_cycles)
  await rig.insel(0, 0, 0)
  await rig.owner(0, 1, 0)
  await rig.engine_cfg(0, rx_div, 0)
  await rig.engine_cfg(1, tx_div, 0)
  await rig.load(0, uart_rx_prog(b, other=True))
  await rig.load(1, uart_tx_prog(b, discard=24))
  src = UartSource(rig, 3, rx_cycles, data, gap_bits=1)
  await rig.start(1)
  await rig.start(0)
  src.begin(rig)
  await rig.run_until(lambda: len(sink.bytes) == len(data), 12 * tx_cycles * len(data))
  assert sink.bytes == list(data), sink.bytes
  assert sink.framing_errors == 0
  assert await rig.err() == 0
  return {"bytes": sink.bytes}


async def scn_irq_handshake(rig, rounds=3):
  """Two engines alternate through IRQ flags; pads show the order: A up, B up, A down, B down."""
  await rig.owner(0, 0, 0)
  await rig.owner(1, 1, 0)
  p0 = Prog()
  p0.label("top").set("pins", 1)
  p0.irq("wait", 0)
  p0.set("pins", 0)
  p0.irq("wait", 1)
  p0.jmp("always", "top")
  p1 = Prog()
  p1.label("top").wait(1, "irq", 0)
  p1.set("pins", 1)
  p1.irq("clear", 0)
  p1.wait(1, "irq", 1)
  p1.set("pins", 0)
  p1.irq("clear", 1)
  p1.jmp("always", "top")
  await rig.load(0, p0.words())
  await rig.load(1, p1.words())
  await rig.start(1)
  await rig.start(0)
  await rig.cycle(400)
  events, prev = [], (0, 0)
  for uo, _, _ in rig.trace:
    cur = (uo & 1, (uo >> 1) & 1)
    for i, name in enumerate("AB"):
      if cur[i] != prev[i]:
        events.append(name + ("+" if cur[i] else "-"))
    prev = cur
  want = (["A+", "B+", "A-", "B-"] * (len(events) // 4 + 1))[:len(events)]
  assert len(events) >= 4 * rounds and events == want, events
  return {"events": events[:4 * rounds]}


# ---- Instruction set -------------------------------------------------------------------------

def bit_reverse32(v):
  return int("{:032b}".format(v)[::-1], 2)


async def scn_isa(rig, word=0x89ABCDEF):
  """One program touching the ALU moves, shifts, every jump condition, wait with timeout, OUT pc,
  side-set and delay. Each result is pushed to the host; expected values are computed here."""
  M32 = 0xFFFFFFFF
  p = Prog()
  exp = []

  def push_reg(reg, value):
    p.mov("isr", "none", reg)
    p.push()
    exp.append(value & M32)

  def jump_marker(name, cond, taken, pin=0):
    p.jmp(cond, name + "_t", pin=pin)
    p.set("x", 2)
    p.jmp("always", name + "_p")
    p.label(name + "_t").set("x", 1)
    p.label(name + "_p")
    push_reg("x", 1 if taken else 2)

  p.pull()
  p.mov("x", "none", "osr")
  push_reg("x", word)
  p.mov("isr", "invert", "x")
  p.push()
  exp.append(~word & M32)
  p.mov("isr", "reverse", "x")
  p.push()
  exp.append(bit_reverse32(word))
  p.out("x", 8)
  push_reg("x", word & 0xFF)
  p.out("y", 12)
  push_reg("y", (word >> 8) & 0xFFF)
  p.set("x", 1000)
  p.set("y", 0)
  p.label("count").add("y", 7)
  p.jmp("x--", "count")
  push_reg("y", 7 * 1001)
  p.set("x", 0)
  jump_marker("jz", "!x", True)
  p.set("x", 3)
  jump_marker("jnz", "!x", False)
  p.set("y", 0)
  jump_marker("jy", "y--", False)
  push_reg("y", M32)
  p.set("y", 2)
  jump_marker("jy2", "y--", True)
  push_reg("y", 1)
  p.set("x", 5)
  p.set("y", 6)
  jump_marker("jne", "x!=y", True)
  p.set("x", 5)
  p.set("y", 5)
  jump_marker("jeq", "x!=y", False)
  jump_marker("jpin1", "pin", True, pin=0)
  jump_marker("jpin0", "pin", False, pin=1)
  jump_marker("josre", "!osre", True)
  p.set("t", 3)
  p.wait(1, "pin", 1, tmo=True)
  jump_marker("jto", "to", True)
  p.wait(0, "pin", 1, tmo=True)
  jump_marker("jto2", "to", False)
  p.set("x", 0xAB)
  p.in_("x", 8)
  p.in_("null", 8)
  p.set("y", 0xCD)
  p.in_("y", 8)
  p.in_("null", 8)
  p.mov("x", "none", "isr")
  p.push()
  exp.append(0x00CD00AB)
  p.set("x", 0, delay=7, side=(1, 1))
  p.set("x", 0, delay=3, side=(0, 0))
  p.pull()
  p.out("pc", 8)
  p.set("x", 99)
  push_reg("x", 99)
  want_skipped = len(exp) - 1
  exp.pop()
  p.label("tgt").set("x", 3)
  push_reg("x", 3)
  p.label("end").jmp("always", "end")
  words = p.words()
  want_pc = p.labels["tgt"]

  await rig.owner(0, 0, 0)
  await rig.owner(1, 0, 1)
  await rig.insel(0, 0, 0)  # logical input 0 <- ui_in[3], driven high
  await rig.insel(0, 1, 1)  # logical input 1 <- ui_in[4], driven low
  rig.drive_ui(3, 1)
  await rig.engine_cfg(0, 3)
  await rig.load(0, words)
  await rig.tx_put(0, word)
  await rig.tx_put(0, want_pc)
  await rig.start(0)
  got = []
  for _ in range(200):
    await rig.cycle(60)
    got += await rig.rx_drain(0)
    if len(got) >= len(exp):
      break
  assert got == exp, [(i, hex(a), hex(b)) for i, (a, b) in enumerate(zip(got, exp)) if a != b] or (len(got), len(exp))
  sides = [(uo & 3) for uo, _, _ in rig.trace]
  assert 3 in sides and sides[-1] == 0, "side-set did not drive and release both pins"
  assert await rig.err() == 0
  return {"results": got}


# ---- FIFO ownership (R16, R19) ----------------------------------------------------------------

async def scn_fifo_own(rig):
  """A lane attached to a FIFO is its only user: the engine's PULL, PUSH, autopull and autopush
  against that FIFO do nothing and set fifo_own (ERR bit 10), without stalling."""
  code = lct.nrz()
  await lane_setup(rig, 0, code.tx.table, code.outmap, p=40, lsr_t=32, attach=True)
  await lane_setup(rig, 1, code.rx.table, code.outmap, p=40, s=20, lsr_t=32, attach=True)
  await rig.engine_cfg(0, 2)
  await rig.engine_cfg(1, 2)
  errs = []

  async def run_case(e, prog, shiftcfg=0):
    await rig.halt(e)
    await rig.engine_cfg(e, 2, shiftcfg)
    await rig.load(e, prog.words())
    await rig.write(0x4004 + 0x100 * e, [0])
    await rig.start(e)
    await rig.cycle(300)
    err = await rig.err()
    await rig.write(0x8004, [err])
    errs.append(err)
    assert err == 1 << 10, (e, hex(err))

  spin = lambda p: p.label("end").jmp("always", "end")
  p = Prog()
  p.lane("tx")
  p.pull()
  spin(p)
  await run_case(0, p)
  p = Prog()
  p.lane("rx")
  p.push()
  spin(p)
  await run_case(1, p)
  await rig.halt(1)
  p = Prog()
  p.lane("tx")
  p.out("null", 8)
  spin(p)
  await run_case(0, p, shiftcfg=8 | (1 << 6))
  p = Prog()
  p.lane("rx")
  p.in_("null", 32)
  spin(p)
  await run_case(1, p, shiftcfg=(1 << 14))
  return {"errs": errs}


# ---- Lane loopback of the line-code library -----------------------------------------------------

class PadLoopback:
  """Wires uio_out (where driven) back to uio_in for the given bits, as a jumper on the board would."""

  def __init__(self, rig, bits=(0, 1)):
    self.bits = bits
    rig.devices.append(self)

  def step(self, rig):
    for b in self.bits:
      rig.drive_uio(b, (rig.uio_out >> b) & 1 if (rig.uio_oe >> b) & 1 else 0)


async def scn_lane_loopback(rig, name, p=8, rx_delay=None, words=(0xA5C3F00F, 0x12345678, 0xFFFFFFFF, 0x00000000)):
  """Lane 0 sends the words through the code's TX table onto uio[0] and uio[1]; lane 1 decodes
  them with the RX table. Engine 0 raises IRQ 0 when it enables TX, and engine 1 enables RX
  rx_delay ticks later, so the first strobe lands in the first symbol whatever the host timing."""
  code = next(make() for make in lct.LIBRARY if make().name == name)
  if rx_delay is None:
    rx_delay = p - 2
  PadLoopback(rig)
  await rig.owner(7, 0, 0)
  await rig.owner(8, 0, 1)
  await rig.insel(1, 0, 5)
  await rig.insel(1, 1, 6)
  tx_sel1, tx_sel2 = code.tx.sels
  rx_sel1, rx_sel2 = code.rx.sels
  await lane_setup(rig, 0, code.tx.table, code.outmap, p=p, sel1=tx_sel1, sel2=tx_sel2,
                   k=code.tx.k, lsr_t=32, attach=True)
  await lane_setup(rig, 1, code.rx.table, code.outmap, p=p, s=p // 2,
                   sync=(SYNC_HARD, EDGE_EITHER, 1), sel1=rx_sel1, sel2=rx_sel2, k=code.rx.k, lsr_t=32, attach=True)
  await rig.engine_cfg(0, 1)
  await rig.engine_cfg(1, 1)
  tx = Prog()
  tx.lane("state", code.tx.start)
  tx.lane("tx")
  tx.irq("set", 0)
  tx.wait(1, "lane", isa.LANE_FLAGS["underrun"])
  tx.lane("disable")
  tx.label("end").jmp("always", "end")
  rx = Prog()
  rx.lane("state", code.rx.start)
  rx.wait(1, "irq", 0)
  rx.set("x", 0, delay=rx_delay)
  rx.lane("rx")
  rx.label("end").jmp("always", "end")
  await rig.load(0, tx.words())
  await rig.load(1, rx.words())
  words = words[:rig.fifo_depth]
  for w in words:
    await rig.tx_put(0, w)
  await rig.start(1)
  await rig.start(0)
  got = []
  for _ in range(100):
    await rig.cycle(p * 8)
    got += await rig.rx_drain(1)
    if len(got) >= len(words):
      break
  assert got[:len(words)] == list(words), (name, [hex(w) for w in got], [hex(w) for w in words])
  return {"decoded": got[:len(words)]}


# ---- RX resynchronization (R22) ---------------------------------------------------------------

async def scn_resync(rig, p=8, mode=SYNC_HARD, edge=EDGE_EITHER, sjw=1, ppm=0, offset=0,
                     payload=(0x00, 0xFF, 0xFF, 0x7E, 0x01, 0x80, 0xFC, 0x55)):
  """A USB packet whose bit period differs from the lane's P by ppm parts per million, starting
  offset clocks after the first idle sample. Returns whether the lane decoded it exactly."""
  crc = usb_crc16(payload)
  packet = [0x80, 0xC3] + list(payload) + [crc & 0xFF, crc >> 8]
  await rig.insel(1, 0, 5)
  await rig.insel(1, 1, 6)
  await lane_setup(rig, 1, usb_rx_table(), USB_OUTMAP, p=p, s=p // 2, sync=(mode, edge, sjw),
                   sel1=lct.SEL_HIT, k=6, lsr_t=32, attach=True)
  await rig.engine_cfg(1, 2)
  prog = Prog()
  prog.lane("state", USB_HUNT)
  prog.lane("rx")
  prog.label("end").jmp("always", "end")
  await rig.load(1, prog.words())
  src = UsbSource(rig, packet, p * (1 + ppm / 1e6), offset)
  await rig.start(1)
  await rig.cycle(100)
  src.begin(rig)
  got = []
  for _ in range(40):
    await rig.cycle(p * 40)
    for w in await rig.rx_drain(1):
      got += list(w.to_bytes(4, "little"))
    if len(got) >= len(packet):
      break
  await rig.halt(1)
  return {"ok": got[:len(packet)] == packet}


# (mode, edge, sjw, p, ppm) cases with their expected outcome: every case where the line keeps
# edges within the receiver's tolerance must decode; a free-running receiver must fail under drift;
# None (P of 1 or 2, where the strobe falls inside the input synchronizer's delay) has no expected
# outcome, but the RTL must reach the same outcome as the ISS.
RESYNC_CASES = [
  (SYNC_HARD, EDGE_EITHER, 1, 8, 0, True),
  (SYNC_HARD, EDGE_EITHER, 1, 8, 30000, True),
  (SYNC_HARD, EDGE_EITHER, 1, 8, -30000, True),
  (SYNC_HARD, EDGE_RISING, 1, 8, 0, True),
  (SYNC_HARD, EDGE_FALLING, 1, 8, 0, True),
  (SYNC_BOUNDED, EDGE_EITHER, 1, 8, 0, True),
  (SYNC_BOUNDED, EDGE_EITHER, 1, 8, 30000, True),
  (SYNC_BOUNDED, EDGE_EITHER, 2, 8, -30000, True),
  (SYNC_BOUNDED, EDGE_EITHER, 4, 8, 30000, True),
  (SYNC_HARD, EDGE_EITHER, 1, 4, 0, True),
  (SYNC_HARD, EDGE_EITHER, 1, 2, 0, None),
  (SYNC_HARD, EDGE_EITHER, 1, 1, 0, None),
  (SYNC_BOUNDED, EDGE_EITHER, 1, 2, 0, None),
  (SYNC_NONE, EDGE_EITHER, 1, 8, 0, True),
  (SYNC_NONE, EDGE_EITHER, 1, 8, 30000, False),
  (SYNC_NONE, EDGE_EITHER, 1, 8, -30000, False),
]


async def scn_resync_sweep(rig, offsets=(0, 1, 3, 4, 7)):
  results = {}
  for case in RESYNC_CASES:
    mode, edge, sjw, p, ppm, want = case
    for off in offsets:
      if off >= p:
        continue
      await rig.fresh()
      r = await scn_resync(rig, p=p, mode=mode, edge=edge, sjw=sjw, ppm=ppm, offset=off)
      key = (mode, edge, sjw, p, ppm, off)
      results[key] = r["ok"]
      assert want is None or r["ok"] == want, (key, r["ok"], want)
  return {"resync": sorted((str(k), v) for k, v in results.items())}


# ---- LCT state space (LctStates 8 or 16) ---------------------------------------------------------

RING_PATTERN = [1, 2, 3, 0, 3, 1, 2, 2, 1, 0, 3, 3, 2, 1, 0, 2]


async def scn_lct_ring(rig, p=8, rounds=3):
  """A table that walks every state (S = LctStates) and outputs a fixed symbol per state, with no
  data consumed. The pads must show the pattern repeating with period S, which reaches states 8-15
  when the chip has 16."""
  states = rig.lct_states
  table = [0] * 128
  for s in range(states):
    table[lct.index(s, 0, 0, 0)] = entry((s + 1) % states, RING_PATTERN[s], 0)
  await rig.owner(7, 0, 0)
  await rig.owner(8, 0, 1)
  await lane_setup(rig, 0, table, [(0, 0), (1, 0), (0, 1), (1, 1)], p=p, lsr_t=32)
  await rig.engine_cfg(0, 1)
  prog = Prog()
  prog.lane("tx")
  prog.label("end").jmp("always", "end")
  await rig.load(0, prog.words())
  await rig.start(0)
  await rig.cycle(p * (rounds * states + 3))
  uio = [(out & 3) for _, out, oe in rig.trace if oe & 3 == 3]
  t0 = next(i for i, (_, _, oe) in enumerate(rig.trace) if oe & 3 == 3)
  seen = []
  for k in range(1, rounds * states + 1):
    _, out, oe = rig.trace[t0 + p * k + p // 2]
    assert oe & 3 == 3
    seen.append(out & 3)
  want = [RING_PATTERN[(k - 1) % states] for k in range(1, rounds * states + 1)]
  assert seen == want, (seen, want)
  return {"ring": seen}
