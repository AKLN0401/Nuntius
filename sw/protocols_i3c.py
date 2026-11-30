"""MIPI I3C Basic, SDR mode, as firmware: the chip is the controller on a bus with one target.

Same structure as protocols.py: firmware, external device models, scenarios. Each scenario is
`async def name(rig)` and returns a dict of observables; the RTL test requires the same dict from the
ISS. The target model and the bus monitor are written from the specification, not from the firmware.

Source: MIPI I3C Basic Specification v1.1.1, SDR mode (section 5.1: START, Repeated START and STOP, the
open-drain address header and its ACK, the push-pull data byte with its T bit, SDR read data with
end-of-data and controller termination, table of SDR timing parameters) and the CCC table for SETDASA
(0x87). No copy of the specification is in the workspace: every rule and number below is recalled, not
checked, and the places where the recollection is weakest are marked "recalled".

Rules used.
- START is SDA falling while SCL is high, STOP is SDA rising while SCL is high; the controller always
  drives SCL push-pull. Data is sampled on the rising edge of SCL and changes while SCL is low.
- A transfer header is the 7-bit address and RnW, MSB first, driven by the controller in open drain
  (it pulls SDA low for 0 and releases it for 1, and never drives it high), then the ACK clock in which
  the target pulls SDA low. The broadcast address is 0x7E with RnW = 0.
- Data after an ACK is push-pull. A write byte is 8 bits, MSB first, then the T bit driven by the
  controller as odd parity: the nine bits hold an odd number of ones. In a read the target drives the
  8 bits and then T = 1 (more data) or T = 0 (end of data). With T = 1 the target drives the bit only
  while SCL is low and releases SDA when SCL rises, so the controller can end the read by pulling SDA low
  during SCL high of the T bit. That falling SDA with SCL high is the Repeated START (Sr). The controller
  then either lowers SCL and sends the next address header, or raises SDA while SCL is still high
  (STOP); no further Sr follows the pull-down. After T = 0 the next event is an Sr or STOP in the usual
  way. An SDR read has no parity bit.
- SETDASA (0x87, a direct CCC): START, 0x7E/W, 0x87 with its T bit, Repeated START, the target's static
  address with W (the target ACKs it only in this context), one byte whose bits 7:1 are the dynamic
  address (bit 0 sent as 0, recalled) with its T bit, STOP.
- Timing, SDR (recalled; ns): SCL low and SCL high at least 24 each (12.5 MHz maximum clock); SCL low at
  least 200 in the open-drain header (tLOW_OD); START to the first SCL fall (tCAS) at least 38.4; SCL
  high before the SDA fall of a Repeated START (tCBSr) and before the SDA rise of a STOP (tCBP) at least
  19.2; bus free after STOP before START (tAVAL) at least 1000; SDA stable before SCL rises. The "mixed
  bus" limit on SCL high in the header (41 ns, for I2C devices on the bus) is not modelled: the bus has
  only I3C targets.

Chip: DIV 1, one engine, 60 MHz clock (16.67 ns per tick). Push-pull SCL: 8 ticks low, 7 ticks high, 15
ticks = 250 ns = 4.00 MHz. Header and ACK clocks: 14 ticks low (233 ns), 6 ticks high (100 ns), 20
ticks = 333 ns = 3.00 MHz. Logical pin 0 is SDA and 1 is SCL (uio[0], uio[1]); pindirs bit 0 and 1
enable the drivers, so SDA is open drain by clearing its output and toggling its enable.
"""

from protocols import Prog

CLK_NS = 1000 / 60
PP_LOW, PP_HIGH = 8, 7
OD_LOW, OD_HIGH = 14, 6
SHIFTCFG_I3C = (1 << 5) | (1 << 13)  # OSR and ISR shift left

START, RESTART, STOP, SEND_OD, SEND_PP, RECV, STOP_HIGH, SCL_FALL = range(8)
ENDED = 0x200  # result word of a RECV issued after the read has ended

I3C_BROADCAST = 0x7E
CCC_SETDASA = 0x87
TARGET_STATIC = 0x32
TARGET_DYNAMIC = 0x09

T_DIG_L, T_DIG_H, T_LOW_OD, T_CAS, T_CBSR, T_CBP, T_AVAL = 24, 24, 200, 38.4, 19.2, 19.2, 1000


def t_bit(byte):
  """Odd parity: the nine bits (byte and T) hold an odd number of ones."""
  return 1 - bin(byte).count("1") % 2


def i3c_cmd(kind, byte=0, flag=0):
  """Command word: kind in bits 31:29, flag in bit 28 (SEND_PP: send the T bit inverted; RECV: end the
  read after this byte), byte in bits 27:20."""
  return (kind << 29) | (flag << 28) | (byte << 20)


def i3c_build(od_low=OD_LOW, od_high=OD_HIGH, pp_low=PP_LOW, pp_high=PP_HIGH):
  """Commands arrive as TX FIFO words (i3c_cmd). SEND_OD sends an address byte and pushes the ACK bit
  (0 = ACK). RECV pushes byte << 1 | T, or ENDED when an earlier byte of the transfer already ended
  the read. Register t is the "read ended" flag. Side-set s0 is the SDA output and s1 the SCL output,
  so one instruction moves SCL and sets the SDA enable together. The SEND_PP bit loop has one copy per
  parity so that the T bit needs no counting. A RECV with its flag set pulls SDA low in the T bit (the Sr)
  and returns with SCL high; STOP_HIGH then raises SDA, SCL_FALL lowers SCL for an address header."""
  lo, hi, pl, ph = od_low, od_high, pp_low, pp_high
  p = Prog()
  p.set("pins", 2)
  p.set("pindirs", 2, delay=31)
  p.set("t", 0, delay=31)
  p.label("cmd").pull()
  p.out("y", 3)
  p.out("x", 1)
  p.jmp("!y", "start")
  p.add("y", -1)
  p.jmp("!y", "restart")
  p.add("y", -1)
  p.jmp("!y", "stop")
  p.add("y", -1)
  p.jmp("!y", "sendod")
  p.add("y", -1)
  p.jmp("!y", "sendpp")
  p.add("y", -1)
  p.jmp("!y", "recv")
  p.add("y", -1)
  p.jmp("!y", "stoph")
  p.set("t", 0)
  p.set("pindirs", 3, side=(0, 0))
  p.jmp("always", "cmd")
  p.label("stoph").set("pindirs", 3, side=(1, 1))
  p.set("pindirs", 2, delay=31, side=(1, 1))
  p.set("pindirs", 2, delay=31, side=(1, 1))
  p.jmp("always", "cmd")
  p.label("recv").mov("y", "none", "x")
  p.mov("x", "none", "t")
  p.jmp("!x", "rgo")
  p.set("x", ENDED)
  p.mov("isr", "none", "x")
  p.push()
  p.jmp("always", "cmd")
  p.label("rgo").set("x", 7)
  p.label("rbit").set("pindirs", 2, delay=pl - 1, side=(0, 0))
  p.set("pindirs", 2, delay=ph - 3, side=(0, 1))
  p.in_("pins", 1)
  p.jmp("x--", "rbit")
  p.set("pindirs", 2, delay=pl - 1, side=(0, 0))
  p.set("pindirs", 2, delay=1, side=(0, 1))
  p.jmp("!y", "nterm")
  p.set("pindirs", 3, delay=ph - 6, side=(0, 1))
  p.in_("null", 1)
  p.set("t", 1)
  p.jmp("always", "rpush")
  p.label("nterm").set("pindirs", 2, delay=ph - 6, side=(0, 1))
  p.in_("pins", 1)
  p.jmp("pin", "rcont", pin=0)
  p.set("pindirs", 2, side=(0, 0))
  p.set("t", 1)
  p.jmp("always", "rpush")
  p.label("rcont").set("pindirs", 2, side=(0, 0))
  p.label("rpush").push()
  p.jmp("always", "cmd")
  # SEND_OD: eight header bits, then the ACK clock
  p.label("sendod").set("x", 7)
  p.label("sobit").out("y", 1)
  p.jmp("!y", "so0")
  p.set("pindirs", 2, delay=lo - 1, side=(0, 0))
  p.jmp("x--", "sobit", delay=hi - 3, side=(0, 1))
  p.jmp("always", "soack", delay=1)
  p.label("so0").set("pindirs", 3, delay=lo - 1, side=(0, 0))
  p.jmp("x--", "sobit", delay=hi - 3, side=(0, 1))
  p.jmp("always", "soack", delay=1)
  p.label("soack").set("pindirs", 2, delay=lo - 1, side=(0, 0))
  p.set("pindirs", 2, delay=hi - 4, side=(0, 1))
  p.in_("pins", 1, delay=2)
  p.set("pindirs", 2, side=(0, 0))
  p.push()
  p.jmp("always", "cmd")
  # SEND_PP: flag set starts in the odd state, which inverts the T bit
  p.label("sendpp").jmp("!x", "spe")
  p.set("x", 7)
  p.jmp("always", "po")
  p.label("spe").set("x", 7)
  p.label("pe").out("y", 1)
  p.jmp("!y", "pe0")
  p.set("pindirs", 3, delay=pl - 1, side=(1, 0))
  p.jmp("x--", "po", delay=ph - 3, side=(1, 1))
  p.jmp("always", "tod", delay=1)
  p.label("pe0").set("pindirs", 3, delay=pl - 1, side=(0, 0))
  p.jmp("x--", "pe", delay=ph - 3, side=(0, 1))
  p.jmp("always", "tev", delay=1)
  p.label("po").out("y", 1)
  p.jmp("!y", "po0")
  p.set("pindirs", 3, delay=pl - 1, side=(1, 0))
  p.jmp("x--", "pe", delay=ph - 3, side=(1, 1))
  p.jmp("always", "tev", delay=1)
  p.label("po0").set("pindirs", 3, delay=pl - 1, side=(0, 0))
  p.jmp("x--", "po", delay=ph - 3, side=(0, 1))
  p.jmp("always", "tod", delay=1)
  p.label("tev").set("pindirs", 3, delay=pl - 1, side=(1, 0))
  p.set("pindirs", 3, delay=ph - 1, side=(1, 1))
  p.set("pindirs", 3, side=(1, 0))
  p.jmp("always", "cmd")
  p.label("tod").set("pindirs", 3, delay=pl - 1, side=(0, 0))
  p.set("pindirs", 3, delay=ph - 1, side=(0, 1))
  p.set("pindirs", 3, side=(0, 0))
  p.jmp("always", "cmd")
  # START from the idle bus, Repeated START from SCL low, STOP
  p.label("start").set("t", 0)
  p.set("pindirs", 3, delay=3, side=(0, 1))
  p.set("pindirs", 3, side=(0, 0))
  p.jmp("always", "cmd")
  p.label("restart").set("t", 0)
  p.set("pindirs", 3, delay=3, side=(1, 0))
  p.set("pindirs", 3, delay=3, side=(1, 1))
  p.set("pindirs", 3, delay=3, side=(0, 1))
  p.set("pindirs", 3, side=(0, 0))
  p.jmp("always", "cmd")
  p.label("stop").set("pindirs", 3, delay=3, side=(0, 0))
  p.set("pindirs", 3, delay=4, side=(0, 1))
  p.set("pindirs", 3, side=(1, 1))
  p.set("pindirs", 2, delay=31, side=(1, 1))
  p.set("pindirs", 2, delay=31, side=(1, 1))
  p.jmp("always", "cmd")
  return p


def i3c_prog(**kw):
  return i3c_build(**kw).words()


# ---- Bus, target model and monitor -----------------------------------------------------------------

class I3cMonitor:
  """Decodes the bus and checks it against the rules in the header. events is the time-independent log:
  "S", "Sr", "P", ("A", addr7, "W"|"R", ack), ("W", byte, T), ("R", byte, "cont"|"end"|"term"). A
  controller termination logs ("R", byte, "term") and then "Sr": the pull-down is the Repeated START.
  violations are strings; rates() gives the smallest SCL low and high times in ticks per phase."""

  def __init__(self):
    self.events, self.violations = [], []
    self.mode, self.n, self.sh, self.rw, self.acked = "idle", 0, 0, 0, 0
    self.last_rise = -10**6
    self.last_fall = self.start_t = self.stop_t = None
    self.rd_t, self.rd_byte, self.extra, self.cond = 1, 0, False, False
    self.pend = None
    self.lows, self.highs = [], []

  def bad(self, msg):
    self.violations.append(msg)

  def step(self, t, prev, cur, ctl, tgt):
    p_sda, p_scl = prev
    sda, scl = cur
    c_oe, c_out = ctl
    t_oe, t_out = tgt
    ns = lambda a, b: (b - a) * CLK_NS
    m, n = self.mode, self.n
    ack_low = m == "hdr" and n == 8 and (scl == 0 or p_scl == 0)
    ack_window = ack_low or (m == "hdr" and n == 9)
    if c_oe and t_oe and c_out != t_out:
      self.bad("contention on SDA")
    stop_edge = p_scl and scl and p_sda == 0 and sda == 1
    if m == "hdr" and c_oe and c_out and not (n == 9 and scl == 0) and not stop_edge:
      self.bad("controller drove SDA high in an address header")
    if (ack_low or (m == "hdr" and n == 9 and scl == 1)) and c_oe:
      self.bad("controller drove SDA in the ACK bit")
    if m == "hdr" and t_oe and not ack_window:
      self.bad("target drove SDA outside the ACK bit")
    if m == "wr" and t_oe:
      self.bad("target drove SDA during a controller write")
    if m == "rd" and c_oe and not (n == 9 and not c_out):
      self.bad("controller drove SDA during a read")
    if p_scl and scl and sda != p_sda:
      if m == "rd" and n == 9 and (sda == 1 or self.rd_t == 0):
        pass
      elif sda == 0:
        self.cond = True
        if m == "rd" and n == 9:
          self.events.append(("R", self.rd_byte, "term"))
        elif m == "hdr":
          self.bad("repeated START inside an address header")
        if m == "idle":
          if self.stop_t is not None and ns(self.stop_t, t) < T_AVAL:
            self.bad("bus free time before START below tAVAL")
        elif ns(self.last_rise, t) < T_CBSR:
          self.bad("SCL high before Repeated START below tCBSr")
        self.events.append("S" if m == "idle" else "Sr")
        self.mode, self.n, self.sh, self.start_t, self.extra = "hdr", 0, 0, t, False
      else:
        self.cond = True
        if ns(self.last_rise, t) < T_CBP:
          self.bad("SCL high before STOP below tCBP")
        self.events.append("P")
        self.mode, self.stop_t, self.extra, self.start_t = "idle", t, False, None
    elif scl and not p_scl:
      if sda != p_sda:
        self.bad("SDA changed with the rising edge of SCL")
      low = (t - self.last_fall) if self.last_fall is not None else None
      if low is not None:
        limit = T_LOW_OD if m == "hdr" else T_DIG_L
        if ns(self.last_fall, t) < limit:
          self.bad("SCL low below %s" % ("tLOW_OD" if m == "hdr" else "tDIG_L"))
      self.pend = ("od" if m == "hdr" else "pp", low)
      self.cond = False
      self.last_rise = t
      if m == "hdr":
        self.n += 1
        if self.n <= 8:
          self.sh = (self.sh << 1) | sda
        else:
          self.rw, self.acked = self.sh & 1, int(sda == 0)
          self.events.append(("A", self.sh >> 1, "WR"[self.rw], self.acked))
      elif m == "wr":
        self.n += 1
        if self.n <= 8:
          self.sh = (self.sh << 1) | sda
        else:
          self.events.append(("W", self.sh, sda))
          if sda != t_bit(self.sh):
            self.bad("parity")
          self.n, self.sh = 0, 0
      elif m == "rd":
        self.n += 1
        if self.n <= 8:
          self.sh = (self.sh << 1) | sda
        else:
          self.rd_t, self.rd_byte = sda, self.sh
      else:
        self.extra = True
    elif p_scl and not scl:
      if ns(self.last_rise, t) < T_DIG_H:
        self.bad("SCL high below tDIG_H")
      if self.pend and not self.cond:
        phase, low = self.pend
        if low is not None:
          self.lows.append((phase, low))
        self.highs.append((phase, t - self.last_rise))
      self.last_fall = t
      if self.start_t is not None:
        if ns(self.start_t, t) < T_CAS:
          self.bad("START to SCL fall below tCAS")
        self.start_t = None
      if self.extra:
        self.bad("clock after a NACK or the end of a read")
        self.extra = False
      if m == "hdr" and n == 9:
        self.mode = ("rd" if self.rw else "wr") if self.acked else "wait"
        self.n, self.sh = 0, 0
      elif m == "rd" and n == 9:
        self.events.append(("R", self.rd_byte, "cont" if self.rd_t else "end"))
        self.n, self.sh = 0, 0
        if not self.rd_t:
          self.mode = "wait"

  def rates(self):
    out = {}
    for phase in ("od", "pp"):
      lows = [v for ph, v in self.lows if ph == phase]
      highs = [v for ph, v in self.highs if ph == phase]
      if lows:
        out[phase] = (min(lows), min(highs))
    return out


class I3cTarget:
  """One I3C target with a static address. It ACKs 0x7E/W; its static address with W only after the
  SETDASA CCC and until a dynamic address is set; its dynamic address (either RnW) once set. It stores
  write bytes with correct parity and counts bad ones. A read returns `reply` with T = 1 after every
  byte but the last. oe/out is its SDA driver."""

  def __init__(self, static=TARGET_STATIC, reply=()):
    self.static, self.dynamic, self.reply = static, None, list(reply)
    self.oe, self.out = 0, 1
    self.mode, self.n, self.sh, self.rw, self.ack = "idle", 0, 0, 0, 0
    self.ctx = None
    self.setdasa = False
    self.ccc = None
    self.written, self.parity_errors = [], 0
    self.rd_i, self.cur, self.t = 0, 0, 0

  def sda_edge(self, sda):
    if self.mode == "rd" and self.n == 9 and (sda == 1 or self.t == 0):
      return
    self.oe = 0
    if sda == 0:
      self.mode, self.n, self.sh = "hdr", 0, 0
    else:
      self.mode, self.setdasa, self.ctx = "idle", False, None

  def drive_bit(self):
    self.oe = 1
    if self.n < 8:
      self.out = (self.cur >> (7 - self.n)) & 1
    else:
      self.out = self.t

  def on_rise(self, sda):
    if self.mode in ("hdr", "wr"):
      self.n += 1
      if self.n <= 8:
        self.sh = (self.sh << 1) | sda
      elif self.mode == "wr":
        self.on_byte(self.sh, sda)
        self.n, self.sh = 0, 0
    elif self.mode == "rd":
      self.n += 1
      if self.n == 9 and self.t == 1:
        self.oe = 0

  def on_fall(self, sda):
    if self.mode == "hdr":
      if self.n == 8:
        self.ack = self.decide(self.sh >> 1, self.sh & 1)
        self.rw = self.sh & 1
        if self.ack:
          self.oe, self.out = 1, 0
      elif self.n == 9:
        self.oe = 0
        if not self.ack:
          self.mode = "wait"
        elif self.rw:
          self.mode, self.n = "rd", 0
          self.next_byte()
        else:
          self.mode, self.n, self.sh = "wr", 0, 0
    elif self.mode == "rd":
      if self.n == 9:
        self.oe = 0
        if self.t == 0:
          self.mode = "wait"
        else:
          self.n = 0
          self.next_byte()
      else:
        self.drive_bit()

  def next_byte(self):
    self.cur = self.reply[self.rd_i] if self.rd_i < len(self.reply) else 0xFF
    self.t = 1 if self.rd_i + 1 < len(self.reply) else 0
    self.rd_i += 1
    self.drive_bit()

  def decide(self, addr, rw):
    if addr == I3C_BROADCAST and rw == 0:
      self.ctx = "ccc"
      return 1
    if self.dynamic is not None and addr == self.dynamic:
      self.ctx = "data"
      return 1
    if self.dynamic is None and addr == self.static and rw == 0 and self.setdasa:
      self.ctx = "da"
      return 1
    return 0

  def on_byte(self, byte, t):
    ok = t == t_bit(byte)
    if not ok:
      self.parity_errors += 1
      return
    if self.ctx == "ccc":
      self.ccc = byte
      self.setdasa = byte == CCC_SETDASA
      self.ctx = "ccc_data"
    elif self.ctx == "da":
      self.dynamic = byte >> 1
      self.ctx = "done"
    elif self.ctx == "data":
      self.written.append(byte)


class I3cWire:
  """SDA and SCL on uio[0] and uio[1] with pull-ups. SCL is the controller's. SDA is the wired
  resolution of the controller's driver and the target's: one driver, or two that agree, set the level,
  two that differ are a contention (the monitor reports it), none leaves it high. The target reacts to
  an SCL edge in the same clock."""

  def __init__(self, rig, target):
    self.target, self.mon = target, I3cMonitor()
    self.sda = self.scl = 1
    rig.drive_uio(0, 1)
    rig.drive_uio(1, 1)
    rig.devices.append(self)

  def step(self, rig):
    c_oe, c_out = rig.uio_oe & 1, rig.uio_out & 1
    scl = ((rig.uio_out >> 1) & 1) if (rig.uio_oe >> 1) & 1 else 1
    tg = self.target
    if scl and not self.scl:
      tg.on_rise(self.sda)
    elif self.scl and not scl:
      tg.on_fall(self.sda)
    if c_oe and tg.oe:
      sda = c_out & tg.out
    elif c_oe:
      sda = c_out
    elif tg.oe:
      sda = tg.out
    else:
      sda = 1
    if self.scl and scl and sda != self.sda:
      tg.sda_edge(sda)
    self.mon.step(rig.t, (self.sda, self.scl), (sda, scl), (c_oe, c_out), (tg.oe, tg.out))
    self.sda, self.scl = sda, scl
    rig.drive_uio(0, sda)
    rig.drive_uio(1, scl)


# ---- Host side and scenarios -----------------------------------------------------------------------

def compile_ops(ops):
  """ops: ("S",) ("Sr",) ("P",) ("A", addr7, "W"|"R") ("B", byte[, bad_parity]) ("R", n[, end_last]).
  After ("R", n, True) the bus is in Sr with SCL high: a following P becomes STOP_HIGH and a following A
  is preceded by SCL_FALL; any other op is sent as written (an extra Sr is a malformed sequence).
  Returns the command words and the number of results they produce."""
  cmds, results, ended = [], 0, False
  for op in ops:
    if ended and op[0] == "P":
      cmds.append(i3c_cmd(STOP_HIGH))
      ended = False
      continue
    if ended and op[0] == "A":
      cmds.append(i3c_cmd(SCL_FALL))
    ended = False
    if op[0] == "S":
      cmds.append(i3c_cmd(START))
    elif op[0] == "Sr":
      cmds.append(i3c_cmd(RESTART))
    elif op[0] == "P":
      cmds.append(i3c_cmd(STOP))
    elif op[0] == "A":
      cmds.append(i3c_cmd(SEND_OD, (op[1] << 1) | (op[2] == "R")))
      results += 1
    elif op[0] == "B":
      cmds.append(i3c_cmd(SEND_PP, op[1], int(len(op) > 2 and op[2])))
    else:
      for i in range(op[1]):
        cmds.append(i3c_cmd(RECV, 0, int(len(op) > 2 and op[2] and i == op[1] - 1)))
      results += op[1]
      ended = len(op) > 2 and op[2]
  return cmds, results


def decode_results(ops, words):
  out, i = [], 0
  for op in ops:
    if op[0] == "A":
      out.append(("A", op[1], op[2], int(words[i] == 0)))
      i += 1
    elif op[0] == "R":
      for w in words[i:i + op[1]]:
        out.append(("R", None) if w & ENDED else ("R", (w >> 1) & 0xFF, w & 1))
      i += op[1]
  return out


async def feed(rig, cmds, n_results):
  got = []
  for c in cmds:
    while (await rig.levels())["tx0"] >= rig.fifo_depth:
      await rig.cycle(100)
      got += await rig.rx_drain(0)
    await rig.tx_put(0, c)
  while len(got) < n_results:
    await rig.cycle(100)
    got += await rig.rx_drain(0)
  assert len(got) == n_results, got
  return got


SETDASA_OPS = [("S",), ("A", I3C_BROADCAST, "W"), ("B", CCC_SETDASA), ("Sr",), ("A", TARGET_STATIC, "W"),
               ("B", TARGET_DYNAMIC << 1), ("P",)]
WRITE4 = [("B", 0x00), ("B", 0xA5), ("B", 0x5A), ("B", 0xFF)]
READ4_OPS = [("S",), ("A", TARGET_DYNAMIC, "R"), ("R", 4), ("P",)]
WRITE_THEN_READ_OPS = (SETDASA_OPS + [("S",), ("A", TARGET_DYNAMIC, "W")] + WRITE4
                       + [("Sr",), ("A", TARGET_DYNAMIC, "R"), ("R", 4), ("P",)])
READ4_REPLY = (0x12, 0x80, 0x00, 0xE7)


async def scn_i3c(rig, ops=WRITE_THEN_READ_OPS, reply=READ4_REPLY, violations=()):
  """The chip as the I3C controller of one target (static 0x32), running ops. The bus monitor must
  report exactly the kinds in `violations`, and the SCL low and high times must be the ones the firmware sets."""
  target = I3cTarget(reply=reply)
  wire = I3cWire(rig, target)
  await rig.owner(7, 0, 0)
  await rig.owner(8, 0, 1)
  await rig.insel(0, 0, 5)
  await rig.engine_cfg(0, 1, SHIFTCFG_I3C)
  await rig.load(0, i3c_prog())
  await rig.start(0)
  cmds, n = compile_ops(ops)
  words = await feed(rig, cmds, n)
  stops = sum(1 for op in ops if op[0] == "P")
  await rig.run_until(lambda: wire.mon.events.count("P") == stops, 40000)
  await rig.cycle(100)
  assert set(wire.mon.violations) == set(violations), wire.mon.violations
  want = {"od": (OD_LOW, OD_HIGH), "pp": (PP_LOW, PP_HIGH)}
  assert all(want[k] == v for k, v in wire.mon.rates().items()), wire.mon.rates()
  assert await rig.err() == 0
  return {"log": wire.mon.events, "results": decode_results(ops, words), "dynamic": target.dynamic,
          "written": target.written, "parity_errors": target.parity_errors, "rates": wire.mon.rates()}
