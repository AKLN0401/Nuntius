"""Microwire serial EEPROM (93C46 / 93LC46, x16 organization) as firmware: the chip as the bus master.

Same structure as protocols_mgmt.py: firmware, external device model, scenarios. Each scenario is
`async def name(rig)` and returns a dict of observables; the RTL test requires the same dict from the ISS. The
device model is written from the behaviour below, never from the firmware. Observables never contain absolute
times, because host access takes different numbers of clocks on the ISS and on the RTL.

Source of the description: the Microchip 93LC46B datasheet as recalled from memory; the datasheet itself was not
read for this file and the numbers below are not checked against it:
  organization  64 words of 16 bits, 6-bit word address; ORG pin high selects x16
  frame         CS high, then a start bit (DI = 1 on a rising SK edge; zeros before it are ignored), a 2-bit
                opcode and the 6-bit address, MSB first, DI sampled on the rising edge of SK
  opcodes       READ 10, WRITE 01, ERASE 11, and 00 with address bits A5 A4 = 11 EWEN, 00 EWDS, 10 ERAL, 01 WRAL
                (ERAL and WRAL are not implemented here)
  READ          after the last address bit DO drives a dummy 0, then D15..D0 follow on the next 16 rising SK
                edges; further clocks continue with the next word. DO changes tPD after a rising edge
  WRITE, ERASE  rejected (no programming) until EWEN; the device powers up write-disabled. WRITE takes 16 data
                bits after the address. Programming starts at the falling edge of CS after the last bit and takes
                tWC (6 ms maximum; the model uses a shorter value, see TWC_CLOCKS). WRITE erases the word first
  ready/busy    CS low for at least tCSL, then CS high: DO is 0 while busy and 1 when ready, valid tSV after CS
                rises. DO is high impedance while CS is low, so the bus floats high (pull-up) when nobody drives
  timing        SK high and low at least 250 ns, CS low at least 250 ns between commands, DI setup and hold
                100 ns; tSV and tPD are at most 500 ns and 400 ns
The model also flags a command that starts while the part is busy.

Choices that are this design's: SK runs near 0.9 MHz (30 clocks per phase), and the model's tWC is 1 ms so a
scenario stays short.
"""

from protocols import Prog
from protocols_bitbang import collect, feed

H = 30  # clocks per SK phase
TWC_CLOCKS = 60000  # 1 ms, scaled from the 6 ms maximum
MIN_SK_PHASE = 15  # 250 ns
MIN_CS_LOW = 15
MIN_DI_SETUP = MIN_DI_HOLD = 6  # 100 ns
SHIFTCFG_MW = (1 << 5) | (1 << 13)  # OSR and ISR shift left
WORDS = 64
ERASED = 0xFFFF
KIND_SEND, KIND_READ, KIND_POLL = 0, 1, 2
LOOP = 61  # clocks per ready-poll loop


# ---- Firmware ----------------------------------------------------------------------------------------
# Engine 0 at DIV 1. Logical outputs: 0 DI, 1 SK, 2 CS (pads in scn_microwire); logical input 0
# is DO. The pins value is CS << 2 | SK << 1 | DI. Commands arrive as TX FIFO words: a header (n - 1 in bits
# 31:27, kind in bits 26:25) and, for kinds SEND and READ, a data word of n bits left aligned. SEND clocks the bits
# out and drops CS. READ clocks the bits out, then clocks 16 times sampling DO before each edge (dummy bit plus
# 16 data bits) and pushes the 17 samples. POLL raises CS, counts loops until DO reads high, drops CS and pushes
# the count.

def microwire_prog(h=H):
  p = Prog()
  p.set("pins", 0)
  p.label("cmd").pull()
  p.out("x", 5)
  p.out("y", 2)
  p.jmp("!y", "wr")
  p.jmp("y--", "k12")
  p.label("k12").jmp("!y", "rd")
  p.set("pins", 4, delay=h + 1)  # CS high; DO status is valid 500 ns later
  p.set("x", 0)
  p.label("poll").jmp("pin", "ready")
  p.add("x", 1, delay=h - 1)
  p.jmp("always", "poll", delay=h - 1)
  p.label("ready").set("pins", 0, delay=h)
  p.mov("isr", "none", "x")
  p.push()
  p.jmp("always", "cmd")
  p.label("wr").set("t", 0)
  p.jmp("always", "go")
  p.label("rd").set("t", 1)
  p.label("go").pull()
  p.set("pins", 4, delay=h)
  p.label("bit").out("y", 1)
  p.add("y", 4)
  p.mov("pins", "none", "y", delay=h - 1)
  p.add("y", 2)
  p.mov("pins", "none", "y", delay=h - 1)
  p.jmp("x--", "bit")
  p.set("pins", 4, delay=h - 1)
  p.mov("y", "none", "t")
  p.jmp("!y", "done")
  p.set("y", 0)
  p.mov("isr", "none", "y")
  p.set("x", 15)
  p.label("rbit").in_("pins", 1)
  p.set("pins", 6, delay=h - 1)
  p.set("pins", 4, delay=h - 1)
  p.jmp("x--", "rbit")
  p.in_("pins", 1)
  p.push()
  p.label("done").set("pins", 0, delay=h)
  p.jmp("always", "cmd")
  return p.words()


def header(n, kind):
  return ((n - 1) << 27) | (kind << 25)


def mw_bits(op):
  """Command bits after the start bit as the datasheet lays them out, with the start bit first."""
  kind = op[0]
  if kind == "EWEN":
    return [1, 0, 0, 1, 1, 0, 0, 0, 0]
  if kind == "EWDS":
    return [1, 0, 0, 0, 0, 0, 0, 0, 0]
  code = {"READ": [1, 0], "WRITE": [0, 1], "ERASE": [1, 1]}[kind]
  bits = [1] + code + [(op[1] >> i) & 1 for i in range(5, -1, -1)]
  if kind == "WRITE":
    bits += [(op[2] >> i) & 1 for i in range(15, -1, -1)]
  return bits


def polls(op):
  return op[0] in ("WRITE", "ERASE") and (len(op) < 4 or op[3])


def mw_words(op):
  """FIFO words for ("EWEN",), ("EWDS",), ("READ", a), ("WRITE", a, v) or ("ERASE", a). A WRITE or ERASE is
  followed by a poll unless the op is ("WRITE", a, v, False)."""
  bits = mw_bits(op)
  value = sum(b << (31 - i) for i, b in enumerate(bits))
  if op[0] == "READ":
    return [header(len(bits), KIND_READ), value]
  words = [header(len(bits), KIND_SEND), value]
  if polls(op):
    words.append(header(1, KIND_POLL))
  return words


# ---- Device model ------------------------------------------------------------------------------------

class Eeprom93:
  """93LC46 x16 on uo[0] CS, uo[1] SK, uo[2] DI, with DO on ui_in[3] (pulled up when not driven). tsv and tpd
  are the clocks DO takes to follow CS and SK."""

  def __init__(self, rig, init=None, twc=TWC_CLOCKS, tsv=20, tpd=16):
    self.mem = [ERASED] * WORDS
    for a, v in (init or {}).items():
      self.mem[a] = v
    self.twc, self.tsv, self.tpd = twc, tsv, tpd
    self.we = False
    self.prev = (0, 0, 0)
    self.do = None
    self.sched = []
    self.state = "idle"
    self.bits = []
    self.cmd = None
    self.busy_end = 0
    self.cs_fall = self.last_rise = self.last_fall = self.last_di = None
    self.log = []
    self.errors = []
    rig.drive_ui(3, 1)
    rig.devices.append(self)

  def step(self, rig):
    t = rig.t
    while self.sched and self.sched[0][0] <= t:
      self.do = self.sched.pop(0)[1]
    cs, sk, di = rig.pad_out(0), rig.pad_out(1), rig.pad_out(2)
    pcs, psk, pdi = self.prev
    if di != pdi:
      if cs and self.last_rise is not None and t - self.last_rise < MIN_DI_SETUP:
        self.errors.append("DI hold")
      self.last_di = t
    if cs and not pcs:
      self.cs_rose(t)
    if pcs and not cs:
      self.cs_fell(t)
    if cs and sk and not psk:
      if self.last_fall is not None and t - self.last_fall < MIN_SK_PHASE:
        self.errors.append("SK low")
      if self.last_di is not None and t - self.last_di < MIN_DI_SETUP:
        self.errors.append("DI setup")
      self.last_rise = t
      self.sk_rose(t, di)
    if cs and psk and not sk:
      if t - self.last_rise < MIN_SK_PHASE:
        self.errors.append("SK high")
      self.last_fall = t
    self.prev = (cs, sk, di)
    rig.drive_ui(3, 1 if self.do is None else self.do)

  def drive(self, t, value):
    self.sched.append((t, value))
    self.sched.sort(key=lambda s: s[0])

  def cs_rose(self, t):
    if self.cs_fall is not None and t - self.cs_fall < MIN_CS_LOW:
      self.errors.append("CS low")
    self.state, self.bits, self.last_rise, self.last_fall = "start", [], None, None
    if t < self.busy_end:
      self.drive(t + self.tsv, 0)
      self.drive(self.busy_end, None)

  def cs_fell(self, t):
    self.cs_fall = t
    if self.cmd is not None:
      kind, addr, value = self.cmd
      if kind == "EWEN":
        self.we = True
      elif kind == "EWDS":
        self.we = False
      if kind not in ("WRITE", "ERASE"):
        self.log.append((kind,))
      elif not self.we:
        self.log.append(("rejected", kind, addr))
      else:
        self.mem[addr] = value if kind == "WRITE" else ERASED
        self.busy_end = t + self.twc
        self.log.append((kind, addr, value) if kind == "WRITE" else (kind, addr))
    elif self.state == "cmd":
      self.log.append(("incomplete", len(self.bits)))
    self.cmd = None
    self.sched = []
    self.do = None

  def sk_rose(self, t, di):
    if self.state == "start":
      if not di:
        return
      if t < self.busy_end:
        self.errors.append("command while busy")
        self.state = "ignore"
      else:
        self.state, self.bits = "cmd", [1]
      self.do = None
      self.sched = []
    elif self.state == "cmd":
      self.bits.append(di)
      self.decode(t)
    elif self.state == "readout":
      word = self.mem[self.addr]
      self.drive(t + self.tpd, (word >> (15 - self.k)) & 1)
      self.k += 1
      if self.k == 16:
        self.k, self.addr = 0, (self.addr + 1) % WORDS

  def decode(self, t):
    b = self.bits
    if len(b) < 9:
      return
    op, addr = (b[1], b[2]), sum(x << (5 - i) for i, x in enumerate(b[3:9]))
    if op == (1, 0):
      self.state, self.addr, self.k = "readout", addr, 0
      self.drive(t + self.tpd, 0)
      self.log.append(("read", addr))
    elif op == (0, 0):
      kind = {(1, 1): "EWEN", (0, 0): "EWDS"}.get((b[3], b[4]), "unsupported")
      self.cmd = (kind, 0, 0)
      self.state = "done"
    elif op == (1, 1):
      self.cmd = ("ERASE", addr, 0)
      self.state = "done"
    elif len(b) == 25:
      self.cmd = ("WRITE", addr, sum(x << (15 - i) for i, x in enumerate(b[9:25])))
      self.state = "done"


# ---- Scenario ----------------------------------------------------------------------------------------

MW_BASIC = [("EWEN",), ("WRITE", 5, 0xA55A), ("READ", 5), ("WRITE", 63, 0x0001), ("READ", 63), ("READ", 4),
            ("ERASE", 5), ("READ", 5), ("EWDS",)]
MW_DISABLED = [("READ", 7), ("WRITE", 7, 0x1234), ("ERASE", 7), ("READ", 7), ("EWEN",), ("WRITE", 7, 0x1234),
               ("READ", 7), ("EWDS",), ("WRITE", 7, 0x4321), ("READ", 7)]
MW_INIT = {0: 0x1234, 1: 0xBEEF, 4: 0x0F0F}
MW_SEQ = [("READ", 0), ("READ", 1), ("READ", 4)]


async def scn_microwire(rig, ops=MW_BASIC, present=True, h=H, twc=TWC_CLOCKS, tpd=16):
  """The chip as Microwire master on pads uo[0] (CS), uo[1] (SK), uo[2] (DI) and ui_in[3] (DO). A read result
  is (device present, data): the device drives a dummy 0 before the data, and a floating DO gives
  (False, 0xFFFF). A WRITE or ERASE is followed by a ready poll; the result is whether DO read busy at first
  (the loop count itself depends on host timing and is only range-checked). A write that the device rejects
  reads ready at once."""
  dev = Eeprom93(rig, MW_INIT, twc, tpd=tpd) if present else None
  rig.drive_ui(3, 1)
  await rig.owner(2, 0, 0)
  await rig.owner(1, 0, 1)
  await rig.owner(0, 0, 2)
  await rig.insel(0, 0, 0)
  await rig.engine_cfg(0, 1, SHIFTCFG_MW)
  await rig.load(0, microwire_prog(h))
  words = [w for op in ops for w in mw_words(op)]
  want = sum(op[0] == "READ" or polls(op) for op in ops)
  await rig.start(0)
  got = []
  await feed(rig, words, got)
  await collect(rig, got, want, (twc + 4000) * len(ops) * 2)
  while (await rig.levels())["tx0"]:
    await rig.cycle(100)
  await rig.cycle(4000)  # the last command may not push a result
  results, i = [], 0
  for op in ops:
    if op[0] == "READ":
      results.append(("read", (got[i] >> 16) & 1 == 0, got[i] & 0xFFFF))
    elif polls(op):
      n = got[i]
      # a host FIFO write that lands late on the RTL delays CS rising by up to about 4000 clocks
      assert n == 0 or twc // LOOP - 100 <= n <= twc // LOOP + 1, (op, n)
      results.append(("busy", n > 0))
    else:
      continue
    i += 1
  assert await rig.err() == 0
  out = {"results": results}
  if dev:
    out.update(mem=dev.mem, we=dev.we, log=dev.log, errors=sorted(set(dev.errors)))
  return out
