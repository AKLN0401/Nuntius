"""SDI-12 v1.4 (environmental sensor bus) as firmware: data recorder (master) and sensor (slave).

Same structure as protocols_serial.py: firmware, external models, scenarios. Each scenario is
`async def name(rig)` and returns a dict of observables; the RTL test requires the same dict from the ISS.
The line model, the sensor and data-recorder models, and the frame decoder are written from the SDI-12
Specification v1.4 (30 January 2021, sdi-12.org), never from the firmware. Observables never contain
absolute times (host access takes different numbers of clocks on the ISS and the RTL, so the phase of the
engine tick against external events differs); they contain only quantities the firmware times by itself,
and verdicts on the standard's limits.

Specification values used (section numbers are those of v1.4):
  4.1   1200 baud; start bit, 7 data bits LSB first, even parity bit, stop bit (Table 2)
  3.1   marking is the line at a low voltage and logical 1, spacing is high and logical 0
  4.0   a break is continuous spacing for at least 12 ms; the sensor answers within 15.0 ms
  4.4   commands a! aI! aM! aMC! aD0!; responses a<CR><LF>, allccccccccmmmmmmvvvxxx<CR><LF>,
        atttn<CR><LF>, a<values><CR><LF>; the last character of a command is "!"
  4.4.12 CRC-16: initial 0, per character crc ^= char, eight times: lsb set -> (crc >> 1) ^ 0xA001, else crc >> 1;
        sent as three characters 0x40 | crc >> 12, 0x40 | (crc >> 6) & 0x3F, 0x40 | crc & 0x3F
  7.0   a sensor does not recognise a break shorter than 6.5 ms and always recognises one longer than 12 ms;
        after the break it must detect 8.33 ms of marking before it looks for an address; it wakes within
        100 ms; a recorder releases the line within 7.5 ms (+0.4) of its last stop bit; the sensor sets the
        line to marking for 8.33 ms (-0.4) and starts the first response byte within 15 ms (+0.4) of the
        command's stop bit; at most 1.66 ms of marking between characters; a break is needed after 87 ms of
        marking or when another sensor is addressed; tolerance of all timing +-0.4 ms
  7.2   retries: no response (or 8.33 ms of marking after a start bit, or an invalid response): wait at least
        16.67 ms and at most 87 ms after the command's last stop bit and send the command again without a
        break; after two retries (one of them more than 100 ms after the end of the break) repeat the whole
        sequence, break included, at least two more times
"""

import isa
import lct
from protocols import Prog, lane_setup
from protocols_serial import Proc, edge_runs, level_at, uniq, value_lsb, bits_lsb

CLK_MHZ = 60
CLK_PER_MS = 60000
BIT = 50000  # clocks per bit at 1200 baud


def ms(x):
  return int(round(x * CLK_PER_MS))


# ---- Oracles from the specification ----------------------------------------------------------------

CR, LF = "\r", "\n"


def even_parity(value7):
  return bin(value7 & 0x7F).count("1") & 1


def frame_bits(ch, bad_parity=False, bad_stop=False):
  """Line bits (1 = marking) of one character: start, 7 data LSB first, even parity, stop."""
  c = ord(ch) & 0x7F
  p = even_parity(c) ^ int(bad_parity)
  return [0] + bits_lsb(c, 7) + [p, 0 if bad_stop else 1]


def sdi_crc(text):
  crc = 0
  for ch in text.encode("ascii"):
    crc ^= ch
    for _ in range(8):
      if crc & 1:
        crc = (crc >> 1) ^ 0xA001
      else:
        crc >>= 1
  return crc


def crc_text(crc):
  return "".join(chr(c) for c in (0x40 | (crc >> 12), 0x40 | ((crc >> 6) & 0x3F), 0x40 | (crc & 0x3F)))


IDENT = "14ACMECORPSDI001100"  # ll=14, 8-character vendor, 6-character model, 3-character version
VALUE = "+3.14"


def sensor_response(addr, cmd, last_measure_crc, ident=IDENT, value=VALUE):
  """Response text of a sensor for the command letters between the address and "!" (section 4.4),
  and whether a following D0 carries a CRC."""
  if cmd == "":
    return addr + CR + LF, last_measure_crc
  if cmd == "I":
    return addr + ident + CR + LF, last_measure_crc
  if cmd in ("M", "MC"):
    return addr + "0001" + CR + LF, cmd == "MC"
  if cmd == "D0":
    body = addr + value
    return body + (crc_text(sdi_crc(body)) if last_measure_crc else "") + CR + LF, last_measure_crc
  return None, last_measure_crc


# ---- Line model: the data line and the external circuit ----------------------------------------------
# External circuit (not built): pad uio[0] drives an inverting tri-state buffer whose enable is uio_oe[0];
# its output is the SDI-12 data line, which has a pull-down resistor to ground (so an undriven line is
# marking, section 3.1) and a series resistor for the +-12 V protection of appendix A; the line is
# attenuated and inverted by a Schmitt inverter into uio_in[0]. The chip works in UART polarity: 1 =
# marking = idle, 0 = spacing, so the chip drives value 0 for spacing and releases the line with
# uio_oe[0] = 0.

class SdiLine:
  """Resolved line level (`spacing` true when high), with logs of the chip's drive and of the node's."""

  def __init__(self, rig):
    self.t = 0
    self.node = None  # None released, "S" spacing, "M" marking
    self.spacing = False
    self.contention = 0
    self.chip_sp = [(0, False)]  # chip drives spacing
    self.chip_oe = [(0, False)]  # chip drives the line
    self.rig = rig
    rig.drive_uio(0, 1)
    rig.devices.append(self)

  def step(self, rig):
    self.t = rig.t
    oe = rig.uio_oe & 1
    chip = None
    if oe:
      chip = "M" if rig.uio_out & 1 else "S"
    if chip and self.node and chip != self.node:
      self.contention += 1
    self.spacing = chip == "S" or self.node == "S"
    rig.drive_uio(0, 0 if self.spacing else 1)
    for log, v in ((self.chip_sp, chip == "S"), (self.chip_oe, bool(oe))):
      if log[-1][1] != v:
        log.append((rig.t, v))


def sp_at(edges, t):
  lv = edges[0][1]
  for et, el in edges:
    if et > t:
      break
    lv = el
  return lv


def decode_chip(line, end_t=None):
  """Transmissions of the chip: one per interval in which it drives the line. Each has the break width
  (spacing run longer than 9.5 bit times), the marking after the break, the characters (each sampled at
  bit centres, with parity and stop checks), the largest marking gap between characters, and the time
  from the last stop bit to the release of the line (all in clocks)."""
  end_t = line.t if end_t is None else end_t
  oe = line.chip_oe + [(end_t + 1, False)]
  segs = []
  for i in range(len(oe) - 1):
    if not oe[i][1]:
      continue
    t_on, t_off = oe[i][0], oe[i + 1][0]
    runs = []
    for k, (t, v) in enumerate(line.chip_sp):
      if v and t_on <= t < t_off:
        nxt = line.chip_sp[k + 1][0] if k + 1 < len(line.chip_sp) else end_t
        runs.append((t, nxt))
    seg = {"t_on": t_on, "t_off": t_off, "break": None, "mark": None, "chars": [], "parity_ok": True,
           "stop_ok": True, "max_gap": 0, "starts": []}
    free = 0
    prev_end = None
    for s, e in runs:
      if s < free:
        continue
      if e - s > int(9.5 * BIT):
        seg["break"], seg["break_start"] = e - s, s
        prev_end = e
        free = e
        continue
      bits = [1 - int(sp_at(line.chip_sp, s + int((k + 0.5) * BIT))) for k in range(10)]
      c = value_lsb(bits[1:8])
      seg["chars"].append(chr(c))
      seg["starts"].append(s)
      seg["parity_ok"] &= (bits[8] == even_parity(c))
      seg["stop_ok"] &= (bits[9] == 1)
      if prev_end is not None:
        gap = s - prev_end
        if seg["mark"] is None and seg["break"] is not None and len(seg["chars"]) == 1:
          seg["mark"] = gap
        else:
          seg["max_gap"] = max(seg["max_gap"], gap)
      prev_end = s + 10 * BIT
      free = prev_end
    seg["text"] = "".join(seg["chars"])
    seg["last_end"] = prev_end
    seg["release"] = (t_off - prev_end) if prev_end is not None and t_off <= end_t else None
    segs.append(seg)
  return segs


# ---- Node models written from the standard (they drive the line like an external device) -------------

def node_frame(line, ch, bad_parity=False, bad_stop=False):
  for b in frame_bits(ch, bad_parity, bad_stop):
    line.node = "M" if b else "S"
    yield BIT


def node_text(line, text, bad_parity_at=None, gap=0):
  """Characters back to back (gap clocks of marking between them); the node holds marking between them."""
  for i, ch in enumerate(text):
    yield from node_frame(line, ch, bad_parity=(i == bad_parity_at))
    line.node = "M"
    if gap and i + 1 < len(text):
      yield gap


class RecorderModel:
  """A data recorder as the standard describes it: break, marking, then the command, then it releases
  the line. `log` collects (kind, time) of what it did."""

  def __init__(self, line):
    self.line = line
    self.log = []

  def send(self, break_ms=12.5, mark_ms=8.4, text="0!", bad_parity_at=None):
    line = self.line
    if break_ms:
      line.node = "S"
      yield ms(break_ms)
    line.node = "M"
    if mark_ms:
      yield ms(mark_ms)
    t0 = line.t
    yield from node_text(line, text, bad_parity_at=bad_parity_at)
    line.node = None
    self.log.append((text, t0, line.t))


class SensorModel:
  """A sensor as the standard describes it, for a data-recorder test. `plan` is a list with one dict per
  command it receives and answers: delay_ms (marking before the first response start bit, counted from the
  command's stop bit), bad_parity_at (index into the response), truncate (send only that many characters),
  wrong_addr (answer with another address), silent. The sensor wakes on a break of at least 12 ms followed
  by 8.33 ms of marking, sleeps after 100 ms of marking, and drops to sleep on a wrong address."""

  def __init__(self, line, addr="0", plan=(), ident=IDENT, value=VALUE):
    self.line, self.addr, self.plan = line, addr, list(plan)
    self.ident, self.value = ident, value
    self.log = []  # per received command: dict
    self.awake = False
    self.crc = False
    self.k = 0
    Proc(line.rig, self.run())

  def read_char(self):
    line = self.line
    yield lambda: line.spacing
    t0 = line.t
    yield BIT // 2
    bits = []
    for _ in range(9):
      yield BIT
      bits.append(0 if line.spacing else 1)
    if line.spacing:  # stop bit read as spacing: a break or a framing error
      return None, t0, None
    yield BIT // 2
    c = value_lsb(bits[:7])
    return chr(c), t0, bits[7] == even_parity(c)

  def run(self):
    line = self.line
    last = 0
    while True:
      if self.awake:
        yield lambda: line.spacing or line.t - last > ms(100)
        if not line.spacing:
          self.awake = False
          continue
      else:
        yield lambda: line.spacing
      t_fall = line.t
      ch, t0, par = yield from self.read_char()
      if ch is None:
        yield lambda: not line.spacing
        w, t_rise = line.t - t0, line.t
        if w >= ms(12):
          yield lambda: line.spacing
          if line.t - t_rise >= ms(8.33):
            self.awake = True
            ch, t0, par = yield from self.read_char_started()
          else:
            continue
        else:
          continue
      elif not self.awake:
        continue
      last = line.t
      cmd = yield from self.read_command(ch, par)
      if cmd is None:
        continue
      yield from self.answer(cmd)
      last = line.t

  def read_char_started(self):
    """The start bit is already on the line (just observed); same as read_char without the wait."""
    line = self.line
    t0 = line.t
    yield BIT // 2
    bits = []
    for _ in range(9):
      yield BIT
      bits.append(0 if line.spacing else 1)
    yield BIT // 2
    c = value_lsb(bits[:7])
    return chr(c), t0, bits[7] == even_parity(c) and bits[8] == 1

  def read_command(self, first, par):
    line = self.line
    text = first
    ok = bool(par)
    t_end = line.t
    while not text.endswith("!") and len(text) < 8:
      yield lambda: line.spacing or line.t - t_end > ms(2)
      if not line.spacing:
        return None
      ch, t0, p = yield from self.read_char()
      if ch is None:
        return None
      ok &= bool(p)
      text += ch
      t_end = line.t
    self.t_cmd_end = line.t
    entry = {"text": text, "parity_ok": ok}
    self.log.append(entry)
    if not ok or not text.endswith("!"):
      entry["ignored"] = "parity"
      return None
    if text[0] != self.addr and text[0] != "?":
      entry["ignored"] = "address"
      self.awake = False
      return None
    return text[1:-1]

  def answer(self, cmd):
    line = self.line
    plan = self.plan[self.k] if self.k < len(self.plan) else {}
    self.k += 1
    text, self.crc = sensor_response(self.addr, cmd, self.crc, self.ident, self.value)
    if text is None or plan.get("silent"):
      return
    if plan.get("wrong_addr"):
      text = plan["wrong_addr"] + text[1:]
    if plan.get("truncate") is not None:
      text = text[:plan["truncate"]]
    line.node = "M"
    yield max(1, ms(plan.get("delay_ms", 9.0)) - (line.t - self.t_cmd_end))
    for i, ch in enumerate(text):
      yield from node_frame(line, ch, bad_parity=(i == plan.get("bad_parity_at")))
      line.node = "M"
      if plan.get("gap_ms") and i == plan.get("gap_after", -1):
        yield ms(plan["gap_ms"])
    line.node = None
    self.log[-1]["response"] = text


# ---- Firmware: engine 0, the physical layer ---------------------------------------------------------
# Engine 0 runs at DIV 2500 (41.67 us per tick, 20 ticks per bit) with an OSR threshold of 8 (SHIFTCFG 8).
# Logical pin 0 is the line (pad uio[0], chip polarity 1 = marking) with its output enable; logical input 0
# reads it. It executes the operation words that engine 1 pushes to its TX FIFO: the low 8 bits are the
# address of the handler (OUT pc), the rest is the parameter. Replies go to engine 1's TX FIFO.
#   drive0/drive1  n<<8      drive spacing / marking for n+6 ticks, leave the line driven
#   release        n<<8      release the line, wait n+2 ticks
#   txc            (c<<1|last)<<8   send character c with even parity; release the line after it if last
#   setcmd         (next word) store a command word in Y: characters as bytes (c<<1)|last, first at bit 0
#   txcmd          send the stored command, release the line after the last character
#   rxc            n<<8      wait at most n ticks for a start bit; reply 1: ticks left (0xFFFFFFFF on timeout),
#                  reply 2 (not on timeout): frame word, bit 31 odd parity of the 8 bits, bit 30 stop, bit 29
#                  parity bit, bits 28..22 data d6..d0
#   lowrun         n<<8      wait for spacing, then reply 1 if it lasted at least n ticks (and ended), else 0
#   markrun        n<<8      reply 1 if the line stays marking for n ticks, 0 if spacing starts first
DIV0 = 2500
TICK = DIV0
SHIFTCFG0 = 8
SHIFTCFG1 = (1 << 5) | (1 << 13)  # engine 1: OSR and ISR shift left


def phy_prog():
  p = Prog()
  p.set("pindirs", 0)
  p.label("main").pull()
  p.out("pc", 8)
  p.label("setcmd").pull()
  p.mov("y", "none", "osr")
  p.jmp("always", "main")
  p.label("drive0").set("pins", 0)
  p.jmp("always", "dcom")
  p.label("drive1").set("pins", 1)
  p.label("dcom").out("x", 16)
  p.set("pindirs", 1)
  p.label("dl").jmp("x--", "dl")
  p.jmp("always", "main")
  p.label("release").out("x", 16)
  p.set("pindirs", 0)
  p.label("rl").jmp("x--", "rl")
  p.jmp("always", "main")
  # lowrun and markrun
  p.label("lowrun").out("x", 16)
  p.mov("t", "none", "x")
  p.wait(0, "pin", 0)
  p.wait(1, "pin", 0, tmo=True)
  p.jmp("to", "lrbrk")
  p.set("x", 0)
  p.jmp("always", "rep")
  p.label("lrbrk").wait(1, "pin", 0)
  p.set("x", 1)
  p.label("rep").mov("isr", "none", "x")
  p.push(other=True)
  p.jmp("always", "main")
  p.label("markrun").out("x", 16)
  p.mov("t", "none", "x")
  p.wait(0, "pin", 0, tmo=True)
  p.set("x", 0)
  p.jmp("to", "mrhit")
  p.jmp("always", "rep")
  p.label("mrhit").set("x", 1)
  p.jmp("always", "rep")
  # characters out: 20 ticks per bit
  p.label("txc").mov("osr", "none", "osr")
  p.jmp("always", "drv")
  p.label("txcmd").mov("osr", "none", "y")
  p.label("drv").set("pins", 1)
  p.set("pindirs", 1)
  p.label("char").set("t", 0)
  p.out("x", 1)
  p.mov("isr", "none", "x")
  p.set("pins", 0, delay=18)
  p.label("bit").out("x", 1)
  p.mov("pins", "none", "x")
  p.jmp("!x", "z")
  p.mov("x", "none", "t")
  p.add("x", 1)
  p.mov("t", "none", "x")
  p.label("j").jmp("!osre", "bit", delay=13)
  p.mov("x", "none", "isr")
  p.mov("pins", "none", "t", delay=19)
  p.set("pins", 1, delay=19)
  p.jmp("!x", "more")
  p.set("pindirs", 0)
  p.jmp("always", "main")
  p.label("more").mov("x", "none", "osr")
  p.jmp("!x", "main")
  p.mov("osr", "none", "osr")
  p.jmp("always", "char")
  p.label("z").jmp("always", "j", delay=2)
  # characters in: sample every 20 ticks from 29 ticks after the start edge
  p.label("rxc").out("x", 16)
  p.mov("t", "none", "x")
  p.wait(0, "pin", 0, tmo=True)
  p.jmp("to", "rxto")
  p.mov("isr", "none", "t")
  p.push(other=True)
  p.set("t", 0)
  p.mov("osr", "none", "osr", delay=23)
  p.label("rb").in_("pins", 1)
  p.jmp("pin", "one")
  p.jmp("always", "rj", delay=2)
  p.label("one").mov("x", "none", "t")
  p.add("x", 1)
  p.mov("t", "none", "x")
  p.label("rj").out("null", 1)
  p.jmp("!osre", "rb", delay=13)
  p.in_("pins", 1)
  p.mov("x", "none", "t")
  p.in_("x", 1)
  p.push(other=True)
  p.jmp("always", "main")
  p.label("rxto").set("x", 0)
  p.mov("isr", "invert", "x")
  p.push(other=True)
  p.jmp("always", "main")
  return p


PHY = phy_prog()
OP = PHY.labels
PHY_WORDS = PHY.words()


def op0(p, name):
  p.set("x", OP[name])
  p.mov("isr", "none", "x")
  p.push(other=True)


def op16(p, name, n):
  p.set("x", n)
  p.mov("isr", "none", "x")
  p.set("x", OP[name])
  p.in_("x", 8)
  p.push(other=True)


# Timing constants in engine-0 ticks (measured on the line; see the scenarios' checks).
N_BREAK = 293  # spacing 12.46 ms (299 ticks); the standard asks for at least 12 ms
N_MARK = 199  # marking 8.75 ms before the first command character
N_FIRST = 408  # wait 17.0 ms for the first response character (at least 16.67 ms, section 7.2)
N_NEXT = 210  # wait 8.75 ms of marking for the next response character (8.33 ms, section 7.2)
N_GAP_NORESP = 1032  # then 43 ms of silence: the retry starts about 60 ms after the command (16.67 to 87 ms)
N_GAP_INVALID = 480  # 20 ms after an invalid response has ended
K_FIRST, K_FIRST_NOBREAK = 9, 10  # attempts left: three sequences of three; a break at 9, 6 and 3
STATUS_OK, STATUS_FAIL, STATUS_GIVEUP = 0x100, 0x200, 0x300


# ---- Firmware: engine 1, data recorder ---------------------------------------------------------------

def recorder_prog():
  """Engine 1 (SHIFTCFG 0x2020). The host pushes a control word (K_FIRST, or K_FIRST_NOBREAK to skip the
  break of the first attempt) and the command word (characters as bytes (c<<1)|last, first at bit 0).
  The engine sends the command, collects the response, and pushes to the RX FIFO every response
  character, STATUS_FAIL for each failed attempt, and STATUS_OK|K (K = attempts left) when a response
  ending in <LF> arrives with good parity and framing and the sensor's address, or STATUS_GIVEUP after
  nine attempts. T holds K, Y the address."""
  p = Prog()
  p.label("start").pull()
  p.mov("t", "none", "osr")
  op0(p, "setcmd")
  p.pull()
  p.mov("isr", "none", "osr")
  p.push(other=True)
  p.out("null", 24)
  p.out("x", 7)
  p.mov("y", "none", "x")
  p.label("att").mov("x", "none", "t")
  p.add("x", -K_FIRST_NOBREAK)
  p.jmp("!x", "nob")
  for k in (9, 6, 3):
    p.mov("x", "none", "t")
    p.add("x", -k)
    p.jmp("!x", "brk")
  p.jmp("always", "send")
  p.label("nob").set("x", K_FIRST)
  p.mov("t", "none", "x")
  p.jmp("always", "send")
  p.label("brk")
  op16(p, "drive0", N_BREAK)
  op16(p, "drive1", N_MARK)
  p.label("send")
  op0(p, "txcmd")
  op16(p, "rxc", N_FIRST)
  p.pull()
  p.mov("x", "none", "osr")
  p.add("x", 1)
  p.jmp("!x", "noresp")
  p.pull()
  p.out("x", 2)
  p.add("x", -1)
  p.jmp("!x", "ok1")
  p.jmp("always", "drain")
  p.label("ok1").out("null", 1)
  p.out("x", 7)
  p.jmp("x!=y", "drain")
  p.mov("isr", "none", "x")
  p.push()
  p.label("more")
  op16(p, "rxc", N_NEXT)
  p.pull()
  p.mov("x", "none", "osr")
  p.add("x", 1)
  p.jmp("!x", "cut")
  p.pull()
  p.out("x", 2)
  p.add("x", -1)
  p.jmp("!x", "ok2")
  p.jmp("always", "drain")
  p.label("ok2").out("null", 1)
  p.out("x", 7)
  p.mov("isr", "none", "x")
  p.push()
  p.add("x", -10)
  p.jmp("!x", "done")
  p.jmp("always", "more")
  p.label("done").mov("x", "none", "t")
  p.add("x", STATUS_OK)
  p.mov("isr", "none", "x")
  p.push()
  p.jmp("always", "start")
  p.label("drain")
  op16(p, "rxc", N_NEXT)
  p.pull()
  p.mov("x", "none", "osr")
  p.add("x", 1)
  p.jmp("!x", "cut")
  p.pull()
  p.jmp("always", "drain")
  p.label("cut")
  op16(p, "release", N_GAP_INVALID)
  p.jmp("always", "fail")
  p.label("noresp")
  op16(p, "release", N_GAP_NORESP)
  p.label("fail").set("x", STATUS_FAIL)
  p.mov("isr", "none", "x")
  p.push()
  p.mov("x", "none", "t")
  p.add("x", -1)
  p.mov("t", "none", "x")
  p.jmp("!x", "giveup")
  p.jmp("always", "att")
  p.label("giveup").set("x", STATUS_GIVEUP)
  p.mov("isr", "none", "x")
  p.push()
  p.jmp("always", "start")
  return p


# ---- Firmware: engine 1, sensor ---------------------------------------------------------------------

N_BREAK_MIN = 240  # a spacing run of at least 10 ms is a break (not below 6.5 ms, always above 12 ms)
N_MARK_MIN = 188  # 7.83 ms of marking: 8.33 ms less the 0.4 ms tolerance
N_WAKE = 2400  # 100 ms to the first command character
N_CHAR = 56  # 2.3 ms to the next command character (at most 1.66 ms is allowed)
N_RESP = 190  # marking before the response, about 8.5 ms after the command's stop bit
SENSOR_N_VALUES = 1
REQ_IDENT, REQ_VALUES = 0x401, 0x402  # words to the host: send the body of the response now


def send_char(p, flag=0, feed=True):
  """x holds a 7-bit character: feed it to the CRC unit (8 bits, the eighth is 0) and send it."""
  if feed:
    p.mov("lsr", "none", "x")
    p.wait(1, "lane", isa.LANE_FLAGS["lsr_empty"])
  p.mov("isr", "none", "x")
  p.set("x", (flag << 8) | OP["txc"])
  p.in_("x", 9)
  p.push(other=True)


def sensor_prog(addr="0", n_values=SENSOR_N_VALUES):
  """Engine 1 (SHIFTCFG 0x2020) with lane 1 as a CRC unit (polynomial 0x8005, width 16, 8-bit LSR fed
  LSB first). Sleeps until a break and 7.83 ms of marking, then reads the address and the command; the
  letters between them are packed into Y and compared with the commands. It answers its own address (and
  "?") to "!", "I!", "M!", "MC!", "D0!". The identification body (after the address) and the D0 values
  come from the host through the TX FIFO as words, first character in bits 31:24, ended by a zero byte.
  Before it answers I! or D0! it pushes REQ_IDENT or REQ_VALUES to the RX FIFO, and the host then provides
  the words (the engine's TX FIFO holds only those, since no reply from engine 0 is outstanding).
  T is 1 after MC, 0 after M: a D0 response then carries the CRC."""
  a = ord(addr)
  p = Prog()
  p.lane("tx")
  p.lane("crcon")
  p.set("t", 0)
  p.label("sleep")
  op16(p, "lowrun", N_BREAK_MIN)
  p.pull()
  p.mov("x", "none", "osr")
  p.jmp("!x", "sleep")
  op16(p, "markrun", N_MARK_MIN)
  p.pull()
  p.mov("x", "none", "osr")
  p.jmp("!x", "sleep")
  p.label("cmd")
  op16(p, "rxc", N_WAKE)
  p.pull()
  p.mov("x", "none", "osr")
  p.add("x", 1)
  p.jmp("!x", "sleep")
  p.pull()
  p.out("x", 2)
  p.add("x", -1)
  p.jmp("!x", "c1")
  p.jmp("always", "drain")
  p.label("c1").out("null", 1)
  p.out("x", 7)
  p.add("x", -a)
  p.jmp("!x", "mine")
  p.add("x", a - ord("?"))
  p.jmp("!x", "mine")
  p.jmp("always", "sleep")
  p.label("mine").set("y", 0)
  p.label("chr")
  op16(p, "rxc", N_CHAR)
  p.pull()
  p.mov("x", "none", "osr")
  p.add("x", 1)
  p.jmp("!x", "cmd")
  p.pull()
  p.out("x", 2)
  p.add("x", -1)
  p.jmp("!x", "c2")
  p.jmp("always", "drain")
  p.label("c2").out("null", 1)
  p.out("x", 7)
  p.add("x", -ord("!"))
  p.jmp("!x", "term")
  p.add("x", ord("!"))
  p.mov("isr", "none", "y")
  p.in_("x", 8)
  p.mov("y", "none", "isr")
  p.jmp("always", "chr")
  p.label("drain")
  op16(p, "rxc", N_CHAR)
  p.pull()
  p.mov("x", "none", "osr")
  p.add("x", 1)
  p.jmp("!x", "cmd")
  p.pull()
  p.jmp("always", "drain")
  # command dispatch on the packed letters
  p.label("term")
  p.mov("x", "none", "y")
  p.jmp("!x", "k_ack")
  for name, key in (("k_id", ord("I")), ("k_m", ord("M")), ("k_mc", (ord("M") << 8) | ord("C")),
                    ("k_d0", (ord("D") << 8) | ord("0"))):
    p.mov("x", "none", "y")
    p.add("x", -key)
    p.jmp("!x", name)
  p.jmp("always", "cmd")
  p.label("k_ack").set("y", 0)
  p.jmp("always", "resp")
  p.label("k_id").set("x", REQ_IDENT)
  p.mov("isr", "none", "x")
  p.push()
  p.set("y", 1)
  p.jmp("always", "resp")
  p.label("k_m").set("t", 0)
  p.set("y", 2)
  p.jmp("always", "resp")
  p.label("k_mc").set("t", 1)
  p.set("y", 2)
  p.jmp("always", "resp")
  p.label("k_d0").set("x", REQ_VALUES)
  p.mov("isr", "none", "x")
  p.push()
  p.set("y", 3)
  # response: marking, then address, then the body of the command
  p.label("resp")
  op16(p, "drive1", N_RESP)
  p.lane("clrcrc")
  p.set("x", a)
  send_char(p)
  p.jmp("!y", "crlf")
  p.add("y", -1)
  p.jmp("!y", "body")
  p.add("y", -1)
  p.jmp("!y", "meas")
  p.label("body").pull()
  p.label("bl").out("x", 8)
  p.jmp("!x", "bend")
  send_char(p)
  p.jmp("!osre", "bl")
  p.jmp("always", "body")
  p.label("bend").mov("x", "none", "t")
  p.jmp("!x", "crlf")
  p.mov("x", "none", "y")
  p.jmp("!x", "crlf")
  p.mov("osr", "reverse", "crc")
  p.out("x", 4)
  p.add("x", 0x40)
  send_char(p, feed=False)
  p.set("y", 1)
  p.label("cl").out("x", 6)
  p.add("x", 0x40)
  send_char(p, feed=False)
  p.jmp("y--", "cl")
  p.jmp("always", "crlf")
  p.label("meas").set("y", 2)
  p.label("zl").set("x", ord("0"))
  send_char(p)
  p.jmp("y--", "zl")
  p.set("x", ord("0") + n_values)
  send_char(p)
  p.label("crlf").set("x", ord("\r"))
  send_char(p, feed=False)
  p.set("x", ord("\n"))
  send_char(p, flag=1, feed=False)
  p.jmp("always", "cmd")
  return p


# ---- Scenarios ----------------------------------------------------------------------------------------

def cmd_word(text):
  """Command characters as bytes (c << 1) | last, first character in bits 7:0 (at most four)."""
  assert 1 <= len(text) <= 4 and text.endswith("!")
  w = 0
  for i, ch in enumerate(text):
    w |= ((ord(ch) << 1) | int(i == len(text) - 1)) << (8 * i)
  return w


def body_words(text):
  """Characters of a response body, first in bits 31:24, ended by a zero byte, padded to words."""
  data = text.encode("ascii") + b"\0"
  data += b"\0" * (-len(data) % 4)
  return [int.from_bytes(data[i:i + 4], "big") for i in range(0, len(data), 4)]


async def chip_setup(rig, fw1, crc_lane=False):
  await rig.owner(7, 0, 0)  # uio[0] = the line, driven by engine 0 logical pin 0
  await rig.insel(0, 0, 5)  # engine 0 logical input 0 = uio_in[0]
  await rig.engine_cfg(0, DIV0, SHIFTCFG0)
  await rig.engine_cfg(1, 1, SHIFTCFG1)
  if crc_lane:
    code = lct.nrz()
    await lane_setup(rig, 1, code.tx.table, code.outmap, p=1, lsr_t=8, lsb_first=True, crc=(0x8005, 16),
                     pin_a=6, pin_b=7)
  await rig.load(0, PHY_WORDS)
  await rig.load(1, fw1)


def first_event(seg):
  return seg["break_start"] if seg["break"] is not None else seg["starts"][0]


async def scn_recorder(rig, cmds=(("0!", False),), plan=(), ident=IDENT, value=VALUE, addr="0"):
  """The chip as data recorder sends each command (text, skip the first break) to a sensor model that
  answers per `plan`; the host reads the response characters and the status words. Checks the chip's
  waveform against the standard (break, marking, parity, gaps, release) and returns the observables."""
  line = SdiLine(rig)
  sensor = SensorModel(line, addr, plan, ident, value)
  await chip_setup(rig, recorder_prog().words())
  await rig.start(0)
  await rig.start(1)
  host = []
  for text, nobreak in cmds:
    await rig.tx_put_when_space(1, K_FIRST_NOBREAK if nobreak else K_FIRST)
    await rig.tx_put_when_space(1, cmd_word(text))
    words = []
    for _ in range(2000):
      await rig.cycle(60000)
      words += await rig.rx_drain(1)
      if words and words[-1] & 0xF00 in (STATUS_OK, STATUS_GIVEUP):
        break
    assert words and words[-1] & 0xF00 in (STATUS_OK, STATUS_GIVEUP), words
    host.append(words)
    await rig.cycle(ms(2))
  await rig.cycle(ms(5))
  segs = decode_chip(line)
  assert line.contention == 0, line.contention
  assert await rig.err() == 0
  tx = []
  for s in segs:
    assert s["parity_ok"] and s["stop_ok"], s
    assert s["break"] is None or s["break"] >= ms(12), s
    if s["break"] is not None:
      assert s["mark"] >= ms(8.33), s
    assert s["max_gap"] <= ms(1.66), s
    assert s["release"] is not None and s["release"] <= ms(7.5), s
    tx.append({k: s[k] for k in ("break", "mark", "text", "max_gap", "release")})
  # Retry rules (section 7.2) for the transmissions of each command.
  k = 0
  for (text, nobreak), words in zip(cmds, host):
    n = sum(1 for w in words if w & 0xF00 == STATUS_FAIL) + 1
    mine = segs[k:k + n]
    k += n
    assert len(mine) == n and all(s["text"].endswith(text) for s in mine), (text, mine)
    for i, s in enumerate(mine):
      sequence_start = i % 3 == 0 and not (nobreak and i == 0)
      assert (s["break"] is not None) == sequence_start, (i, s)
    for prev, s in zip(mine, mine[1:]):
      if s["break"] is None:
        assert ms(16.67) <= first_event(s) - prev["last_end"] <= ms(87), first_event(s) - prev["last_end"]
    for i in range(0, n, 3):
      brk = mine[i]
      if i + 2 < n and brk["break"] is not None:
        assert first_event(mine[i + 2]) - (brk["break_start"] + brk["break"]) > ms(100)
  assert k == len(segs), (k, len(segs))
  return {"host": host, "tx": tx, "sensor_saw": [(e["text"], e["parity_ok"], e.get("ignored")) for e in sensor.log]}


async def scn_sensor(rig, steps, addr="0", ident=IDENT, value=VALUE):
  """A recorder model sends each step {break_ms, mark_ms, text, bad_parity_at}; the chip answers as a sensor
  with address `addr`. The host provides the identification and value strings when the chip asks. Each
  step records the decoded response (None for silence) and checks it against the standard."""
  line = SdiLine(rig)
  rec = RecorderModel(line)
  await chip_setup(rig, sensor_prog(addr).words(), crc_lane=True)
  await rig.start(1)
  await rig.start(0)
  queue = []
  results = []
  crc = False
  starts = []

  async def service(clocks):
    done = 0
    while done < clocks:
      await rig.cycle(3000)
      done += 3000
      for w in await rig.rx_drain(1):
        assert w in (REQ_IDENT, REQ_VALUES), hex(w)
        queue.extend(body_words(ident if w == REQ_IDENT else value))
      if queue and (await rig.levels())["tx1"] < rig.fifo_depth:
        await rig.tx_put(1, queue.pop(0))

  for st in steps:
    t_start = rig.t
    proc = Proc(rig, rec.send(st.get("break_ms", 12.5), st.get("mark_ms", 8.4), st["text"], st.get("bad_parity_at")))
    while not proc.done:
      await service(3000)
    text, _, t_end = rec.log[-1]
    cmd = text[1:-1]
    expect = None
    if st.get("respond", True):
      expect, crc = sensor_response(addr, cmd, crc, ident, value)
    await service(ms(15.4) + 10 * BIT * len(expect or "") + ms(12))
    results.append({"text": text, "t_end": t_end, "expect": expect, "t_next": rig.t})
  await rig.cycle(ms(3))
  segs = decode_chip(line)
  assert line.contention == 0, line.contention
  assert await rig.err() == 0
  view = []
  for i, r in enumerate(results):
    mine = [s for s in segs if r["t_end"] - ms(1) <= s["t_on"] < r["t_next"] - ms(1)]
    assert len(mine) <= 1, (r, mine)
    if r["expect"] is None:
      assert not mine, (r["text"], mine)
      view.append({"text": r["text"], "response": None})
      continue
    assert len(mine) == 1, (r, segs)
    s = mine[0]
    assert s["break"] is None and s["text"] == r["expect"], (s["text"], r["expect"])
    assert s["parity_ok"] and s["stop_ok"] and s["max_gap"] <= ms(1.66), s
    assert ms(8.33 - 0.4) <= s["starts"][0] - r["t_end"] <= ms(15.0 + 0.4), s["starts"][0] - r["t_end"]
    assert s["release"] <= ms(7.5 + 0.4), s
    view.append({"text": r["text"], "response": s["text"], "parity_ok": s["parity_ok"], "max_gap": s["max_gap"] <= ms(1.66)})
  return {"steps": view}
