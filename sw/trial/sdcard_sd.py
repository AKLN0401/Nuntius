"""SD card in native SD bus mode (CMD line), chip as host. Flexibility-trial protocol `sdcard_sd`.

Payload e2403cde33fe4128 rides in the arguments of two commands: CMD32 (ERASE_WR_BLK_START_ADDR) carries
e2403cde and CMD33 (ERASE_WR_BLK_END_ADDR) carries 33fe4128, sent after the card has been taken through
identification to the transfer state (CMD0, CMD8, CMD55/ACMD41, CMD2, CMD3, CMD7).

Firmware (one engine): a generic command engine. Per command the host pushes three TX words: header (0 = no
response, 46 = 48-bit response, 134 = 136-bit response; the value is the number of bits after the start bit
minus 1), command bits 47:16, command bits 15:0. The firmware sends the 48 bits, releases CMD, waits up to
WAIT_CLOCKS clocks for a start bit, shifts in the rest of the response (autopush every 32 bits, the remainder
pushed at the end; 0xFFFFFFFF pushed on timeout) and gives 16 clocks before the next command.
Logical outputs: pin 0 CLK (pad 0, uo_out[0]), pin 1 CMD (pad 7, uio[0], output enable by pindirs bit 1);
logical input 0 is CMD (INSEL pad 5, uio_in[0]).

The card model is written from the SD Physical Layer Simplified Specification (command format, R1, R2, R3,
R6, R7, card states, Ncr, Ncc, 74 initialization clocks, 400 kHz identification clock); the bus checker
works on the CLK/CMD samples only and shares no code with the card model or with any sigrok decoder.

Reused from pre-draw code: protocols.Prog, protocols_serial.collect_rx, uniq, SHIFTCFG_I2C_MASTER,
protocols_storage.sd_crc7, sd_command_frame, CLK_MHZ.
"""

import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))

from protocols import Prog  # noqa: E402
from protocols_serial import SHIFTCFG_I2C_MASTER, collect_rx, uniq  # noqa: E402
from protocols_storage import CLK_MHZ, sd_command_frame, sd_crc7  # noqa: E402

PAYLOAD = bytes.fromhex("e2403cde33fe4128")

SD_DIV = 3
SD_H = 31  # 2 * H + 3 = 65 ticks of 3 clocks per bit: 307.7 kHz, inside the 100-400 kHz identification range
SHIFTCFG = SHIFTCFG_I2C_MASTER | (1 << 14)  # ISR autopush at the default threshold of 32
INIT_CLOCKS = 80
WAIT_CLOCKS = 72  # the spec allows 2 to 64 clocks (Ncr)
GAP_CLOCKS = 16  # the spec requires at least 8 (Ncc)
OE_DRIVE, OE_RELEASE = 0b11, 0b01

NONE, SHORT, LONG = 0, 46, 134
RESP_WORDS = {NONE: 0, SHORT: 2, LONG: 5}
TIMEOUT_WORD = 0xFFFFFFFF


def st(clk, cmd):
  return clk | (cmd << 1)


def clock_pulse(p, h):
  p.set("pins", st(1, 1), delay=h - 1)
  p.set("pins", st(0, 1), delay=h - 1)


def tx_bits(p, h):
  """Send the bits left in the OSR, MSB first. CMD changes with the falling CLK edge."""
  n = uniq("tb")
  p.label(n + "bit").out("y", 1)
  p.jmp("!y", n + "b0")
  p.set("pins", st(0, 1), delay=h - 1)
  p.set("pins", st(1, 1), delay=h - 2)
  p.jmp("!osre", n + "bit")
  p.jmp("always", n + "end")
  p.label(n + "b0").set("pins", st(0, 0), delay=h - 1)
  p.set("pins", st(1, 0), delay=h - 2)
  p.jmp("!osre", n + "bit")
  p.label(n + "end").set("pins", st(0, 1), delay=h - 1)


def sd_cmd_prog(h=SD_H):
  p = Prog()
  p.set("pindirs", OE_RELEASE)
  p.set("pins", st(0, 1))
  p.set("y", INIT_CLOCKS - 1)
  p.label("init")
  clock_pulse(p, h)
  p.jmp("y--", "init")
  p.label("main").pull()
  p.out("x", 32)
  p.pull()
  p.set("pindirs", OE_DRIVE)
  tx_bits(p, h)
  p.pull()
  p.out("null", 16)
  tx_bits(p, h)
  p.set("pindirs", OE_RELEASE)
  p.jmp("!x", "gap")
  p.set("y", WAIT_CLOCKS - 1)
  p.label("wait").set("pins", st(0, 1), delay=h - 1)
  p.set("pins", st(1, 1), delay=h - 2)
  p.jmp("pin", "miss", pin=0)
  p.label("cap").set("pins", st(0, 1), delay=h - 1)
  p.set("pins", st(1, 1), delay=h - 3)
  p.in_("pins", 1)
  p.jmp("x--", "cap")
  p.push()
  p.jmp("always", "gap")
  p.label("miss").jmp("y--", "wait")
  p.set("y", 0)
  p.mov("isr", "invert", "y")
  p.push()
  p.label("gap").set("y", GAP_CLOCKS - 1)
  p.label("g")
  clock_pulse(p, h)
  p.jmp("y--", "g")
  p.jmp("always", "main")
  return p.words()


# ---- Card model ------------------------------------------------------------------------------

R1_APP_CMD = 1 << 5
R1_READY = 1 << 8
S_IDLE, S_READY, S_IDENT, S_STBY, S_TRAN = 0, 1, 2, 3, 4
OCR_VOLTAGE = 0x00FF8000
RCA = 0x59B4
CID = bytes([0x03, 0x53, 0x44, 0x4E, 0x55, 0x4E, 0x54, 0x31, 0x10, 0x00, 0x00, 0x12, 0x34, 0x00, 0x7A])


def bits_of(value, n):
  return [(value >> (n - 1 - i)) & 1 for i in range(n)]


def to_int(bits):
  v = 0
  for b in bits:
    v = (v << 1) | b
  return v


def r_with_crc(index, arg):
  """48-bit R1, R6 or R7: start 0, transmission 0, index, 32 bit argument, CRC7, end 1."""
  body = bytes([index]) + arg.to_bytes(4, "big")
  return [0, 0] + bits_of(index, 6) + bits_of(arg, 32) + bits_of(sd_crc7(body), 7) + [1]


def r3(ocr):
  return [0, 0] + [1] * 6 + bits_of(ocr, 32) + [1] * 8


def r2(cid):
  crc = sd_crc7(cid)
  return [0, 0] + [1] * 6 + bits_of(int.from_bytes(cid, "big"), 120) + bits_of(crc, 7) + [1]


class SdBusCard:
  """SD memory card on the CMD line of the native SD bus (SDHC, version 2). CMD is uio[0]: the line is
  the chip's output while its output enable is set, else the card's response bit or the pull-up (1).
  ncr is the number of clocks from the command's end bit to the response's start bit (2 to 64). busy is
  the number of ACMD41 answered with the busy bit clear. The card samples CMD on rising CLK edges and
  changes it tv cycles after one. CLK is output pad 0."""

  def __init__(self, rig, ncr=5, busy=1, tv=1, clk_pad=0, cmd_bit=0):
    self.ncr, self.busy, self.tv = ncr, busy, tv
    self.clk_pad, self.cmd_bit = clk_pad, cmd_bit
    self.level = 1
    self.pending = None
    self.prev_clk = 0
    self.prev_rise = None
    self.init_clocks = 0
    self.frame = None  # bits of the command being received
    self.tx = []  # response bits still to send
    self.wait = None  # rising edges until the response starts
    self.response = None
    assert 2 <= ncr <= 64
    self.state, self.app, self.acmd41_n, self.hcs = S_IDLE, False, 0, 0
    self.erase = {}
    self.log = []
    self.errors = []
    self.levels = []  # CMD level the card applies in each cycle, for the pin capture
    self.rig = rig
    rig.drive_uio(cmd_bit, 1)
    rig.devices.append(self)

  def status(self, state, extra=0):
    return (state << 9) | R1_READY | extra

  def command(self, frame):
    idx = frame[0] & 0x3F
    arg = int.from_bytes(bytes(frame[1:5]), "big")
    crc_ok = frame[5] == ((sd_crc7(frame[:5]) << 1) | 1)
    app, self.app = self.app, False
    self.log.append(("CMD", idx, arg, crc_ok))
    if not crc_ok:
      self.errors.append("command CRC7 wrong for CMD%d" % idx)
      return None
    st_ = self.state
    if idx == 0:
      self.state, self.acmd41_n = S_IDLE, 0
      return None
    if idx == 55 and st_ in (S_IDLE, S_READY, S_STBY, S_TRAN):
      self.app = True
      return r_with_crc(55, self.status(st_, R1_APP_CMD))
    if app and idx == 41 and st_ == S_IDLE:
      self.acmd41_n += 1
      self.hcs = (arg >> 30) & 1
      if self.acmd41_n > self.busy:
        self.state = S_READY
        return r3((1 << 31) | (self.hcs << 30) | OCR_VOLTAGE)
      return r3(OCR_VOLTAGE)
    if app:
      return None
    if idx == 8 and st_ == S_IDLE:
      if (arg >> 8) & 0xF != 1:
        return None
      return r_with_crc(8, arg & 0xFFF)
    if idx == 2 and st_ == S_READY:
      self.state = S_IDENT
      return r2(CID)
    if idx == 3 and st_ in (S_IDENT, S_STBY):
      self.state = S_STBY
      return r_with_crc(3, (RCA << 16) | (st_ << 9) | R1_READY)
    if idx == 7 and st_ in (S_STBY, S_TRAN) and arg >> 16 == RCA:
      self.state = S_TRAN
      return r_with_crc(7, self.status(st_))
    if idx in (32, 33) and st_ == S_TRAN:
      self.erase[idx] = arg
      return r_with_crc(idx, self.status(st_))
    return None

  def step(self, rig):
    clk = rig.pad_out(self.clk_pad)
    chip_oe = (rig.uio_oe >> self.cmd_bit) & 1
    rising = self.prev_clk == 0 and clk == 1
    if rising:
      if self.prev_rise is not None:
        gap = rig.t - self.prev_rise
        if gap * 400000 < CLK_MHZ * 1000000 and self.state != S_STBY and self.state != S_TRAN:
          self.errors.append("CLK faster than 400 kHz during identification, t=%d" % rig.t)
        if gap * 25000000 < CLK_MHZ * 1000000:
          self.errors.append("CLK faster than 25 MHz, t=%d" % rig.t)
      self.prev_rise = rig.t
      if chip_oe and self.tx:
        self.errors.append("CMD contention, t=%d" % rig.t)
      bus = (rig.uio_out >> self.cmd_bit) & 1 if chip_oe else self.level
      if self.wait is not None:
        self.wait -= 1
        if self.wait == 0:
          self.wait, self.tx = None, self.response
      if self.tx:
        self.pending = (rig.t + self.tv, self.tx.pop(0))
      elif self.frame is not None:
        self.frame.append(bus)
        if len(self.frame) == 48:
          bits, self.frame = self.frame, None
          self.receive(bits)
      elif bus == 0 and chip_oe:
        self.frame = [0]
      elif bus == 1 and not self.log:
        self.init_clocks += 1
    if self.pending is not None and rig.t >= self.pending[0]:
      self.level = self.pending[1]
      rig.drive_uio(self.cmd_bit, self.level)
      self.pending = None
    self.levels.append(self.level)
    self.prev_clk = clk

  def receive(self, bits):
    if bits[1] != 1 or bits[-1] != 1:
      self.errors.append("command frame without transmission bit 1 or end bit 1")
      return
    frame = [to_int(bits[i:i + 8]) for i in range(0, 48, 8)]
    if self.init_clocks < 74 and not self.log:
      self.errors.append("first command after only %d clocks" % self.init_clocks)
    resp = self.command(frame)
    if resp is not None:
      self.response, self.wait = resp, self.ncr - 1


# ---- Host side ---------------------------------------------------------------------------------

def resp_kind(idx):
  if idx == 0:
    return NONE
  if idx == 2:
    return LONG
  return SHORT


def command_words(idx, arg, kind):
  frame = int.from_bytes(bytes(sd_command_frame(idx, arg)), "big")
  return [kind, frame >> 16, frame & 0xFFFF]


def response_bits(words, kind):
  """Bits after the start bit, from the pushed RX words."""
  if kind == SHORT:
    return bits_of(words[0], 32) + bits_of(words[1] & 0x7FFF, 15)
  return sum((bits_of(w, 32) for w in words[:4]), []) + bits_of(words[4] & 0x7F, 7)


async def send(rig, idx, arg):
  """One command through the firmware. Returns the response as a bit list starting after the start bit,
  or None for no response."""
  kind = resp_kind(idx)
  for w in command_words(idx, arg, kind):
    await rig.tx_put_when_space(0, w)
  if kind == NONE:
    return None
  got = []
  await collect_rx(rig, 0, got, 1, 400 * 65 * SD_DIV)
  assert got[0] != TIMEOUT_WORD, "no response to CMD%d" % idx
  await collect_rx(rig, 0, got, RESP_WORDS[kind], 500 * 65 * SD_DIV)
  return response_bits(got, kind)


# ---- Bus checker -----------------------------------------------------------------------------

def bus_samples(rig, card):
  """(clk, cmd) per cycle: CMD is the chip's output while its enable is set, else the card's level."""
  out = []
  skip = len(rig.trace) - len(card.levels)  # cycles before the card model existed
  for i, (uo, uio_out, uio_oe) in enumerate(rig.trace):
    card_level = card.levels[i - skip - 1] if i > skip else 1
    cmd = (uio_out & 1) if uio_oe & 1 else card_level
    out.append((uo & 1, cmd))
  return out


def rising_bits(samples):
  """CMD value in the cycle of each rising CLK edge, with the cycle index."""
  prev, out = 0, []
  for i, (clk, cmd) in enumerate(samples):
    if clk == 1 and prev == 0:
      out.append(cmd)
    prev = clk
  return out


def check_bus(samples):
  """Parse the CMD line as the specification defines it. Returns [(index, argument, response)] with the
  response as an integer (None when absent) and asserts framing, CRC7 and the Ncr and Ncc limits."""
  bits = rising_bits(samples)
  pos, out, app = 0, [], False
  last_end = None
  while True:
    while pos < len(bits) and bits[pos] == 1:
      pos += 1
    if pos + 48 > len(bits):
      break
    frame = bits[pos:pos + 48]
    assert frame[1] == 1 and frame[-1] == 1, "command framing at clock %d" % pos
    if last_end is not None:
      assert pos - last_end + 1 >= 8, "Ncc %d clocks after clock %d" % (pos - last_end, last_end)
    idx, arg = to_int(frame[2:8]), to_int(frame[8:40])
    assert to_int(frame[40:47]) == sd_crc7(bytes([0x40 | idx]) + arg.to_bytes(4, "big")), "CRC7 of CMD%d" % idx
    pos += 48
    end = pos
    key = 41 if (app and idx == 41) else idx
    kind = "none" if idx == 0 else "r2" if idx == 2 else "r3" if key == 41 else "short"
    resp = None
    if kind != "none":
      while pos < len(bits) and bits[pos] == 1:
        pos += 1
      assert 2 <= pos - end + 1 <= 64, "Ncr %d clocks after CMD%d" % (pos - end, idx)
      n = 136 if kind == "r2" else 48
      r = bits[pos:pos + n]
      assert len(r) == n and r[0] == 0 and r[1] == 0 and r[-1] == 1, "response framing of CMD%d" % idx
      if kind == "short":
        assert to_int(r[2:8]) == idx, "response index of CMD%d" % idx
        assert to_int(r[40:47]) == sd_crc7(bytes([idx]) + to_int(r[8:40]).to_bytes(4, "big")), "response CRC7"
      elif kind == "r3":
        assert r[2:8] == [1] * 6 and r[40:47] == [1] * 7, "R3 reserved bits"
      else:
        assert r[2:8] == [1] * 6, "R2 reserved bits"
        assert to_int(r[128:135]) == sd_crc7(to_int(r[8:128]).to_bytes(15, "big")), "CID CRC7"
      resp = to_int(r[8:128] if kind == "r2" else r[8:40])
      pos += n
      end = pos
    last_end = end
    app = idx == 55
    out.append((("A" if key == 41 else "") + "CMD%d" % idx, arg, resp))
  return out


# ---- Scenario ------------------------------------------------------------------------------

async def scn_sdcard_sd(rig, ncr=5, busy=1, payload=PAYLOAD, vcd=None):
  card = SdBusCard(rig, ncr=ncr, busy=busy)
  await rig.owner(0, 0, 0)
  await rig.owner(7, 0, 1)
  await rig.insel(0, 0, 5)
  await rig.engine_cfg(0, SD_DIV, SHIFTCFG)
  await rig.load(0, sd_cmd_prog())
  await rig.start(0)
  await send(rig, 0, 0)
  r = await send(rig, 8, 0x1AA)
  assert to_int(r[7:39]) == 0x1AA, "R7 echo"
  for _ in range(busy + 1):
    await send(rig, 55, 0)
    r = await send(rig, 41, 0x40FF8000)
    ocr = to_int(r[7:39])
    if ocr >> 31:
      break
  assert ocr >> 31 and (ocr >> 30) & 1, "card did not finish initialization with CCS: %08x" % ocr
  await send(rig, 2, 0)
  r = await send(rig, 3, 0)
  rca = to_int(r[7:23])
  assert rca == RCA, rca
  await send(rig, 7, rca << 16)
  for idx, i in ((32, 0), (33, 4)):
    r = await send(rig, idx, int.from_bytes(payload[i:i + 4], "big"))
    assert to_int(r[7:39]) >> 9 & 0xF == S_TRAN
  await rig.cycle(40 * 65 * SD_DIV)
  assert not card.errors, card.errors
  assert await rig.err() == 0
  assert card.erase == {32: int.from_bytes(payload[:4], "big"), 33: int.from_bytes(payload[4:], "big")}, card.erase
  cmds = check_bus(bus_samples(rig, card))
  carried = b"".join(a.to_bytes(4, "big") for n, a, _ in cmds if n in ("CMD32", "CMD33"))
  assert carried == payload, carried.hex()
  if vcd:
    write_pins_vcd(rig, card, vcd)
  return {"cmds": cmds, "log": card.log, "payload": carried.hex()}


def write_pins_vcd(rig, card, path):
  """Pin capture of the bus in sigrok-readable form: 1 ns timescale, one 20 ns step per clock cycle."""
  samples = bus_samples(rig, card)
  with open(path, "w") as f:
    f.write("$timescale 1ns $end\n$scope module tb $end\n$var wire 1 c clk $end\n$var wire 1 d cmd $end\n")
    f.write("$upscope $end\n$enddefinitions $end\n")
    last = None
    for i, s in enumerate(samples):
      if s != last:
        f.write("#%d\n%dc\n%dd\n" % (i * 20, s[0], s[1]))
        last = s
    f.write("#%d\n" % (len(samples) * 20))


def sigrok_decode(vcd, out_txt):
  """Decode the pin capture with sigrok-cli (sdcard_sd, default options, channel mapping only), save the
  command line and the output, and return the (command, argument) pairs of the host's commands."""
  import re
  import subprocess
  args = ["sigrok-cli", "-I", "vcd:downsample=20", "-i", vcd, "-P", "sdcard_sd:cmd=cmd:clk=clk"]
  p = subprocess.run(args, capture_output=True, text=True)
  with open(out_txt, "w") as f:
    shown = [os.path.basename(a) if a == vcd else a for a in args]  # no machine-specific paths in the saved file
    f.write("# " + " ".join(shown) + "\n" + p.stdout + p.stderr)
  assert p.returncode == 0 and not p.stderr.strip(), p.stderr
  assert not re.search(r"warn", p.stdout, re.I), "decoder warning"
  lines = [l.split(": ", 1)[1] for l in p.stdout.splitlines() if ": " in l]
  host, i = [], 0
  while i < len(lines):
    if lines[i] == "Transmission: host":
      host.append((lines[i + 1], int(lines[i + 2].split(": ")[1], 16)))
      i += 3
    else:
      i += 1
  return host
