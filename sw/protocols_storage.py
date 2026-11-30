"""Storage-interface protocols as firmware: quad SPI flash read (Fast Read Quad Output, 6Bh) and SD card
in SPI mode (initialization and single block read with CRC16).

Same structure as protocols.py: firmware, external device models, scenarios. Each scenario is
`async def name(rig)` and returns a dict of observables; the RTL test requires the same dict from the
ISS. Each device model and check code is written from the cited document, not from the firmware.
Observables never contain absolute times, because host access takes different numbers of clocks on the
ISS and on the RTL.
"""

import isa
import lct
from protocols import Prog, SHIFTCFG_SPI, lane_setup
from protocols_serial import SHIFTCFG_I2C_MASTER, collect_rx, uniq

CLK_MHZ = 60


# ---- Quad SPI flash read ---------------------------------------------------------------------

QSPI_CMD = 0x6B
QSPI_H = 4  # ticks per SCK phase; DIV 1, so SCK is 60 / (2 * 4) = 7.5 MHz
QSPI_DUMMY = 8
QSPI_OE_CMD = 0b111101  # IO0, IO2, IO3, SCK, CS_n
QSPI_OE_DATA = 0b110000  # SCK, CS_n; the IO lines belong to the flash
FLASH_SIZE = 1 << 20


def flash_byte(addr):
  return (addr * 167 + (addr >> 8) * 59 + 13) & 0xFF


def qspi_st(sck, io0, cs):
  """Logical outputs: pins 0-3 IO0-IO3, pin 4 SCK, pin 5 CS_n. IO2 and IO3 idle high (WP_n and HOLD_n
  of the standard-SPI instruction phase)."""
  return io0 | 0b1100 | (sck << 4) | (cs << 5)


def qspi_prog(h=QSPI_H):
  """Fast Read Quad Output. Per read, two TX words: the number of data clocks minus 1 (two clocks per
  byte), then instruction in bits 31:24 and the 24-bit address. The instruction and address go out on
  IO0 only, eight dummy clocks follow with the IO lines released, and then IO0-IO3 are sampled at the
  end of each SCK high time (high nibble first) and autopushed as bytes. Mode 0, CS_n high between reads."""
  p = Prog()
  p.set("pindirs", QSPI_OE_CMD)
  p.set("pins", qspi_st(0, 0, 1))
  p.label("main").pull()
  p.out("x", 32)
  p.pull()
  p.set("pindirs", QSPI_OE_CMD)
  p.set("pins", qspi_st(0, 0, 0), delay=h - 1)
  p.label("bit").out("y", 1)
  p.jmp("!y", "b0")
  for b in (1, 0):
    p.label("b%d" % b)
    p.set("pins", qspi_st(0, b, 0), delay=h - 1)
    p.set("pins", qspi_st(1, b, 0), delay=h - 1)
    p.set("pins", qspi_st(0, b, 0))
    p.jmp("!osre", "bit")
    if b == 1:
      p.jmp("always", "dummy")
  p.label("dummy").set("pindirs", QSPI_OE_DATA)
  p.set("y", QSPI_DUMMY - 1)
  p.label("dclk").set("pins", qspi_st(1, 0, 0), delay=h - 1)
  p.set("pins", qspi_st(0, 0, 0), delay=h - 2)
  p.jmp("y--", "dclk")
  p.label("data").set("pins", qspi_st(1, 0, 0), delay=h - 2)
  p.in_("pins", 4)
  p.set("pins", qspi_st(0, 0, 0), delay=h - 2)
  p.jmp("x--", "data")
  p.set("pins", qspi_st(0, 0, 1), delay=3)
  p.jmp("always", "main")
  return p.words()


class QspiFlash:
  """Serial NOR flash after the Winbond W25Q80DV/W25Q128JV datasheets: Instructions, Fast Read Quad
  Output (6Bh): instruction and 24-bit address clocked in on IO0 on rising SCK edges, eight dummy
  clocks, then four bits per clock on IO0-IO3 after each falling edge, high nibble first (IO0 carries
  bits 4 and 0 of a byte, IO3 bits 7 and 3). The Quad Enable bit of Status Register-2 is set. The
  address counter rolls over from the top of the array to 0 (Read Data). Other instructions are
  ignored and the lines stay undriven; undriven lines read 1 through the board pull-ups. tv is the
  clock-to-output delay (tCLQV) in clocks. IO0-IO3 are uio[0..3], SCK and CS_n are output pads 0 and 1."""

  def __init__(self, rig, size=FLASH_SIZE, tv=1, sck_pad=0, cs_pad=1, io_bit=0):
    self.size, self.tv = size, tv
    self.sck_pad, self.cs_pad, self.io_bit = sck_pad, cs_pad, io_bit
    self.prev_sck, self.prev_cs = 0, 0  # pads read 0 until the firmware drives idle
    self.win = None
    self.log = []
    self.errors = []
    self.nib = None
    self.pending = None
    rig.devices.append(self)
    for i in range(4):
      rig.drive_uio(io_bit + i, 1)

  def master(self, rig):
    return [(rig.uio_out >> (self.io_bit + i)) & 1 if (rig.uio_oe >> (self.io_bit + i)) & 1 else None
            for i in range(4)]

  def step(self, rig):
    sck, cs = rig.pad_out(self.sck_pad), rig.pad_out(self.cs_pad)
    master = self.master(rig)
    if self.prev_cs == 1 and cs == 0:
      self.win = {"cmd": 0, "addr": 0, "rising": 0}
      self.nib, self.pending = None, None
    w = self.win
    if cs == 0 and w is not None:
      if self.prev_sck == 0 and sck == 1:
        w["rising"] += 1
        n = w["rising"]
        if n <= 40 and master[1] is not None:
          self.errors.append("master drives IO1 in the instruction, address or dummy phase, t=%d" % rig.t)
        if n <= 32:
          if master[0] is None:
            self.errors.append("master does not drive IO0 at rising edge %d, t=%d" % (n, rig.t))
          bit = 1 if master[0] is None else master[0]
          if n <= 8:
            w["cmd"] = (w["cmd"] << 1) | bit
          else:
            w["addr"] = (w["addr"] << 1) | bit
        elif n <= 40 and any(m is not None for m in master):
          self.errors.append("master drives an IO line in the dummy phase, t=%d" % rig.t)
      if self.prev_sck == 1 and sck == 0 and w["rising"] >= 40 and w["cmd"] == QSPI_CMD:
        k = w["rising"] - 40
        byte = flash_byte((w["addr"] + k // 2) % self.size)
        self.pending = (rig.t + self.tv, byte >> 4 if k % 2 == 0 else byte & 15)
    if self.pending is not None and rig.t >= self.pending[0]:
      self.nib, self.pending = self.pending[1], None
    if self.prev_cs == 0 and cs == 1 and w is not None:
      self.log.append((w["cmd"], w["addr"], max(0, w["rising"] - 40)))
      if w["cmd"] == QSPI_CMD and w["rising"] < 40:
        self.errors.append("CS_n rose inside the instruction, address or dummy phase, t=%d" % rig.t)
      self.win, self.nib, self.pending = None, None, None
    if self.nib is not None and any(m is not None for m in master):
      self.errors.append("IO contention in the data phase, t=%d" % rig.t)
    for i in range(4):
      if master[i] is not None:
        rig.drive_uio(self.io_bit + i, master[i])
      else:
        rig.drive_uio(self.io_bit + i, 1 if self.nib is None else (self.nib >> i) & 1)
    self.prev_sck, self.prev_cs = sck, cs


async def scn_qspi_read(rig, reads=((0x001234, 16), (0x0FFFFC, 8), (0x000000, 4)), cmd=QSPI_CMD, tv=1, h=QSPI_H):
  """Reads of (address, bytes) in order. A cmd other than 6Bh is ignored by the flash, so the lines
  stay undriven and the bytes read 0xFF."""
  flash = QspiFlash(rig, tv=tv)
  for pad, lp in ((0, 4), (1, 5), (7, 0), (8, 1), (9, 2), (10, 3)):
    await rig.owner(pad, 0, lp)
  for lp in range(4):
    await rig.insel(0, lp, 5 + lp)
  await rig.engine_cfg(0, 1, SHIFTCFG_SPI)
  await rig.load(0, qspi_prog(h))
  await rig.start(0)
  data = []
  for addr, n in reads:
    await rig.tx_put_when_space(0, 2 * n - 1)
    await rig.tx_put_when_space(0, (cmd << 24) | addr)
    words = []
    await collect_rx(rig, 0, words, n, 40000 + 4000 * n)
    data.append([w & 0xFF for w in words])
  await rig.run_until(lambda: len(flash.log) == len(reads) and rig.pad_out(1) == 1, 2000)
  await rig.cycle(20)
  assert not flash.errors, flash.errors
  for (addr, n), got in zip(reads, data):
    want = [flash_byte((addr + i) % FLASH_SIZE) for i in range(n)] if cmd == QSPI_CMD else [0xFF] * n
    assert got == want, (hex(addr), got, want)
  assert flash.log == [(cmd, addr, 2 * n) for addr, n in reads], flash.log
  assert await rig.err() == 0
  return {"data": data, "log": flash.log}


# ---- SD card in SPI mode ---------------------------------------------------------------------

SD_DIV = 3
SD_H_SLOW = 31  # 65 ticks of 3 clocks per bit: 308 kHz SCK, inside the 100-400 kHz identification range
SD_H_FAST = 3  # 7 ticks of 3 clocks per bit: 2.9 MHz SCK for the data block
SD_SLOW, SD_FRAME, SD_IDLE, SD_FAST = 0, 1, 2, 3
SD_INIT_CLOCKS = 80
SD_TOKEN_POLLS = 64
SD_ACMD41_TRIES = 20
SD_BLOCK_SIZE = 512

SD_INIT_NO_CARD, SD_INIT_CMD0, SD_INIT_CMD8, SD_INIT_ACMD41, SD_INIT_CMD58 = 1, 2, 3, 4, 5
SD_READ_CMD17, SD_READ_TOKEN_ERROR, SD_READ_TIMEOUT = 1, 2, 3


def sd_crc7(data):
  """CRC-7, x^7 + x^3 + 1, initial value 0, MSB first (SD Physical Layer Simplified Specification, CRC7)."""
  crc = 0
  for byte in data:
    for i in range(7, -1, -1):
      fb = ((crc >> 6) & 1) ^ ((byte >> i) & 1)
      crc = (crc << 1) & 0x7F
      if fb:
        crc ^= 0x09
  return crc


def sd_crc16(data):
  """CRC-16-CCITT, x^16 + x^12 + x^5 + 1, initial value 0, MSB first, no reflection (CRC-16/XMODEM)."""
  crc = 0
  for byte in data:
    for i in range(7, -1, -1):
      fb = ((crc >> 15) & 1) ^ ((byte >> i) & 1)
      crc = (crc << 1) & 0xFFFF
      if fb:
        crc ^= 0x1021
  return crc


def sd_command_frame(idx, arg):
  head = [0x40 | idx] + list(arg.to_bytes(4, "big"))
  return head + [(sd_crc7(head) << 1) | 1]


def sd_block(n):
  return [(n * 131 + i * 7 + (i >> 8) * 53 + (i >> 3) + 0x11) & 0xFF for i in range(SD_BLOCK_SIZE)]


def sd_st(sck, mosi, cs):
  """Logical outputs: pin 0 MOSI, pin 1 SCK, pin 2 CS_n; logical input 0 is MISO."""
  return mosi | (sck << 1) | (cs << 2)


def sd_bits(p, h):
  """Exchange the bits left in the OSR, MSB first, mode 0, CS_n low. MOSI changes with the falling
  edge and MISO is sampled late in the high time. Ends with SCK low and MOSI high."""
  n = uniq("sb")
  p.label(n + "bit").out("y", 1)
  p.jmp("!y", n + "b0")
  p.set("pins", sd_st(0, 1, 0), delay=h - 1)
  p.set("pins", sd_st(1, 1, 0), delay=h - 2)
  p.in_("pins", 1)
  p.jmp("!osre", n + "bit")
  p.jmp("always", n + "end")
  p.label(n + "b0").set("pins", sd_st(0, 0, 0), delay=h - 1)
  p.set("pins", sd_st(1, 0, 0), delay=h - 2)
  p.in_("pins", 1)
  p.jmp("!osre", n + "bit")
  p.label(n + "end").set("pins", sd_st(0, 1, 0), delay=h - 1)


def sd_spi_prog(hs=SD_H_SLOW, hf=SD_H_FAST):
  """Engine 0, the SPI master, commanded from its TX FIFO by engine 1. A command header word has the
  kind in bits 13:12 and an operand below:
    SLOW 0: n + 1 bytes of 0xFF at the identification rate (CS_n low), n in bits 11:0; each received
      byte is pushed, in bits 31:24, to engine 1.
    FRAME 1: two more words follow: the first command byte and the top three argument bytes, then
      the last argument byte and the CRC byte in bits 15:0. Send the six bytes, then poll up to nine
      bytes for the R1 response (MSB 0), and push the last byte polled in bits 31:24 (0xFF when the
      card does not respond).
    IDLE 2: CS_n high and n + 1 clocks, n in bits 11:0.
    FAST 3: as SLOW, at the data transfer rate."""
  p = Prog()
  p.set("pindirs", 0b111)
  p.set("pins", sd_st(0, 1, 1))
  p.label("main").pull()
  p.out("null", 18)
  p.out("y", 2)
  p.jmp("!y", "byte")
  p.add("y", -1)
  p.jmp("!y", "frame")
  p.add("y", -1)
  p.jmp("!y", "idle")
  p.out("x", 12)
  p.label("blk").set("y", 7)
  p.label("fbit").set("pins", sd_st(1, 1, 0), delay=hf - 2)
  p.in_("pins", 1)
  p.set("pins", sd_st(0, 1, 0), delay=hf - 2)
  p.jmp("y--", "fbit")
  p.in_("null", 24)
  p.push(other=True)
  p.jmp("x--", "blk")
  p.jmp("always", "main")
  p.label("byte").out("x", 12)
  p.label("sbyte").set("y", 0)
  p.mov("osr", "invert", "y")
  p.out("null", 24)
  sd_bits(p, hs)
  p.in_("null", 24)
  p.push(other=True)
  p.jmp("x--", "sbyte")
  p.jmp("always", "main")
  p.label("frame").pull()
  sd_bits(p, hs)
  p.pull()
  p.out("null", 16)
  sd_bits(p, hs)
  p.set("x", 8)
  p.label("poll").set("y", 0)
  p.mov("osr", "invert", "y")
  p.out("null", 24)
  sd_bits(p, hs)
  p.mov("osr", "none", "isr")
  p.out("null", 24)
  p.out("y", 1)
  p.jmp("!y", "got")
  p.jmp("x--", "poll")
  p.label("got").in_("null", 24)
  p.push(other=True)
  p.jmp("always", "main")
  p.label("idle").out("x", 12)
  p.set("pins", sd_st(0, 1, 1), delay=hs - 1)
  p.label("iclk").set("pins", sd_st(1, 1, 1), delay=hs - 1)
  p.set("pins", sd_st(0, 1, 1), delay=hs - 2)
  p.jmp("x--", "iclk")
  p.jmp("always", "main")
  return p.words()


def sd_put(p, kind, n):
  p.set("x", (kind << 12) | n)
  p.mov("isr", "none", "x")
  p.push(other=True)


def sd_frame(p, idx, arg):
  frame = sd_command_frame(idx, arg)
  sd_put(p, SD_FRAME, 0)
  p.set("x", (frame[0] << 8) | frame[1])
  p.in_("x", 16)
  p.set("x", (frame[2] << 8) | frame[3])
  p.in_("x", 16)
  p.push(other=True)
  p.set("x", (frame[4] << 8) | frame[5])
  p.in_("x", 16)
  p.push(other=True)


def sd_r1_is(p, value, code, fail="fail_init"):
  ok = uniq("ok")
  p.pull()
  p.out("x", 8)
  p.add("x", -value)
  p.jmp("!x", ok)
  p.set("y", code)
  p.jmp("always", fail)
  p.label(ok)


def sd_read4(p):
  """Four bytes from the card into the ISR, first byte in bits 31:24."""
  loop = uniq("r4")
  sd_put(p, SD_SLOW, 3)
  p.set("y", 3)
  p.label(loop).pull()
  p.out("x", 8)
  p.in_("x", 8)
  p.jmp("y--", loop)


def sd_seq_prog(block, token_polls=SD_TOKEN_POLLS, tries=SD_ACMD41_TRIES):
  """Engine 1: the SD SPI-mode sequence of the Physical Layer Simplified Specification, with every card
  access sent to engine 0. Lane 1 is a TX lane on an NRZ table whose CRC unit (CRC-16-CCITT) runs over
  the 512 data bytes and the two CRC bytes; the register ends at 0 when the card's CRC is right.
  Words pushed to the host, in order: OCR (0 if not read), init status, then only if the status is 0:
  read status, then only if that is 0: 128 data words (four bytes each, first byte in bits 31:24) and
  the CRC verdict (0 good, 1 mismatch). Status codes are SD_INIT_* and SD_READ_*."""
  p = Prog()
  p.lane("clrcrc")
  p.lane("crcon")
  p.lane("tx")
  sd_put(p, SD_IDLE, SD_INIT_CLOCKS - 1)

  sd_frame(p, 0, 0)
  p.pull()
  p.out("x", 1)
  p.jmp("!x", "c0r")
  p.set("y", SD_INIT_NO_CARD)
  p.jmp("always", "fail_init")
  p.label("c0r").out("x", 7)
  p.add("x", -1)
  p.jmp("!x", "c0ok")
  p.set("y", SD_INIT_CMD0)
  p.jmp("always", "fail_init")
  p.label("c0ok")

  sd_frame(p, 8, 0x1AA)
  sd_r1_is(p, 1, SD_INIT_CMD8)
  sd_read4(p)
  p.mov("x", "none", "isr")
  p.add("x", -0x1AA)
  p.jmp("!x", "c8ok")
  p.set("y", SD_INIT_CMD8)
  p.jmp("always", "fail_init")
  p.label("c8ok")

  p.set("t", tries)
  p.label("acmd")
  sd_frame(p, 55, 0)
  p.pull()
  p.out("x", 8)
  p.jmp("!x", "a55")
  p.add("x", -1)
  p.jmp("!x", "a55")
  p.set("y", SD_INIT_ACMD41)
  p.jmp("always", "fail_init")
  p.label("a55")
  sd_frame(p, 41, 0x40000000)
  p.pull()
  p.out("x", 8)
  p.jmp("!x", "ready")
  p.add("x", -1)
  p.jmp("!x", "again")
  p.set("y", SD_INIT_ACMD41)
  p.jmp("always", "fail_init")
  p.label("again").mov("x", "none", "t")
  p.jmp("!x", "a41fail")
  p.add("x", -1)
  p.mov("t", "none", "x")
  p.jmp("always", "acmd")
  p.label("a41fail").set("y", SD_INIT_ACMD41)
  p.jmp("always", "fail_init")
  p.label("ready")

  sd_frame(p, 58, 0)
  sd_r1_is(p, 0, SD_INIT_CMD58)
  sd_read4(p)
  p.mov("osr", "none", "isr")
  p.push()
  p.out("x", 2)
  p.add("x", -3)
  p.jmp("!x", "ccs")
  p.set("y", SD_INIT_CMD58)
  p.jmp("always", "fail_status")
  p.label("ccs").set("x", 0)
  p.mov("isr", "none", "x")
  p.push()

  sd_frame(p, 17, block)
  sd_r1_is(p, 0, SD_READ_CMD17, fail="fail_read")
  p.set("y", token_polls)
  p.label("tok")
  sd_put(p, SD_SLOW, 0)
  p.pull()
  p.out("x", 1)
  p.jmp("!x", "etok")
  p.out("null", 6)
  p.out("x", 1)
  p.jmp("!x", "start")
  p.jmp("y--", "tok")
  p.set("y", SD_READ_TIMEOUT)
  p.jmp("always", "fail_read")
  p.label("etok").set("y", SD_READ_TOKEN_ERROR)
  p.jmp("always", "fail_read")
  p.label("start").set("x", 0)
  p.mov("isr", "none", "x")
  p.push()
  p.lane("clrcrc")
  sd_put(p, SD_FAST, SD_BLOCK_SIZE + 1)
  p.set("y", SD_BLOCK_SIZE + 1)
  p.label("data").pull()
  p.mov("lsr", "none", "osr")
  p.out("x", 8)
  p.in_("x", 8)
  p.push(iffull=True)
  p.wait(1, "lane", isa.LANE_FLAGS["lsr_empty"])
  p.jmp("y--", "data")
  p.mov("x", "none", "crc")
  p.jmp("!x", "verdict")
  p.set("x", 1)
  p.label("verdict").mov("isr", "none", "x")
  p.push()
  p.jmp("always", "finish")

  p.label("fail_init").set("x", 0)
  p.mov("isr", "none", "x")
  p.push()
  p.label("fail_status")
  p.label("fail_read").mov("isr", "none", "y")
  p.push()
  p.label("finish")
  sd_put(p, SD_IDLE, 7)
  p.label("end").jmp("always", "end")
  return p.words()


class SdCard:
  """SD memory card in SPI mode after the SD Physical Layer Simplified Specification: SPI Mode
  (command format, R1, R3 and R7 responses, CMD0 CRC7 0x95, CMD8 check pattern echo, ACMD41 with
  HCS, CMD58 OCR), Read Single Block (start token 0xFE, 512 data bytes, CRC16), and the Data Error
  Token. SD mode until CMD0 is received with at least 74 clocks before it and CS_n low. CRC7 is
  checked for CMD0 and CMD8 only, as after reset. Clock rate: at most 400 kHz until the card leaves
  the idle state, at most 25 MHz after. The card shifts MISO out after falling SCK edges (mode 0).
  ncr is the number of 0xFF bytes between a command and its R1 (the spec allows 0 to 8), nac the
  number between R1 and the start token. busy is the number of ACMD41 that answer idle. corrupt is
  the index of a data byte flipped after the CRC was computed. With present False the card is
  absent and MISO stays high. MOSI, SCK, CS_n are output pads 0-2 and MISO is ui_in[3]."""

  def __init__(self, rig, present=True, v2=True, sdhc=True, busy=2, ncr=1, nac=1, blocks=64,
               corrupt=None, error_token=None, tv=1, mosi_pad=0, sck_pad=1, cs_pad=2, miso_bit=3):
    self.present, self.v2, self.sdhc, self.busy = present, v2, sdhc, busy
    self.ncr, self.nac, self.blocks = ncr, nac, blocks
    self.corrupt, self.error_token, self.tv = corrupt, error_token, tv
    self.pads = (mosi_pad, sck_pad, cs_pad)
    self.miso_bit = miso_bit
    self.prev_sck, self.prev_cs = 0, 0
    self.prev_rise = None
    self.spi, self.idle, self.app = False, True, False
    self.init_clocks, self.acmd41_n, self.hcs = 0, 0, 0
    self.frame, self.outq, self.cur = [], [], 0xFF
    self.shift = self.bitpos = 0
    self.pending = None
    self.log = []
    self.errors = []
    rig.drive_ui(miso_bit, 1)
    rig.devices.append(self)

  def respond(self, resp, extra=()):
    self.outq = [0xFF] * self.ncr + list(resp) + list(extra)

  def command(self, frame):
    idx = frame[0] & 0x3F
    arg = int.from_bytes(bytes(frame[1:5]), "big")
    crc_ok = frame[5] == ((sd_crc7(frame[:5]) << 1) | 1)
    self.log.append(("CMD", idx, arg, crc_ok))
    app, self.app = self.app, False
    if not self.spi:
      if idx == 0:
        if self.init_clocks < 74:
          self.errors.append("CMD0 after only %d clocks" % self.init_clocks)
        self.spi, self.idle = True, True
        self.respond([0x01 if crc_ok else 0x09])
      return
    r1 = 0x01 if self.idle else 0x00
    if idx in (0, 8) and not crc_ok:
      self.respond([r1 | 0x08])
    elif app:
      if idx == 41:
        self.acmd41_n += 1
        self.hcs = (arg >> 30) & 1
        if self.acmd41_n > self.busy:
          self.idle = False
        self.respond([0x01 if self.idle else 0x00])
      else:
        self.respond([r1 | 0x04])
    elif idx == 0:
      self.idle = True
      self.respond([0x01])
    elif idx == 8 and self.v2 and self.idle:
      voltage = (arg >> 8) & 0xF
      self.respond([r1], list((((voltage if voltage == 1 else 0) << 8) | (arg & 0xFF)).to_bytes(4, "big")))
    elif idx == 55:
      self.app = True
      self.respond([r1])
    elif idx == 58:
      ocr = 0x00FF8000
      if not self.idle:
        ocr |= 1 << 31
        if self.sdhc and self.hcs:
          ocr |= 1 << 30
      self.respond([r1], list(ocr.to_bytes(4, "big")))
    elif idx == 17 and not self.idle:
      if arg >= self.blocks:
        self.respond([0x40])
      elif self.error_token is not None:
        self.respond([0x00], [0xFF] * self.nac + [self.error_token])
      else:
        data = sd_block(arg)
        crc = sd_crc16(data)
        if self.corrupt is not None:
          data[self.corrupt] ^= 1
        self.log.append(("READ", arg))
        self.respond([0x00], [0xFF] * self.nac + [0xFE] + data + [crc >> 8, crc & 0xFF])
    else:
      self.respond([r1 | 0x04])

  def byte_done(self, byte):
    if self.frame:
      self.frame.append(byte)
      if len(self.frame) == 6:
        frame, self.frame = self.frame, []
        self.command(frame)
    elif byte & 0xC0 == 0x40:
      self.frame = [byte]

  def step(self, rig):
    if not self.present:
      return
    mosi_pad, sck_pad, cs_pad = self.pads
    mosi, sck, cs = rig.pad_out(mosi_pad), rig.pad_out(sck_pad), rig.pad_out(cs_pad)
    rising = self.prev_sck == 0 and sck == 1
    falling = self.prev_sck == 1 and sck == 0
    if rising:
      if self.prev_rise is not None:
        gap = rig.t - self.prev_rise
        if gap * 400000 < CLK_MHZ * 1000000 and self.idle:
          self.errors.append("SCK faster than 400 kHz before initialization completes, t=%d" % rig.t)
        if gap * 25000000 < CLK_MHZ * 1000000:
          self.errors.append("SCK faster than 25 MHz, t=%d" % rig.t)
      self.prev_rise = rig.t
      if cs == 1 and not self.spi:
        self.init_clocks += 1
    if self.prev_cs == 1 and cs == 0:
      self.frame, self.outq, self.cur = [], [], 0xFF
      self.shift = self.bitpos = 0
      self.pending = (rig.t + self.tv, 1)
    elif cs == 0:
      if rising:
        self.shift = ((self.shift << 1) | mosi) & 0xFF
        self.bitpos += 1
        if self.bitpos == 8:
          self.bitpos = 0
          self.byte_done(self.shift)
          self.cur = self.outq.pop(0) if self.outq else 0xFF
      if falling:
        self.pending = (rig.t + self.tv, (self.cur >> (7 - self.bitpos)) & 1)
    elif self.prev_cs == 0:
      self.frame, self.outq = [], []
      self.pending = (rig.t + self.tv, 1)
    if self.pending is not None and rig.t >= self.pending[0]:
      rig.drive_ui(self.miso_bit, self.pending[1])
      self.pending = None
    self.prev_sck, self.prev_cs = sck, cs


async def scn_sd_read(rig, block=5, present=True, v2=True, sdhc=True, busy=2, ncr=1, nac=1, blocks=64,
                      corrupt=None, error_token=None, token_polls=SD_TOKEN_POLLS, tries=SD_ACMD41_TRIES, tv=1):
  """Initialize the card and read one block with CRC16 check. Returns the words the firmware pushed
  (ocr, init status, read status, data bytes, CRC verdict) as far as the sequence got."""
  card = SdCard(rig, present=present, v2=v2, sdhc=sdhc, busy=busy, ncr=ncr, nac=nac, blocks=blocks,
                corrupt=corrupt, error_token=error_token, tv=tv)
  for pad, lp in ((0, 0), (1, 1), (2, 2)):
    await rig.owner(pad, 0, lp)
  await rig.insel(0, 0, 0)
  await rig.engine_cfg(0, SD_DIV, SHIFTCFG_I2C_MASTER)
  await rig.engine_cfg(1, 1, SHIFTCFG_I2C_MASTER)
  code = lct.nrz()
  await lane_setup(rig, 1, code.tx.table, code.outmap, p=1, lsr_t=8, lsb_first=False, crc=(0x1021, 16),
                   pin_a=6, pin_b=7)
  await rig.load(0, sd_spi_prog())
  await rig.load(1, sd_seq_prog(block, token_polls, tries))
  await rig.start(0)
  await rig.start(1)
  byte_clocks = 8 * 65 * SD_DIV
  got = []
  await collect_rx(rig, 1, got, 2, 40 * byte_clocks * (14 + 8 * (tries + 1)))
  ocr, init = got[0], got[1]
  out = {"ocr": ocr, "init": init}
  if init == 0:
    await collect_rx(rig, 1, got, 3, 120 * byte_clocks)
    out["read"] = got[2]
    if got[2] == 0:
      await collect_rx(rig, 1, got, 3 + SD_BLOCK_SIZE // 4 + 1, 80 * byte_clocks + 4000 * SD_BLOCK_SIZE)
      words = got[3:3 + SD_BLOCK_SIZE // 4]
      out["data"] = [(w >> s) & 0xFF for w in words for s in (24, 16, 8, 0)]
      out["crc_bad"] = got[3 + SD_BLOCK_SIZE // 4]
  await rig.cycle(3 * byte_clocks)
  assert rig.pad_out(2) == 1
  assert not card.errors, card.errors
  assert await rig.err() == 0
  if out.get("read") == 0:
    want = sd_block(block)
    if corrupt is not None:
      want[corrupt] ^= 1
    assert out["data"] == want, out["data"]
    assert out["crc_bad"] == (corrupt is not None), out
  out["log"] = card.log
  return out
