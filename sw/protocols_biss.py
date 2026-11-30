"""SSI and BiSS-C absolute-encoder interfaces, chip as master, as firmware with encoder models.

Encoder models and decoders are written from the protocol descriptions, not from the firmware.
Sources (see the notes at each section for what came from where):
  BiSS-C: iC-Haus "BiSS C Protocol Description" (biss-interface.com) could not be fetched (HTTP 404);
    values below come from secondary sources: Beckhoff EL5042 documentation "Basics of BiSS-C technology"
    (ack after the second MA rising edge, start bit followed by CDS, status bits and CRC after the
    position data, timeout ends the frame), Renishaw RESOLUTE BiSS C datasheet (timeout nominally 1.5
    MA periods, line delay compensation needed at high clock rates), TI TIDUE73 (delay measured from MA
    to the ack falling edge), and the task statement (CRC6 polynomial 0x43, start value 0, transmitted
    inverted, MSB first). Position and CRC field order and the idle CDS value are from memory of the iC-Haus
    sensor-mode frame: ack 0, start 1, CDS, position MSB first, nE, nW, CRC6.
  SSI: vendor application notes as remembered (Posital "SSI interface" style): clock and data idle high,
    first falling clock edge latches the position, each rising edge shifts the next bit out MSB first,
    the master reads on the falling edge, data line low after the last bit until the monoflop time tm
    (12 to 30 us typical) has elapsed since the last clock edge. No primary document was read.
"""

import protocols as pr
import lct

# ---- Reference functions ---------------------------------------------------------------------

BISS_POLY = 0x43  # x^6 + x + 1


def crc6_biss(bits):
  """Bit-serial CRC6, polynomial 0x43, start value 0, over bits in line order; returns the transmitted
  (inverted) value."""
  reg = 0
  for b in bits:
    fb = b ^ ((reg >> 5) & 1)
    reg = (reg << 1) & 0x3F
    if fb:
      reg ^= BISS_POLY & 0x3F
  return reg ^ 0x3F


def bits_msb(value, n):
  return [(value >> (n - 1 - i)) & 1 for i in range(n)]


def from_bits(bits):
  v = 0
  for b in bits:
    v = (v << 1) | b
  return v


def to_gray(v):
  return v ^ (v >> 1)


def from_gray(g):
  v = 0
  while g:
    v ^= g
    g >>= 1
  return v


# The register after message and inverted CRC is the CRC register state for six 1 bits (linearity).
BISS_RESIDUE = crc6_biss([1] * 6) ^ 0x3F


FRAMES_DEFAULT = [dict(pos=0x0ABC), dict(pos=0x1234, warn=True), dict(pos=0x1FFF, err=True, cds=0), dict(pos=0x0001)]


# ---- BiSS-C slave (encoder) model ------------------------------------------------------------

class BissSlave:
  """BiSS-C sensor-mode slave. MA is output pad ma_pad; SLO drives ui_in[slo_bit]. delay is the total
  cable round trip in clock cycles (half on MA, half on SLO), on top of the chip's two-flop synchronizer.
  Each frame comes from frames: dicts with pos, err, warn (True = condition active; the line carries
  them active low), cds, crc_bad, ack, start. The slave launches bit i of the frame on MA rising edge
  i + 2 (ack after the second rising edge), holds the last bit for one MA period, drives SLO low for the
  timeout and returns high 1.5 MA periods after the last rising edge it saw."""

  def __init__(self, rig, frames, nbits, delay=0, ma_pad=0, slo_bit=3, present=True):
    self.frames, self.nbits, self.present = list(frames), nbits, present
    self.ma_pad, self.slo_bit = ma_pad, slo_bit
    self.fwd = [0] * (delay // 2)
    self.bwd = [1] * (delay - delay // 2)
    self.prev_ma = 1
    self.armed = False  # pads read 0 until the firmware drives idle
    self.t = 0
    self.n = 0  # rising edges seen in this frame
    self.last_rise = None
    self.period = None
    self.bits = []
    self.level = 1
    self.frame_no = 0
    self.sent = []  # frames started
    self.aborted = 0
    self.line = 1
    rig.drive_ui(slo_bit, 1)
    rig.devices.append(self)

  def frame_bits(self, f):
    data = bits_msb(f["pos"], self.nbits) + [0 if f.get("err") else 1, 0 if f.get("warn") else 1]
    crc = bits_msb(crc6_biss(data), 6)
    if f.get("crc_bad"):
      crc[5] ^= 1
    if not f.get("ack", True):
      return [1] * (3 + len(data) + 6)  # no response: the line stays high
    return [0, 1 if f.get("start", True) else 0, f.get("cds", 1)] + data + crc

  def step(self, rig):
    self.t += 1
    ma_in = rig.pad_out(self.ma_pad)
    self.fwd.append(ma_in)
    ma = self.fwd.pop(0)
    out = self.line
    if ma == 1 and not self.armed:
      self.armed, self.prev_ma = True, 1
    if self.present and self.armed:
      rise = ma == 1 and self.prev_ma == 0
      if rise:
        if self.n == 0:
          f = self.frames[min(self.frame_no, len(self.frames) - 1)]
          self.bits = self.frame_bits(f)
          self.sent.append(f)
          self.frame_no += 1
        self.n += 1
        if self.last_rise is not None and self.n >= 2:
          self.period = self.t - self.last_rise
        self.last_rise = self.t
        if self.n >= 2 and self.n - 2 < len(self.bits):
          self.level = self.bits[self.n - 2]
      if self.n > 0:
        quiet = self.t - self.last_rise
        full = self.n - 2 >= len(self.bits) - 1
        if self.period is None:
          if quiet >= 64:
            self.end_frame(full)
        elif quiet >= 1.5 * self.period:
          self.end_frame(full)
        elif quiet >= self.period and full:
          self.level = 0
      out = self.level
    self.prev_ma = ma
    self.bwd.append(out)
    rig.drive_ui(self.slo_bit, self.bwd.pop(0))

  def end_frame(self, full):
    if not full:
      self.aborted += 1
    self.n, self.last_rise, self.period, self.level = 0, None, None, 1


def biss_ready_check(slave):
  return slave.n == 0


# ---- BiSS-C decoder (host side) --------------------------------------------------------------

def biss_decode(bits, nbits):
  """bits: ack, start, CDS, nbits position, nE, nW, CRC6. Returns a dict; ok needs ack 0, start 1, CRC good."""
  if len(bits) != 3 + nbits + 8:
    raise ValueError("frame length")
  data = bits[3:3 + nbits + 2]
  crc_rx = from_bits(bits[3 + nbits + 2:])
  return {
    "ack": bits[0] == 0, "start": bits[1] == 1, "cds": bits[2],
    "pos": from_bits(bits[3:3 + nbits]), "error": bits[3 + nbits] == 0, "warning": bits[4 + nbits] == 0,
    "crc_ok": crc6_biss(data) == crc_rx,
  }


# ---- SSI encoder model -----------------------------------------------------------------------

class SsiEncoder:
  """SSI encoder: nbits position (Gray or binary), monoflop tm clocks. Data line idle high. The first
  falling edge after the line was idle for tm latches the position; rising edge k (1-based) outputs
  bit nbits - k (MSB first), rising edges after the last bit output 0; the line returns high tm clocks
  after the last rising edge. A falling edge inside tm after a complete word counts as an early restart."""

  def __init__(self, rig, positions, nbits, gray=False, tm=1200, delay=0, clk_pad=0, do_bit=3, present=True):
    self.positions, self.nbits, self.gray, self.tm = list(positions), nbits, gray, tm
    self.clk_pad, self.do_bit, self.present = clk_pad, do_bit, present
    self.fwd = [0] * (delay // 2)
    self.bwd = [1] * (delay - delay // 2)
    self.prev = 1
    self.armed = False  # pads read 0 until the firmware drives idle
    self.t = 0
    self.last_rise = None
    self.rises = 0
    self.word = []
    self.level = 1
    self.reads = 0
    self.early = 0
    rig.drive_ui(do_bit, 1)
    rig.devices.append(self)

  def step(self, rig):
    self.t += 1
    self.fwd.append(rig.pad_out(self.clk_pad))
    clk = self.fwd.pop(0)
    if clk == 1 and not self.armed:
      self.armed, self.prev = True, 1
    if self.present and self.armed:
      if self.last_rise is not None and self.t - self.last_rise >= self.tm:
        self.last_rise, self.rises, self.level = None, 0, 1
      if self.prev == 1 and clk == 0:
        if self.last_rise is None:
          pos = self.positions[min(self.reads, len(self.positions) - 1)]
          self.reads += 1
          self.word = bits_msb(to_gray(pos) if self.gray else pos, self.nbits)
        elif self.rises > self.nbits:
          self.early += 1
      if self.prev == 0 and clk == 1 and self.word:
        self.rises += 1
        self.last_rise = self.t
        self.level = self.word[self.rises - 1] if self.rises <= self.nbits else 0
    self.prev = clk
    self.bwd.append(self.level)
    rig.drive_ui(self.do_bit, self.bwd.pop(0))


# ---- SSI master firmware ---------------------------------------------------------------------
# One engine. Logical output 0 is the clock, logical input 0 the data line. A token pulled from the TX FIFO
# starts one read of nbits+1 clock pulses (the first only latches); the data bit is sampled at the end of each
# low phase, then the word is pushed and the engine waits tm ticks. Half period h ticks (clock 60 MHz / 2h).

SHIFTCFG_SSI = 1 << 13  # ISR shifts left, no autopush


def ssi_prog(n, h, tm):
  p = pr.Prog()
  p.set("pins", 1)
  p.label("read").pull()
  p.set("x", n - 1)
  p.set("pins", 0, delay=h - 1)
  p.set("pins", 1, delay=h - 1)
  p.label("bit").set("pins", 0, delay=h - 2)
  p.in_("pins", 1)
  p.set("pins", 1, delay=h - 2)
  p.jmp("x--", "bit")
  p.push()
  p.set("y", tm)
  p.label("wait").jmp("y--", "wait")
  p.jmp("always", "read")
  return p.words()


async def ssi_read(rig, enc, tokens, limit):
  got = []
  sent = 0
  for _ in range(limit // 100):
    while sent < tokens and (await rig.levels())["tx0"] < rig.fifo_depth:
      await rig.tx_put(0, 1)
      sent += 1
    await rig.cycle(100)
    got += await rig.rx_drain(0)
    if len(got) >= tokens:
      break
  assert len(got) >= tokens, "got %d of %d words" % (len(got), tokens)
  return got


async def scn_ssi(rig, n=13, h=30, positions=(0x0000, 0x1555, 0x0AAA, 0x1FFF, 0x0001), gray=True,
                  enc_tm=1200, fw_tm=1500, delay=0, present=True):
  enc = SsiEncoder(rig, positions, n, gray=gray, tm=enc_tm, delay=delay, present=present)
  await rig.owner(0, 0, 0)
  await rig.insel(0, 0, 0)
  await rig.engine_cfg(0, 1, SHIFTCFG_SSI)
  await rig.load(0, ssi_prog(n, h, fw_tm))
  await rig.start(0)
  words = await ssi_read(rig, enc, len(positions), len(positions) * (2 * h * (n + 1) + fw_tm + 400) + 2000)
  await rig.cycle(4 * h)
  raw = [w & ((1 << n) - 1) for w in words]
  decoded = [from_gray(w) if gray else w for w in raw]
  if present and not enc.early:
    assert enc.reads == len(positions), enc.reads
    assert decoded == [q & ((1 << n) - 1) for q in positions], (decoded, positions)
  return {"raw": raw, "decoded": decoded, "early": enc.early, "reads": enc.reads, "clk_h": h}


# ---- BiSS-C master firmware ------------------------------------------------------------------
# Engine 0 generates MA (logical output 0) and lane 0 receives SLO (logical input 0) with the BiSS table:
# the lane is enabled before the frame with SLO high, its first edge (the ack falling edge) hard-synchronizes
# the bit timer, so every later sample is taken S cycles after the slave's own bit edge whatever the cable
# delay. The LCT drops samples until the ack, records Nf bits, then drops the rest. CRC6 (poly 0x03 in
# normal form) is fed from the first position bit on; with the CRC unit's final state compared against the
# residue of message plus inverted CRC (a constant), no per-bit work on the engine is needed.
# Each frame produces two RX words: the frame bits (ack at bit Nf-1, 0 if no ack) and a status word
# 1<<10 | crc_state << 4 | lct_state (2 = full frame recorded, 0 = no ack, 1 = truncated).

SHIFTCFG_BISS = 1 << 13


def biss_table(nf):
  def rule(state, hit, _s1, bit):
    if state == 0:
      if bit:
        return (0, 1, 0)
      return (1, 0, 1, lct.CNT_ONE)
    if state == 1:
      if hit:
        return (2, bit, 1)
      return (1, bit, 1, lct.CNT_INC)
    return (2, 0, 0)
  return lct.build(3, rule)


def timeline_words(p, ticks):
  """Emit instructions for a list of (level, op) ticks; op None or 'crcon' (never the first tick of a run)."""
  i = 0
  while i < len(ticks):
    level = ticks[i][0]
    j = i
    while j < len(ticks) and ticks[j][0] == level:
      j += 1
    marks = [k for k in range(i, j) if ticks[k][1]]
    assert all(k > i for k in marks) and len(marks) <= 1, "crcon at run start"
    pieces = [(i, marks[0])] if marks else [(i, j)]
    if marks:
      emit_run(p, level, marks[0] - i)
      p.lane("crcon", delay=0)
      emit_run(p, level, j - marks[0] - 1, first_is_lane=True)
    else:
      emit_run(p, level, j - i)
    i = j


def emit_run(p, level, count, first_is_lane=False):
  if count <= 0:
    return
  while count > 0:
    d = min(count, 32)
    p.set("pins", level, delay=d - 1)
    count -= d


def default_lead(h):
  """Idle ticks between enabling the lane and the first clock edge. A hard sync is ignored when the bit
  timer phase is 0 in the edge cycle; this lead puts that case at a round trip of -1 cycles (impossible)."""
  return (2 * h - 3) % (2 * h)


def biss_prog(h, nf, crc_off=None, lead=None):
  lead = default_lead(h) if lead is None else lead
  period = 2 * h
  off = crc_off if crc_off is not None else min(period - 1, period // 2 + 2)
  if off == h:
    off += 1 if period > h + 1 else -1
  p = pr.Prog()
  p.set("pins", 1)
  p.label("frame").pull()
  p.lane("crcoff")
  p.lane("clrcrc")
  p.lane("state", 0)
  p.lane("clrcnt")
  p.lane("rx", delay=min(lead, 31))
  emit_run(p, 1, lead - min(lead, 31))
  ticks = [(0, None)] * h + [(1, None)] * h
  ticks = ticks * 6
  start5 = 4 * period + h
  ticks[start5 + off] = (ticks[start5 + off][0], "crcon")
  timeline_words(p, ticks)
  rem = nf + 1 - 6
  p.set("x", rem - 1)
  p.label("pulse").set("pins", 0, delay=h - 1)
  p.set("pins", 1, delay=h - 2)
  p.jmp("x--", "pulse")
  p.set("y", 3 * period)
  p.label("idle").jmp("y--", "idle")
  p.lane("disable")
  p.mov("y", "none", "lstate")
  p.set("x", 2)
  p.jmp("x!=y", "nodata")
  p.label("status")
  p.set("x", 1)
  p.mov("isr", "none", "x")
  p.mov("x", "none", "crc")
  p.in_("x", 6)
  p.mov("y", "none", "lstate")
  p.in_("y", 4)
  p.push()
  p.jmp("always", "frame")
  p.label("nodata")
  p.set("x", 0)
  p.mov("isr", "none", "x")
  p.push()
  p.jmp("always", "status")
  return p.words()


async def scn_biss(rig, frames, nbits=13, h=12, delay=0, present=True, lead=None, crc_off=None):
  nf = nbits + 11
  period = 2 * h
  slave = BissSlave(rig, frames, nbits, delay=delay, present=present)
  await rig.owner(0, 0, 0)
  await rig.insel(0, 0, 0)
  await rig.engine_cfg(0, 1, SHIFTCFG_BISS)
  await pr.lane_setup(rig, 0, biss_table(nf), [(0, 0)] * 4, p=period, s=h, sync=(pr.SYNC_NONE, pr.EDGE_FALLING, 1),
                      sel2=2, k=nf - 1, pin_a=0, pin_b=1, lsr_t=nf, lsb_first=False, attach=True, crc=(BISS_POLY & 0x3F, 6))
  await rig.load(0, biss_prog(h, nf, crc_off, lead))
  await rig.start(0)
  out = []
  tokens = len(frames)
  sent = 0
  budget = (nf + 12) * period + 600
  words = []
  for _ in range(tokens * budget // 50 + 100):
    # At most two frames are outstanding: four result words fill the RX FIFO, and a lane push to a full FIFO is dropped.
    while sent < tokens and sent - len(words) // 2 < 2:
      await rig.tx_put(0, 1)
      sent += 1
    await rig.cycle(50)
    words += await rig.rx_drain(0)
    if len(words) >= 2 * tokens:
      break
  assert len(words) >= 2 * tokens, "got %d RX words for %d frames" % (len(words), tokens)
  await rig.cycle(4 * period)
  for k in range(tokens):
    data, status = words[2 * k], words[2 * k + 1]
    f = frames[k]
    assert status >> 10 == 1, hex(status)
    lct_state, crc_state = status & 15, (status >> 4) & 63
    r = {"lct_state": lct_state, "crc_residue_ok": crc_state == BISS_RESIDUE}
    if not present or not f.get("ack", True):
      assert lct_state == 0 and data == 0, (k, hex(status), hex(data))
    else:
      assert lct_state == 2, (k, hex(status))
      r.update(biss_decode(bits_msb(data, nf), nbits))
      assert r["ack"] and r["start"] == f.get("start", True) and r["cds"] == f.get("cds", 1), r
      assert r["pos"] == f["pos"] and r["error"] == bool(f.get("err")) and r["warning"] == bool(f.get("warn")), r
      assert r["crc_ok"] == (not f.get("crc_bad")) and r["crc_residue_ok"] == r["crc_ok"], r
    out.append(r)
  assert slave.aborted == 0, slave.aborted
  return {"frames": out, "aborted": slave.aborted, "sent": len(slave.sent)}

