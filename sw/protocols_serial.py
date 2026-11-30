"""UART-family and target-role protocols as firmware: DMX512-A, LIN 2.x, MIDI 1.0, IrDA SIR, SPI target,
I2C target, SMBus block read with PEC.

Same structure as protocols.py: firmware, external device models, scenarios. Each scenario is
`async def name(rig)` and returns a dict of observables; the RTL test requires the same dict from the
ISS. Each reference decoder or device model is written from the cited standard, not from the firmware.
Observables never contain absolute times, because host access takes different numbers of clocks on the
ISS and on the RTL.
"""

import isa
import lct
from protocols import (I2cBus, I2cSlave, Prog, UartSource, SHIFTCFG_UART_RX_AUTOPUSH, lane_setup)

CLK_MHZ = 60


def us(n):
  return n * CLK_MHZ


def bits_lsb(value, n):
  return [(value >> i) & 1 for i in range(n)]


def value_lsb(bits):
  return sum(b << i for i, b in enumerate(bits))


class Proc:
  """Device driven by a generator. The generator yields a number of clocks to wait, or a function to
  wait until it returns true."""

  def __init__(self, rig, gen):
    self.gen = gen
    self.wait = 0
    self.cond = None
    self.done = False
    rig.devices.append(self)

  def step(self, rig):
    if self.done:
      return
    if self.wait > 0:
      self.wait -= 1
      if self.wait > 0:
        return
    if self.cond is not None:
      if not self.cond():
        return
      self.cond = None
    while True:
      try:
        y = next(self.gen)
      except StopIteration:
        self.done = True
        return
      if isinstance(y, int):
        if y <= 0:
          continue
        self.wait = y
        return
      if y():
        continue
      self.cond = y
      return


def edge_runs(edges):
  """(fall time, rise time) of each low run in a list of (time, level) transitions."""
  out = []
  for i in range(len(edges) - 1):
    if edges[i][1] == 0 and edges[i + 1][1] == 1:
      out.append((edges[i][0], edges[i + 1][0]))
  return out


def level_at(edges, t):
  lv = edges[0][1]
  for et, el in edges:
    if et > t:
      break
    lv = el
  return lv


class EdgeLog:
  """Records the transitions of a signal read by `read(rig)` after its first rise."""

  def __init__(self, rig, read):
    self.read = read
    self.prev = 0
    self.edges = []
    rig.devices.append(self)

  def step(self, rig):
    v = self.read(rig)
    if v != self.prev:
      self.edges.append((rig.t, v))
      self.prev = v


def uart_frames(edges, start_falls, bit, nstop=1):
  """Decode 8N1 bytes (LSB first) whose start bits fall at the given times: returns (byte, frame ok)."""
  out = []
  for t0 in start_falls:
    bits = [level_at(edges, t0 + int((k + 0.5) * bit)) for k in range(9 + nstop)]
    ok = bits[0] == 0 and all(b == 1 for b in bits[9:])
    out.append((value_lsb(bits[1:9]), ok))
  return out


def decode_uart_stream(edges, bit, nstop, first_fall_ok=lambda t: True, stop_after=None):
  """Walk the falls of an edge list from the first one at or after the cutoff, decoding back-to-back
  frames. Returns (start time, byte, frame ok) per frame. A fall inside a frame is part of it."""
  out = []
  next_ok = None
  for fs, rs in edge_runs(edges):
    if next_ok is not None and fs < next_ok:
      continue
    if not first_fall_ok(fs):
      continue
    (byte, ok), = uart_frames(edges, [fs], bit, nstop)
    out.append((fs, byte, ok))
    next_ok = fs + int((9 + nstop - 0.5) * bit)
  return out


# ---- DMX512-A ----------------------------------------------------------------------------------
# Source: ANSI E1.11-2008 (USITT DMX512-A), section 8: 250 kbit/s, 8N2 slots (start bit, 8 data bits
# LSB first, 2 stop bits); a packet is break, mark-after-break, start code, then 1 to 512 slots. A
# receiver accepts a break of at least 88 us and a mark-after-break of at least 8 us (transmitters
# send at least 92 us and 12 us). A slot's low time is at most 9 bit times (36 us), so a longer low
# run is a break or an invalid break.

DMX_BIT = us(4)
DMX_BREAK_MIN, DMX_MAB_MIN = us(88), us(8)


def dmx_tx_prog(break_us, mab_us, slots):
  """Packets of start code and slots words from the TX FIFO (data in the low byte), one tick per
  microsecond. Logical pin 0 is the line, push-pull."""
  p = Prog()
  p.set("pins", 1, delay=31)
  p.set("pins", 1, delay=31)
  p.jmp("always", "brk")
  p.label("frame").set("pins", 1, delay=mab_us - 4)
  p.set("y", slots)  # slots after the start code
  p.label("next").pull()
  p.set("x", 7)
  p.set("pins", 0, delay=3)
  p.label("bit").out("pins", 1, delay=2)
  p.jmp("x--", "bit")
  p.set("pins", 1, delay=4)
  p.jmp("y--", "next")
  p.set("t", 0, delay=1)
  p.label("brk").set("pins", 0)
  p.set("x", break_us - 4)
  p.label("brkl").jmp("x--", "brkl")
  p.jmp("always", "frame")
  return p.words()


class DmxReceiver:
  """Receiver per E1.11: classifies low runs, then decodes slots at 250 kbit/s from the start code."""

  def __init__(self, rig, pad):
    self.pad = pad
    self.log = EdgeLog(rig, lambda r: r.pad_out(pad))

  def result(self):
    edges = self.log.edges
    frames, shorts, framing = [], [], 0
    cur = None
    next_ok = 0
    rise_of_break = None
    for fs, rs in edge_runs(edges):
      if fs < next_ok:
        continue
      low = rs - fs
      if low >= DMX_BREAK_MIN:
        cur = {"break": low, "mab": None, "slots": []}
        frames.append(cur)
        rise_of_break = rs
        continue
      if low > 9 * DMX_BIT:
        shorts.append(low)
        cur = None
        continue
      if cur is None:
        continue
      if cur["mab"] is None:
        cur["mab"] = fs - rise_of_break
      bits = [level_at(edges, fs + int((k + 0.5) * DMX_BIT)) for k in range(11)]
      if bits[0] != 0 or bits[9] != 1 or bits[10] != 1:
        framing += 1
      cur["slots"].append(value_lsb(bits[1:9]))
      next_ok = fs + 11 * DMX_BIT - DMX_BIT // 2
    return frames, shorts, framing


def dmx_payload(frame, slots):
  return [0x00] + [(i * 37 + frame * 11 + 5) & 0xFF for i in range(slots - 2)] + [0xFF if frame == 0 else 0x00]


async def scn_dmx_tx(rig, frames=2, slots=24, break_us=96, mab_us=12):
  """slots counts the slots after the start code. A break of at least 88 us and a mark-after-break of
  at least 8 us make a valid packet; a break of 87 us or a mark-after-break of 7 us is flagged."""
  rx = DmxReceiver(rig, 0)
  await rig.owner(0, 0, 0)
  await rig.engine_cfg(0, CLK_MHZ)
  await rig.load(0, dmx_tx_prog(break_us, mab_us, slots))
  words = []
  for f in range(frames):
    words += dmx_payload(f, slots + 1)
  assert len(words) == frames * (slots + 1)
  for w in words[:2]:
    await rig.tx_put(0, w)
  await rig.start(0)
  for w in words[2:]:
    await rig.tx_put_when_space(0, w)
  await rig.cycle(us(500))
  await rig.halt(0)
  got, shorts, framing = rx.result()
  if break_us >= 88 and mab_us >= 8:
    assert shorts == [] and framing == 0, (shorts, framing)
    assert len(got) >= frames, got
    for f in range(frames):
      assert got[f]["slots"] == dmx_payload(f, slots + 1), got[f]
      assert got[f]["break"] >= DMX_BREAK_MIN and got[f]["mab"] >= DMX_MAB_MIN, got[f]
  elif break_us < 88:
    assert got == [] and len(shorts) >= 1, (got, shorts)
  else:
    assert got[0]["mab"] < DMX_MAB_MIN, got
  assert await rig.err() == 0
  return {"breaks": [f["break"] for f in got[:frames]], "mab_ok": [f["mab"] >= DMX_MAB_MIN for f in got[:frames]],
          "slots": [f["slots"] for f in got[:frames]], "shorts": shorts[:1], "framing": framing}


# ---- LIN 2.x -----------------------------------------------------------------------------------
# Source: LIN Specification Package 2.2A (2010), chapter 2 (frame transfer) and 2.8.2 (checksum).
# 8N1 bytes, LSB first, on one open-drain line. A header is a break of at least 13 dominant bit times
# (a slave detects 11), a delimiter of at least 1 recessive bit time, the sync byte 0x55, and the
# protected identifier: id[5:0], P0 = id0^id1^id2^id4, P1 = ~(id1^id3^id4^id5). The response is 1 to 8
# data bytes and the checksum. The enhanced checksum is the inverted 8-bit sum with carry wrap-around
# over the protected identifier and the data bytes. This set runs at 19200 baud (3125 clocks per bit).

LIN_BIT = 3125
LIN_TICKS = 25  # engine ticks per bit, divider 125


def lin_parity(ident):
  b = bits_lsb(ident, 6)
  return ident | ((b[0] ^ b[1] ^ b[2] ^ b[4]) << 6) | ((1 - (b[1] ^ b[3] ^ b[4] ^ b[5])) << 7)


def lin_checksum(pid, data):
  s = pid
  for d in data:
    s += d
    if s > 255:
      s -= 255
  return (~s) & 0xFF


_labels = [0]


def uniq(prefix):
  _labels[0] += 1
  return "%s%d" % (prefix, _labels[0])


def lin_tx_byte(p):
  """Open-drain byte: OSR holds the inverted byte, LSB first; pindirs bit 0 pulls the line low."""
  b = LIN_TICKS
  l = uniq("tb")
  p.set("x", 7)
  p.set("pindirs", 1, delay=b - 1)
  p.label(l).out("pindirs", 1, delay=b - 2)
  p.jmp("x--", l)
  p.set("pindirs", 0, delay=b - 2)


def lin_rx_byte(p):
  """Wait for a start bit and shift the byte into the ISR (right shift: byte in bits 31:24); returns
  in the middle of the stop bit."""
  b = LIN_TICKS
  l = uniq("rb")
  p.wait(0, "pin", 0)
  p.set("x", 7, delay=17)
  p.set("pins", 0, delay=17)
  p.label(l).in_("pins", 1, delay=b - 2)
  p.jmp("x--", l)


def lin_parity_bit(p, bits, init):
  """x = parity of the selected bits of T (the identifier), plus init, in bit 0."""
  p.mov("osr", "none", "t")
  p.set("y", init)
  for i in range(6):
    if i in bits:
      l = uniq("pb")
      p.out("x", 1)
      p.jmp("!x", l)
      p.add("y", 1)
      p.label(l)
    else:
      p.out("null", 1)
  p.mov("osr", "none", "y")
  p.out("x", 1)


def lin_master_prog(n_data, break_bits=13):
  """Engine 0: a header per identifier word in the TX FIFO, then the response of n_data bytes and the
  checksum. Every header and response byte is also pushed to engine 1 (top-byte form), which checks
  the checksum. The protected identifier is computed here. Logical pin 0 is the line (pindirs 1 pulls
  it low); logical input 0 reads it."""
  p = Prog()
  p.set("pindirs", 0)
  p.label("main").pull()
  p.out("x", 6)
  p.mov("t", "none", "x")
  p.in_("x", 6)
  lin_parity_bit(p, (0, 1, 2, 4), 0)
  p.in_("x", 1)
  lin_parity_bit(p, (1, 3, 4, 5), 1)
  p.in_("x", 1)
  p.set("pindirs", 1, delay=24)
  p.set("x", break_bits - 3, delay=24)
  p.label("bl").jmp("x--", "bl", delay=24)
  p.set("pindirs", 0, delay=21)
  p.set("x", 0x55)
  p.mov("osr", "invert", "x")
  lin_tx_byte(p)
  p.mov("osr", "invert", "isr")
  p.out("null", 24)
  p.push(other=True)
  lin_tx_byte(p)
  p.set("y", n_data)
  p.label("rx")
  lin_rx_byte(p)
  p.push(other=True)
  p.jmp("y--", "rx")
  p.jmp("always", "main")
  return p.words()


def lin_fold(p):
  """x = x mod 255 style fold of a sum below 512 (carry out of bit 7 added back)."""
  l = uniq("fo")
  p.mov("osr", "none", "x")
  p.out("y", 8)
  p.out("x", 1)
  p.jmp("!x", l)
  p.add("y", 1)
  p.label(l).mov("x", "none", "y")


def lin_add_word(p):
  """x += the byte in bits 31:24 of the pulled word (taken from OSR), folded. Clobbers y."""
  la, l1, ld = uniq("ad"), uniq("a1"), uniq("ae")
  p.out("null", 24)
  p.out("y", 8)
  p.label(la).jmp("y--", l1)
  p.jmp("always", ld)
  p.label(l1).add("x", 1)
  p.jmp("always", la)
  p.label(ld)
  lin_fold(p)


def lin_check_prog(n_data):
  """Engine 1, master side: words are the protected identifier, n_data bytes, and the received checksum
  (top-byte form). Pushes each word to the RX FIFO, then 1 if the enhanced checksum is valid (the sum
  of all words folds to 0xFF), else 0."""
  words = n_data + 2
  p = Prog()
  p.label("frame").set("x", 0)
  p.set("t", words - 1)
  p.label("word").pull()
  p.mov("isr", "none", "osr")
  p.push()
  lin_add_word(p)
  p.mov("y", "none", "t")
  p.jmp("y--", "more")
  p.jmp("always", "done")
  p.label("more").mov("t", "none", "y")
  p.jmp("always", "word")
  p.label("done").add("x", -255)
  p.jmp("!x", "ok")
  p.set("x", 0)
  p.jmp("always", "report")
  p.label("ok").set("x", 1)
  p.label("report").mov("isr", "none", "x")
  p.push()
  p.jmp("always", "frame")
  return p.words()


def lin_slave_prog(pid, n_data):
  """Engine 0: answers headers carrying `pid` with n_data bytes from the TX FIFO (top-byte form) and
  the checksum computed by engine 1 (fed with the identifier and each data byte). A header with a
  different identifier byte, which includes a bad parity, gets no response."""
  p = Prog()
  p.set("pindirs", 0)
  p.label("idle").wait(1, "pin", 0)
  p.wait(0, "pin", 0)
  p.set("x", 9)
  p.label("bl").jmp("pin", "idle", pin=0)
  p.jmp("x--", "bl", delay=23)
  p.set("pins", 0, delay=15)
  p.jmp("pin", "idle", pin=0)
  p.wait(1, "pin", 0)
  lin_rx_byte(p)
  p.mov("osr", "none", "isr")
  p.out("null", 24)
  p.out("x", 8)
  p.add("x", -0x55)
  p.jmp("!x", "sync")
  p.jmp("always", "idle")
  p.label("sync")
  lin_rx_byte(p)
  p.mov("osr", "none", "isr")
  p.out("null", 24)
  p.out("x", 8)
  p.add("x", -pid)
  p.jmp("!x", "mine")
  p.jmp("always", "idle")
  p.label("mine").push(other=True)
  p.set("pins", 0, delay=31)
  p.set("y", n_data - 1)
  p.label("data").pull()
  p.mov("isr", "none", "osr")
  p.push(other=True)
  p.mov("osr", "invert", "osr")
  p.out("null", 24)
  lin_tx_byte(p)
  p.jmp("y--", "data")
  p.pull()
  p.mov("osr", "invert", "osr")
  p.out("null", 24)
  lin_tx_byte(p)
  p.jmp("always", "idle")
  return p.words()


def lin_sum_prog(n_data):
  """Engine 1, slave side: sums the identifier and n_data bytes, then pushes the inverted sum to
  engine 0's TX FIFO as the checksum byte."""
  p = Prog()
  p.label("frame").set("x", 0)
  p.set("t", n_data)
  p.label("word").pull()
  lin_add_word(p)
  p.mov("y", "none", "t")
  p.jmp("y--", "more")
  p.jmp("always", "done")
  p.label("more").mov("t", "none", "y")
  p.jmp("always", "word")
  p.label("done").mov("x", "invert", "x")
  p.in_("x", 8)
  p.push(other=True)
  p.jmp("always", "frame")
  return p.words()


class LinBus:
  """Wired-AND line on uio[0] with a pull-up: the chip pulls low with output enable and value 0."""

  def __init__(self, rig):
    self.node_low = 0
    self.level = 1
    rig.drive_uio(0, 1)
    rig.devices.append(self)
    self.log = EdgeLog(rig, lambda r: self.level)

  def step(self, rig):
    chip_low = (rig.uio_oe & 1) and not (rig.uio_out & 1)
    self.level = 0 if chip_low or self.node_low else 1
    rig.drive_uio(0, self.level)


class LinDecoder:
  """Frame decoder on the line level: a low run of at least 11 bit times is a break; bytes are sampled
  at bit centres. Reports the checks a LIN node applies."""

  def __init__(self, bus):
    self.bus = bus

  def result(self):
    edges = self.bus.log.edges
    frames = []
    cur = None
    rise = None
    next_ok = 0
    for fs, rs in edge_runs(edges):
      low = rs - fs
      if low >= 11 * LIN_BIT:
        cur = {"break": low, "delim": None, "bytes": [], "framing": []}
        frames.append(cur)
        rise = rs
        next_ok = 0
        continue
      if cur is None or fs < next_ok:
        continue
      if cur["delim"] is None:
        cur["delim"] = fs - rise
      bits = [level_at(edges, fs + int((k + 0.5) * LIN_BIT)) for k in range(10)]
      cur["bytes"].append(value_lsb(bits[1:9]))
      cur["framing"].append(bits[0] == 0 and bits[9] == 1)
      next_ok = fs + int(9.5 * LIN_BIT)
    out = []
    for f in frames:
      by = f["bytes"]
      d = {"break": f["break"], "delim": f["delim"], "sync": by[0] if by else None,
           "pid": by[1] if len(by) > 1 else None, "framing_ok": all(f["framing"])}
      if len(by) > 1:
        d["id"] = by[1] & 0x3F
        d["parity_ok"] = lin_parity(by[1] & 0x3F) == by[1]
        resp = by[2:]
        d["resp"] = resp
        d["cksum_ok"] = (lin_checksum(by[1], resp[:-1]) == resp[-1]) if len(resp) >= 2 else None
      out.append(d)
    return out


def lin_read_byte(bus):
  """Node-side receiver: returns the byte and leaves the generator at the end of its stop bit."""
  yield lambda: bus.level == 0
  yield LIN_BIT // 2
  v = 0
  for i in range(8):
    yield LIN_BIT
    v |= bus.level << i
  yield LIN_BIT
  return v


def lin_send_byte(bus, byte):
  for lv in [0] + bits_lsb(byte, 8) + [1]:
    bus.node_low = 1 - lv
    yield LIN_BIT
  bus.node_low = 0


def lin_slave_node(bus, plan):
  """Python slave: answers the k-th header with plan[k] = (identifier, data, checksum offset); a
  nonzero offset makes the checksum wrong."""
  k = 0
  while k < len(plan):
    yield lambda: bus.level == 0
    t0 = 0
    while bus.level == 0:
      t0 += 1
      yield 1
    if t0 < 11 * LIN_BIT:
      continue
    yield lambda: bus.level == 0
    sync = yield from lin_read_byte(bus)
    pid = yield from lin_read_byte(bus)
    ident, data, off = plan[k]
    k += 1
    assert sync == 0x55 and pid == lin_parity(ident), (hex(sync), hex(pid))
    yield LIN_BIT
    for b in list(data) + [(lin_checksum(pid, data) + off) & 0xFF]:
      yield from lin_send_byte(bus, b)


def lin_master_node(bus, headers, done):
  """Python master: each header is (break bits, identifier byte, bit times to wait for a response)."""
  yield 3 * LIN_BIT
  for brk, pid, wait_bits in headers:
    bus.node_low = 1
    yield brk * LIN_BIT
    bus.node_low = 0
    yield LIN_BIT
    yield from lin_send_byte(bus, 0x55)
    yield from lin_send_byte(bus, pid)
    yield wait_bits * LIN_BIT
    done.append(1)


async def collect_rx(rig, e, got, n, limit):
  for _ in range(limit // 200):
    if len(got) >= n:
      return
    await rig.cycle(200)
    got += await rig.rx_drain(e)
  assert len(got) >= n, "got %d of %d RX words" % (len(got), n)


LIN_DATA = {0x21: [0x11, 0x22, 0x33, 0x44], 0x2C: [0xA5, 0x5A, 0xFF, 0x00]}


async def scn_lin_master(rig, ids=(0x21, 0x2C, 0x21), bad=(1,), n_data=4, break_bits=13):
  """The chip sends headers; a Python slave answers, and frames listed in `bad` carry a wrong
  checksum. Engine 1 checks the checksum and reports 1 or 0 per frame."""
  bus = LinBus(rig)
  dec = LinDecoder(bus)
  Proc(rig, lin_slave_node(bus, [(i, LIN_DATA[i], 1 if k in bad else 0) for k, i in enumerate(ids)]))
  await rig.owner(7, 0, 0)
  await rig.insel(0, 0, 5)
  await rig.engine_cfg(0, 125)
  await rig.engine_cfg(1, 1)
  await rig.load(0, lin_master_prog(n_data, break_bits))
  await rig.load(1, lin_check_prog(n_data))
  await rig.tx_put(0, ids[0])
  await rig.start(1)
  await rig.start(0)
  got = []
  for i in ids[1:]:
    await rig.cycle(LIN_BIT * 40)
    got += await rig.rx_drain(1)
    await rig.tx_put_when_space(0, i)
  per = n_data + 3
  await collect_rx(rig, 1, got, per * len(ids), LIN_BIT * 120 * len(ids))
  frames = dec.result()
  assert len(frames) >= len(ids)
  frames = frames[:len(ids)]
  status = [got[per * k + per - 1] for k in range(len(ids))]
  assert status == [0 if k in bad else 1 for k in range(len(ids))], status
  for k, f in enumerate(frames):
    assert f["break"] >= 13 * LIN_BIT and f["delim"] >= LIN_BIT, f
    assert f["sync"] == 0x55 and f["parity_ok"] and f["framing_ok"], f
    assert f["id"] == ids[k] and f["resp"][:-1] == LIN_DATA[ids[k]], f
    assert f["cksum_ok"] == (k not in bad), f
  assert await rig.err() == 0
  return {"frames": frames, "rx": [w >> 24 if (j % per) != per - 1 else w for j, w in enumerate(got)]}


async def scn_lin_slave(rig, n_data=4):
  """A Python master sends headers; the chip answers identifier 0x2D. Cases: matching header, other
  identifier, wrong parity on the protected identifier, a break of 11 bits (the shortest a slave must
  detect, answered), and a break of 9 bits (not a break, ignored)."""
  mine = 0x2D
  pid = lin_parity(mine)
  slot = (n_data + 3) * 10
  headers = [(13, pid, slot), (13, lin_parity(0x10), 20), (13, pid ^ 0x80, 20), (11, pid, slot), (9, pid, 20)]
  datas = [[0xC1, 0x02, 0x7F, 0x80], [0x00, 0xFF, 0x55, 0xAA]]
  bus = LinBus(rig)
  dec = LinDecoder(bus)
  done = []
  await rig.owner(7, 0, 0)
  await rig.insel(0, 0, 5)
  await rig.engine_cfg(0, 125)
  await rig.engine_cfg(1, 1)
  await rig.load(0, lin_slave_prog(pid, n_data))
  await rig.load(1, lin_sum_prog(n_data))
  for b in datas[0]:
    await rig.tx_put(0, b << 24)
  await rig.start(1)
  await rig.start(0)
  Proc(rig, lin_master_node(bus, headers, done))
  await rig.run_until(lambda: len(done) >= 1, LIN_BIT * 200)
  for b in datas[1]:
    await rig.tx_put_when_space(0, b << 24)
  await rig.run_until(lambda: len(done) == len(headers), LIN_BIT * 400)
  await rig.cycle(LIN_BIT * 5)
  frames = dec.result()
  assert len(frames) == 4, frames
  assert [f["id"] for f in frames] == [mine, 0x10, mine, mine], frames
  assert frames[0]["resp"][:-1] == datas[0] and frames[0]["cksum_ok"] and frames[0]["parity_ok"], frames[0]
  assert frames[1]["resp"] == [] and frames[1]["parity_ok"], frames[1]
  assert frames[2]["resp"] == [] and not frames[2]["parity_ok"], frames[2]
  ck = lin_checksum(pid, datas[1])
  assert frames[3]["resp"] == datas[1] + [ck, 0x00, 0x55, pid], frames[3]  # the 9-bit break reads as a 0x00 byte, then its header
  assert all(f["framing_ok"] for f in frames)
  assert await rig.err() == 0
  return {"frames": frames}


# ---- MIDI 1.0 ----------------------------------------------------------------------------------
# Source: MIDI 1.0 Detailed Specification (MMA/AMEI), "Hardware" and "Running status": 31.25 kbaud,
# 8N1, LSB first, idle high (the logic-level stream of the current loop, before the opto-coupler). A
# status byte has bit 7 set; the data bytes of a channel voice message do not. A transmitter may omit
# a status byte that equals the previous one (running status), and a receiver then reuses the last
# status byte. Note Off (0x8n) and Note On (0x9n) carry two data bytes; Note On with velocity 0 means
# Note Off. 31.25 kbaud is 1920 clocks per bit, 15 ticks at divider 128.

MIDI_BIT = 1920
MIDI_TICKS = 15
MIDI_DIV = 128


def midi_tx_byte(p):
  b = MIDI_TICKS
  l = uniq("mt")
  p.set("x", 7)
  p.set("pins", 0, delay=b - 1)
  p.label(l).out("pins", 1, delay=b - 2)
  p.jmp("x--", l)
  p.set("pins", 1, delay=b - 2)


def midi_tx_prog():
  """Words from the TX FIFO: status | data1 << 8 | data2 << 16. The status byte is sent only when it
  differs from the previous one (T holds the last status; 0 is never a status). Logical pin 0."""
  p = Prog()
  p.set("pins", 1)
  p.set("t", 0)
  p.label("loop").pull()
  p.mov("isr", "none", "osr")
  p.out("y", 8)
  p.mov("x", "none", "t")
  p.jmp("x!=y", "st")
  p.jmp("always", "d1")
  p.label("st").mov("t", "none", "y")
  p.mov("osr", "none", "isr")
  midi_tx_byte(p)
  p.label("d1")
  midi_tx_byte(p)
  midi_tx_byte(p)
  p.jmp("always", "loop")
  return p.words()


def midi_rx_byte(p):
  """Next byte into the ISR (byte in bits 31:24). The first wait skips the stop bit, so the byte is
  complete about 1.5 bit times before the next start bit can arrive."""
  b = MIDI_TICKS
  l = uniq("mr")
  p.wait(1, "pin", 0)
  p.wait(0, "pin", 0)
  p.set("x", 6, delay=19)
  p.label(l).in_("pins", 1, delay=b - 2)
  p.jmp("x--", l)
  p.in_("pins", 1)


def midi_split(p):
  """y = 1 if the received byte is a status byte; x = its low 7 bits."""
  p.mov("osr", "none", "isr")
  p.out("null", 24)
  p.out("x", 7)
  p.out("y", 1)


def midi_rx_prog():
  """Reassembles channel messages with two data bytes, using running status. Pushes
  status << 24 | data2 << 16 | data1 << 8 (low byte unspecified). A new status byte discards a partly
  received message; data bytes before the first status byte are ignored. T holds 0x100 | low 7 bits
  of the running status, 0 if none."""
  p = Prog()
  p.set("t", 0)
  p.label("first")
  midi_rx_byte(p)
  midi_split(p)
  p.jmp("!y", "d1")
  p.add("x", 0x100)
  p.mov("t", "none", "x")
  p.jmp("always", "first")
  p.label("d1").mov("x", "none", "t")
  p.jmp("!x", "first")
  midi_rx_byte(p)
  midi_split(p)
  p.jmp("!y", "d2")
  p.add("x", 0x100)
  p.mov("t", "none", "x")
  p.jmp("always", "first")
  p.label("d2").mov("x", "none", "t")
  p.in_("x", 7)
  p.set("x", 1)
  p.in_("x", 1)
  p.push()
  p.jmp("always", "first")
  return p.words()


def midi_messages(stream):
  """Messages of a byte stream per MIDI 1.0, with running status. Channel voice messages 0x80-0xEF
  take 2 data bytes here (the stream uses Note On/Off); data bytes without a status are dropped."""
  out, status, data = [], None, []
  for b in stream:
    if b >= 0x80:
      status, data = b, []
    elif status is not None:
      data.append(b)
      if len(data) == 2:
        out.append((status, data[0], data[1]))
        data = []
  return out


def midi_running_status_wire(msgs):
  wire, last = [], None
  for st, d1, d2 in msgs:
    if st != last:
      wire.append(st)
      last = st
    wire += [d1, d2]
  return wire


MIDI_MSGS = [(0x90, 60, 100), (0x90, 64, 100), (0x90, 67, 0), (0x80, 60, 64), (0x80, 64, 64), (0x91, 62, 90), (0x91, 62, 0)]


async def scn_midi_tx(rig, msgs=MIDI_MSGS):
  log = EdgeLog(rig, lambda r: r.pad_out(0))
  await rig.owner(0, 0, 0)
  await rig.engine_cfg(0, MIDI_DIV)
  await rig.load(0, midi_tx_prog())
  words = [st | (d1 << 8) | (d2 << 16) for st, d1, d2 in msgs]
  for w in words[:2]:
    await rig.tx_put(0, w)
  await rig.start(0)
  for w in words[2:]:
    await rig.tx_put_when_space(0, w)
  wire = midi_running_status_wire(msgs)
  await rig.cycle(MIDI_BIT * 10 * (len(wire) + 2))
  await rig.halt(0)
  frames = decode_uart_stream(log.edges, MIDI_BIT, 1)
  got = [b for _, b, _ in frames]
  assert all(ok for _, _, ok in frames)
  assert got == wire, (got, wire)
  assert midi_messages(got) == list(msgs)
  gaps = [b[0] - a[0] for a, b in zip(frames, frames[1:])]
  assert min(gaps) >= 10 * MIDI_BIT, gaps
  assert await rig.err() == 0
  return {"wire": got}


MIDI_STREAM = [0x40, 0x41, 0x90, 0x3C, 0x64, 0x3E, 0x64, 0x3C, 0x00, 0x80, 0x3C, 0x40, 0x90, 0x3C, 0x91, 0x40, 0x50,
               0x42, 0x20]


async def scn_midi_rx(rig, stream=MIDI_STREAM, gap_bits=0):
  """gap_bits = 0 sends the bytes back to back, the least time the receiver gets between them."""
  await rig.insel(0, 0, 0)
  await rig.engine_cfg(0, MIDI_DIV)
  await rig.load(0, midi_rx_prog())
  src = UartSource(rig, 3, MIDI_BIT, stream, start_at=2 * MIDI_BIT, gap_bits=gap_bits)
  await rig.start(0)
  src.begin(rig)
  want = midi_messages(stream)
  got = []
  for _ in range(len(stream) // 3 + 4):
    await rig.cycle(MIDI_BIT * 10 * 3)
    got += await rig.rx_drain(0)
  msgs = [(w >> 24, (w >> 8) & 0xFF, (w >> 16) & 0xFF) for w in got]
  assert msgs == want, (msgs, want)
  assert await rig.err() == 0
  return {"msgs": msgs}


# ---- IrDA SIR ----------------------------------------------------------------------------------
# Source: IrDA Serial Infrared Physical Layer Specification v1.4 (IrPHY), SIR section: UART framing
# (8N1, LSB first) at 115.2 kbaud; a 0 bit is a light pulse, a 1 bit is no pulse, and the pulse
# width is 3/16 of the bit time nominally (1.63 us), at least 1.41 us and at most 2.71 us at 115.2
# kbaud; the receiver output (RXD) is the pulse inverted, so it idles high and pulses low. The chip
# uses a 520-clock bit cell (115 385 baud, +0.16 %) so that pulses are whole engine ticks (20 clocks).

IR_CELL = 520
IR_TICKS = 26  # ticks per bit cell at divider 20
IR_DIV = 20
IR_NOMINAL_CELL = 60e6 / 115200
IR_PULSE_MIN, IR_PULSE_MAX = round(1.41 * CLK_MHZ), round(2.71 * CLK_MHZ)


def irda_tx_prog():
  """8N1 bytes from the TX FIFO, the line is logical pin 0 and idles low. Every bit cell is 26
  ticks and a 0 bit starts a 5-tick (100 clock) pulse 3 ticks into the cell, the start bit included."""
  p = Prog()
  p.set("pins", 0)
  p.label("next").pull()
  p.set("x", 7)
  p.set("pins", 1, delay=4)
  p.set("pins", 0, delay=18)
  p.label("bit").out("y", 1)
  p.jmp("!y", "zero")
  p.set("pins", 0, delay=22)
  p.jmp("x--", "bit")
  p.jmp("always", "stop")
  p.label("zero").set("pins", 1, delay=4)
  p.set("pins", 0, delay=17)
  p.jmp("x--", "bit")
  p.jmp("always", "stop")
  p.label("stop").set("pins", 0, delay=23)
  p.jmp("always", "next")
  return p.words()


def irda_rx_prog():
  """Logical input 0 is the active-low receiver output. After the start pulse falls, each bit is
  sampled 1 cell plus 2 ticks later, 40 clocks into where its pulse would be. The ISR shifts right
  with autopush at 8 bits."""
  p = Prog()
  p.label("idle").wait(0, "pin", 0)
  p.set("x", 7, delay=26)
  p.label("bit").in_("pins", 1, delay=24)
  p.jmp("x--", "bit")
  p.jmp("always", "idle")
  return p.words()


class IrdaDecoder:
  """Reads the pad as the transmit LED drive: a high pulse is a 0 bit. Frames start at a pulse; the
  bit number of a later pulse is its start time over the nominal bit cell, rounded."""

  def __init__(self, rig, pad):
    self.log = EdgeLog(rig, lambda r: r.pad_out(pad))

  def result(self):
    edges = self.log.edges
    pulses = [(edges[i][0], edges[i + 1][0] - edges[i][0]) for i in range(len(edges) - 1) if edges[i][1] == 1]
    frames, widths = [], []
    cur = None
    for t, w in pulses:
      widths.append(w)
      n = round((t - cur["t0"]) / IR_NOMINAL_CELL) if cur else None
      if cur is None or n >= 10:
        cur = {"t0": t, "bits": [1] * 10}
        cur["bits"][0] = 0
        frames.append(cur)
        continue
      cur["bits"][n] = 0
    out = []
    for f in frames:
      b = f["bits"]
      out.append((value_lsb(b[1:9]), b[9] == 1))
    return out, widths


async def scn_irda_tx(rig, data=(0x00, 0xFF, 0x55, 0xA5, 0x3C, 0x81, 0x7E)):
  dec = IrdaDecoder(rig, 0)
  await rig.owner(0, 0, 0)
  await rig.engine_cfg(0, IR_DIV)
  await rig.load(0, irda_tx_prog())
  for w in data[:2]:
    await rig.tx_put(0, w)
  await rig.start(0)
  for w in data[2:]:
    await rig.tx_put_when_space(0, w)
  await rig.cycle(IR_CELL * 12 * len(data))
  await rig.halt(0)
  frames, widths = dec.result()
  assert [f[0] for f in frames] == list(data), frames
  assert all(f[1] for f in frames), frames
  assert min(widths) >= IR_PULSE_MIN and max(widths) <= IR_PULSE_MAX, (min(widths), max(widths))
  assert len(frames) == len(data)
  assert await rig.err() == 0
  return {"bytes": [f[0] for f in frames], "widths": (min(widths), max(widths))}


class IrdaSource:
  """Receiver output model: idles high, a 0 bit is a low pulse of `width` clocks at the start of its
  bit cell (cells of the nominal 115200 baud)."""

  def __init__(self, rig, pad_bit, data, width, start_at, gap_cells=0):
    self.bit = pad_bit
    self.start = None
    self.start_at = start_at
    self.pulses = []
    t = 0
    for byte in data:
      bits = [0] + bits_lsb(byte, 8) + [1]
      for k, b in enumerate(bits):
        if b == 0:
          self.pulses.append((t + round(k * IR_NOMINAL_CELL), width))
      t += round((10 + gap_cells) * IR_NOMINAL_CELL)
    rig.drive_ui(pad_bit, 1)
    rig.devices.append(self)

  def begin(self, rig):
    self.start = rig.t + self.start_at

  def step(self, rig):
    if self.start is None:
      return
    t = rig.t - self.start
    low = any(p <= t < p + w for p, w in self.pulses)
    rig.drive_ui(self.bit, 0 if low else 1)


async def scn_irda_rx(rig, data=(0x00, 0xFF, 0x55, 0xA5, 0x3C, 0x81, 0x7E), width=98, gap_cells=0):
  """width is the pulse width in clocks: 85 and 162 are the specified minimum and maximum."""
  await rig.insel(0, 0, 0)
  await rig.engine_cfg(0, IR_DIV, SHIFTCFG_UART_RX_AUTOPUSH)
  await rig.load(0, irda_rx_prog())
  src = IrdaSource(rig, 3, data, width, start_at=IR_CELL * 3, gap_cells=gap_cells)
  await rig.start(0)
  src.begin(rig)
  got = []
  for _ in range(len(data) + 2):
    await rig.cycle(IR_CELL * 10)
    got += [w >> 24 for w in await rig.rx_drain(0)]
  assert got == list(data), got
  assert await rig.err() == 0
  return {"bytes": got}


# ---- SPI target (the chip answers an external master) ---------------------------------------------
# Source: Motorola/Freescale SPI Block Guide V04.01, clock phase and polarity. Mode 0 (CPOL 0, CPHA 0):
# SCK idles low, data are sampled on the rising edge and the target changes MISO after the falling
# edge (the first bit is valid while CS_n falls). Mode 3 (CPOL 1, CPHA 1): SCK idles high, data change
# on the falling (leading) edge and are sampled on the rising (trailing) edge. MSB first. CS_n
# frames each transaction, and MISO is released while CS_n is high.
# The register protocol is the usual one for sensors: command 0x03 reads and 0x02 writes, then an
# address byte, then the data byte.

SPI_REGS = {0: 0x5A, 1: 0xC3}
SPI_SCRATCH = 2


def spi_wait(p, level):
  """Wait for SCK = level, leaving through `abort` when CS_n goes high."""
  l = uniq("sw")
  if level == 1:
    d = uniq("sd")
    p.label(l).jmp("pin", "abort", pin=2)
    p.jmp("pin", d, pin=1)
    p.jmp("always", l)
    p.label(d)
  else:
    p.label(l).jmp("pin", "abort", pin=2)
    p.jmp("pin", l, pin=1)


def spi_rx_byte(p, cpha, tail):
  """Byte into the ISR (left shift: byte in bits 7:0). tail = wait for the falling edge after the
  last bit (mode 0 only)."""
  l = uniq("sr")
  p.set("x", 6)
  p.label(l)
  if cpha == 0:
    spi_wait(p, 1)
    p.in_("pins", 1)
    spi_wait(p, 0)
    p.jmp("x--", l)
    spi_wait(p, 1)
    p.in_("pins", 1)
    if tail:
      spi_wait(p, 0)
  else:
    spi_wait(p, 0)
    spi_wait(p, 1)
    p.in_("pins", 1)
    p.jmp("x--", l)
    spi_wait(p, 0)
    spi_wait(p, 1)
    p.in_("pins", 1)


SHIFTCFG_SPI_TARGET = 1 << 13  # ISR shifts left, OSR shifts right


def spi_target_prog(mode):
  """Logical inputs: 0 MOSI, 1 SCK, 2 CS_n. Logical output 0 is MISO, enabled only while CS_n is low.
  Register 0 and 1 are constants, register 2 is written by command 0x02 and kept in T; other
  addresses read 0. An unknown command is ignored until CS_n rises."""
  cpha = 1 if mode == 3 else 0
  p = Prog()
  p.set("pindirs", 0)
  p.set("pins", 0)
  p.set("t", 0)
  p.label("idle").wait(0, "pin", 2)
  p.set("pindirs", 1)
  spi_rx_byte(p, cpha, True)
  p.mov("osr", "none", "isr")
  p.out("x", 8)
  p.add("x", -3)
  p.jmp("!x", "rd")
  p.add("x", 1)
  p.jmp("!x", "wr")
  p.wait(1, "pin", 2)
  p.jmp("always", "abort")
  p.label("wr")
  spi_rx_byte(p, cpha, True)
  p.mov("osr", "none", "isr")
  p.out("y", 8)
  spi_rx_byte(p, cpha, False)
  p.add("y", -SPI_SCRATCH)
  p.jmp("!y", "store")
  p.wait(1, "pin", 2)
  p.jmp("always", "abort")
  p.label("store").mov("osr", "none", "isr")
  p.out("x", 8)
  p.mov("t", "none", "x")
  p.wait(1, "pin", 2)
  p.jmp("always", "abort")
  p.label("rd")
  spi_rx_byte(p, cpha, False)
  p.mov("osr", "none", "isr")
  p.out("x", 8)
  p.jmp("!x", "r0")
  p.add("x", -1)
  p.jmp("!x", "r1")
  p.add("x", -1)
  p.jmp("!x", "r2")
  p.set("x", 0)
  p.jmp("always", "send")
  p.label("r0").set("x", SPI_REGS[0])
  p.jmp("always", "send")
  p.label("r1").set("x", SPI_REGS[1])
  p.jmp("always", "send")
  p.label("r2").mov("x", "none", "t")
  p.label("send").mov("osr", "reverse", "x")
  p.out("null", 24)
  p.set("x", 7)
  p.label("tx")
  spi_wait(p, 0)
  p.out("pins", 1)
  spi_wait(p, 1)
  p.jmp("!x", "fin")
  p.add("x", -1)
  p.jmp("always", "tx")
  p.label("fin").wait(1, "pin", 2)
  p.label("abort").set("pindirs", 0)
  p.set("pins", 0)
  p.jmp("always", "idle")
  return p.words()


class SpiMaster:
  """External master on ui_in[3] MOSI, ui_in[4] SCK, ui_in[5] CS_n; MISO is uio[0] with its output
  enable. half is the SCK half period in clocks. Each transaction is (bytes, bits clocked); bits
  clocked below 8 * len(bytes) ends the transaction early. Records the MISO byte sampled with each
  byte, None where the chip does not drive MISO."""

  def __init__(self, rig, mode, half, txns, setup=40, gap=60):
    self.rig = rig
    self.mode, self.half, self.setup, self.gap = mode, half, setup, gap
    self.cpol = 1 if mode == 3 else 0
    self.rx = []
    self.released = []
    rig.drive_ui(3, 0)
    rig.drive_ui(4, self.cpol)
    rig.drive_ui(5, 1)
    self.txns = txns
    self.proc = None

  def begin(self):
    self.proc = Proc(self.rig, self.run(self.txns))

  def miso(self):
    return (self.rig.uio_out & 1) if self.rig.uio_oe & 1 else None

  def run(self, txns):
    r = self.rig
    yield self.setup
    for data, nbits in txns:
      r.drive_ui(5, 0)
      yield self.setup
      got, count = [], 0
      for byte in data:
        v = 0
        miso_ok = True
        for i in range(7, -1, -1):
          if count == nbits:
            break
          count += 1
          if self.mode == 0:
            r.drive_ui(3, (byte >> i) & 1)
            yield self.half
            r.drive_ui(4, 1)
            m = self.miso()
            yield self.half
            r.drive_ui(4, 0)
          else:
            r.drive_ui(4, 0)
            r.drive_ui(3, (byte >> i) & 1)
            yield self.half
            r.drive_ui(4, 1)
            m = self.miso()
            yield self.half
          miso_ok = miso_ok and m is not None
          v = (v << 1) | (m or 0)
        got.append(v if miso_ok else None)
      r.drive_ui(4, self.cpol)
      yield self.half
      r.drive_ui(5, 1)
      yield 8
      self.released.append(self.miso() is None)
      self.rx.append(got)
      yield self.gap


SPI_TXNS = [
  ([0x03, 0, 0], 24), ([0x03, 1, 0], 24), ([0x03, 2, 0], 24),
  ([0x02, 2, 0x6B], 24), ([0x03, 2, 0], 24),
  ([0x77, 1, 0x00], 24), ([0x03, 0, 0], 24),
  ([0x02, 2, 0xFF], 21), ([0x03, 2, 0], 24),
  ([0x03, 1, 0], 11), ([0x03, 1, 0], 24),
  ([0x03, 5, 0], 24),
]


async def scn_spi_target(rig, mode=0, half=24, txns=SPI_TXNS):
  """The chip as SPI target, mode 0 or 3. The cases cover every register, a write and read back,
  an unknown command, a write cut off mid-byte (not stored), a read cut off mid-address, and an
  address with no register. half is the SCK half period in clocks."""
  m = SpiMaster(rig, mode, half, txns)
  await rig.owner(7, 0, 0)
  await rig.insel(0, 0, 0)
  await rig.insel(0, 1, 1)
  await rig.insel(0, 2, 2)
  await rig.engine_cfg(0, 1, SHIFTCFG_SPI_TARGET)
  await rig.load(0, spi_target_prog(mode))
  await rig.start(0)
  m.begin()
  await rig.run_until(lambda: m.proc.done, (len(txns) * 30 * half) + 20000)
  want, got = [], []
  scratch = 0
  for (data, nbits), r in zip(txns, m.rx):
    cmd, addr, val = data
    if nbits == 24 and cmd == 0x03:
      want.append(SPI_REGS.get(addr, scratch if addr == SPI_SCRATCH else 0))
      got.append(r[2])
    if nbits == 24 and cmd == 0x02 and addr == SPI_SCRATCH:
      scratch = val
  assert got == want, (got, want)
  assert all(m.released), m.released
  assert await rig.err() == 0
  return {"mode": mode, "read": got}


# ---- I2C target (the chip answers an external master) ---------------------------------------------
# Source: NXP UM10204 I2C-bus specification Rev. 6, section 3: START and STOP are SDA edges while SCL
# is high, data change only while SCL is low, the target pulls SDA low in the ninth clock to
# acknowledge, and a target may hold SCL low to stretch the clock. Timing (Table 10, in clocks at 60
# MHz): standard mode tLOW 4.7 us (282), tHIGH 4.0 us (240), tSU;STA 4.7 us, tHD;STA 4.0 us, tSU;STO
# 4.0 us, tBUF 4.7 us; fast mode tLOW 1.3 us (78), tHIGH 0.6 us (36), tSU;STA, tHD;STA, tSU;STO 0.6 us
# (36), tBUF 1.3 us (78). A master holds SDA at least 300 ns (18 clocks) after SCL falls (section 3.1.3).

I2C_TIMING = {  # tLOW, tHIGH, tSU;STA, tHD;STA, tSU;STO, tBUF, tHD;DAT
  "standard": (282, 240, 282, 240, 240, 282, 18),
  "fast": (78, 36, 36, 36, 36, 78, 18),
}
I2C_TARGET_ADDR = 0x42


def i2c_rx_byte(p):
  """Byte into the ISR (left shift) with the ninth clock left to the caller. Detects, while the first
  bit's SCL is high, an SDA edge: a rise is a STOP (back to idle), a fall a repeated START."""
  f0, f0b, f1, f1b, fd, rb = (uniq(n) for n in ("f0", "fb", "f1", "fc", "fd", "rb"))
  p.wait(1, "pin", 1)
  p.in_("pins", 1)
  p.jmp("pin", f1, pin=0)
  p.label(f0).jmp("pin", f0b, pin=1)
  p.jmp("always", fd)
  p.label(f0b).jmp("pin", "idle", pin=0)
  p.jmp("always", f0)
  p.label(f1).jmp("pin", f1b, pin=1)
  p.jmp("always", fd)
  p.label(f1b).jmp("pin", f1, pin=0)
  p.jmp("always", "start")
  p.label(fd).set("x", 6)
  p.label(rb).wait(1, "pin", 1)
  p.in_("pins", 1)
  p.wait(0, "pin", 1)
  p.jmp("x--", rb)


def i2c_ack(p, stretch=0, release=True):
  """Pull SDA low for the ninth clock; with stretch, then hold SCL low for 32 * (stretch + 1) ticks.
  With release False the stretch ends still holding SCL, so the caller can set up SDA first."""
  p.set("pindirs", 1)
  p.wait(1, "pin", 1)
  p.wait(0, "pin", 1)
  if stretch:
    l = uniq("st")
    p.set("pindirs", 2)
    p.set("x", stretch)
    p.label(l).jmp("x--", l, delay=31)
  if release:
    p.set("pindirs", 0)


def i2c_target_prog(addr7=I2C_TARGET_ADDR, stretch=0):
  """Logical pin 0 is SDA and 1 is SCL, both open drain (pindirs bit 0 and bit 1 pull low). Register 0
  is the only register: a write transaction is the address, the register index (0, else NACK), then
  data bytes, each stored in T; a read returns T for every byte until the master NACKs. Any other
  address is not acknowledged."""
  p = Prog()
  p.set("pindirs", 0)
  p.set("pins", 0)
  p.set("t", 0)
  p.label("idle").jmp("pin", "i1", pin=1)
  p.jmp("always", "idle")
  p.label("i1").jmp("pin", "i2", pin=0)
  p.jmp("always", "idle")
  p.label("i2").jmp("pin", "i3", pin=1)
  p.jmp("always", "idle")
  p.label("i3").jmp("pin", "i2", pin=0)
  p.label("start").wait(0, "pin", 1)
  i2c_rx_byte(p)
  p.mov("osr", "none", "isr")
  p.out("y", 1)
  p.out("x", 7)
  p.add("x", -addr7)
  p.jmp("!x", "match")
  p.jmp("always", "idle")
  p.label("match")
  if stretch:
    # The first read bit must be on SDA before SCL is released: OUT pindirs rewrites all enables,
    # so the bit is set with SET while bit 1 (SCL) is still held.
    i2c_ack(p, stretch, release=False)
    p.jmp("!y", "wrel")
    p.mov("osr", "reverse", "t")
    p.mov("osr", "invert", "osr")
    p.out("null", 24)
    p.out("y", 1)
    p.set("x", 7)
    p.jmp("!y", "rb0")
    p.set("pindirs", 3, delay=2)
    p.set("pindirs", 1)
    p.jmp("always", "rclk")
    p.label("rb0").set("pindirs", 2, delay=2)
    p.set("pindirs", 0)
    p.label("rclk").wait(1, "pin", 1)
    p.wait(0, "pin", 1)
    p.jmp("x--", "rbit")
    p.label("wrel").set("pindirs", 0)
    p.jmp("always", "wr")
  else:
    i2c_ack(p)
    p.jmp("!y", "wr")
  p.label("rbyte").mov("osr", "reverse", "t")
  p.mov("osr", "invert", "osr")
  p.out("null", 24)
  p.set("x", 7)
  p.label("rbit").out("pindirs", 1)
  p.wait(1, "pin", 1)
  p.wait(0, "pin", 1)
  p.jmp("x--", "rbit")
  p.set("pindirs", 0)
  p.wait(1, "pin", 1)
  p.jmp("pin", "idle", pin=0)
  p.wait(0, "pin", 1)
  p.jmp("always", "rbyte")
  p.label("wr")
  i2c_rx_byte(p)
  p.mov("osr", "none", "isr")
  p.out("x", 8)
  p.jmp("!x", "reg0")
  p.jmp("always", "idle")
  p.label("reg0")
  i2c_ack(p)
  p.label("wd")
  i2c_rx_byte(p)
  p.mov("osr", "none", "isr")
  p.out("x", 8)
  p.mov("t", "none", "x")
  i2c_ack(p)
  p.jmp("always", "wd")
  return p.words()


class I2cWire:
  """Wired-AND SDA and SCL on uio[0] and uio[1]; the master side is driven by sda_m and scl_m
  (1 releases)."""

  def __init__(self, rig):
    self.sda_m = self.scl_m = 1
    self.sda = self.scl = 1
    self.chip_sda = 0
    self.sda_while_scl_high = 0
    rig.drive_uio(0, 1)
    rig.drive_uio(1, 1)
    rig.devices.append(self)
    self.scl_log = EdgeLog(rig, lambda r: self.scl)

  def step(self, rig):
    chip_sda = (rig.uio_oe & 1) and not (rig.uio_out & 1)
    chip_scl = (rig.uio_oe & 2) and not (rig.uio_out & 2)
    if self.scl and chip_scl == 0 and chip_sda != self.chip_sda:
      self.sda_while_scl_high += 1
    self.chip_sda = chip_sda
    self.sda = 0 if self.sda_m == 0 or chip_sda else 1
    self.scl = 0 if self.scl_m == 0 or chip_scl else 1
    rig.drive_uio(0, self.sda)
    rig.drive_uio(1, self.scl)


def i2c_master(wire, mode, ops, log, results):
  """Master per UM10204. ops: ("S",), ("P",), ("W", byte), ("R", ack). Waits for SCL to be released
  by the target (clock stretching) before timing its high period."""
  t_low, t_high, t_su_sta, t_hd_sta, t_su_sto, t_buf, t_hd_dat = I2C_TIMING[mode]
  w = wire

  def bit(v):
    yield t_hd_dat
    w.sda_m = v
    yield t_low - t_hd_dat
    w.scl_m = 1
    yield lambda: w.scl == 1
    yield t_high
    sample = w.sda
    w.scl_m = 0
    return sample

  yield t_buf
  for op in ops:
    if op[0] == "S":
      if w.scl_m == 0:
        w.sda_m = 1
        yield t_hd_dat
        w.scl_m = 1
        yield lambda: w.scl == 1
        yield t_su_sta
      w.sda_m = 0
      yield t_hd_sta
      w.scl_m = 0
      log.append("S")
    elif op[0] == "W":
      for i in range(7, -1, -1):
        yield from bit((op[1] >> i) & 1)
      nack = yield from bit(1)
      if log and log[-1] == "S":
        log.append(("A", op[1] >> 1, "WR"[op[1] & 1], 1 - nack))
      else:
        log.append(("W", op[1], 1 - nack))
    elif op[0] == "R":
      v = 0
      for _ in range(8):
        v = (v << 1) | (yield from bit(1))
      yield from bit(0 if op[1] else 1)
      log.append(("R", v, op[1]))
      results.append(v)
    else:
      yield t_hd_dat
      w.sda_m = 0
      yield t_low - t_hd_dat
      w.scl_m = 1
      yield lambda: w.scl == 1
      yield t_su_sto
      w.sda_m = 1
      log.append("P")
      yield t_buf


I2C_OPS = [
  ("S",), ("W", 0x84), ("W", 0x00), ("W", 0x5A), ("P",),
  ("S",), ("W", 0x84), ("W", 0x00), ("S",), ("W", 0x85), ("R", 1), ("R", 0), ("P",),
  ("S",), ("W", 0x86), ("P",),
  ("S",), ("W", 0x84), ("W", 0x05), ("P",),
  ("S",), ("W", 0x84), ("W", 0x00), ("W", 0xC3), ("W", 0x3C), ("P",),
  ("S",), ("W", 0x85), ("R", 0), ("P",),
]


def i2c_expected_log(ops, addr7=I2C_TARGET_ADDR):
  """Events a master sees from a compliant target with one register at index 0."""
  log, reg, state = [], 0, "idle"
  for op in ops:
    if op[0] == "S":
      log.append("S")
      state = "addr"
    elif op[0] == "P":
      log.append("P")
      state = "idle"
    elif op[0] == "W":
      if state == "addr":
        ack = int(op[1] >> 1 == addr7)
        log.append(("A", op[1] >> 1, "WR"[op[1] & 1], ack))
        state = ("rd" if op[1] & 1 else "index") if ack else "none"
      elif state == "index":
        ack = int(op[1] == 0)
        log.append(("W", op[1], ack))
        state = "data" if ack else "none"
      elif state == "data":
        log.append(("W", op[1], 1))
        reg = op[1]
    elif op[0] == "R":
      log.append(("R", reg, op[1]))
  return log


async def scn_i2c_target(rig, mode="standard", stretch=0, ops=I2C_OPS):
  """The chip as I2C target at 0x42: write a register, read it back after a repeated START, a wrong
  address, a wrong register index, a multi-byte write, and a read that the master NACKs. stretch > 0
  makes the target hold SCL low after acknowledging its address."""
  wire = I2cWire(rig)
  log, results = [], []
  await rig.owner(7, 0, 0)
  await rig.owner(8, 0, 1)
  await rig.insel(0, 0, 5)
  await rig.insel(0, 1, 6)
  await rig.engine_cfg(0, 1, SHIFTCFG_SPI_TARGET)
  await rig.load(0, i2c_target_prog(stretch=stretch))
  await rig.start(0)
  proc = Proc(rig, i2c_master(wire, mode, ops, log, results))
  await rig.run_until(lambda: proc.done, 40000 * len(ops))
  want = i2c_expected_log(ops)
  assert log == want, (log, want)
  lows = [b[0] - a[0] for a, b in zip(wire.scl_log.edges, wire.scl_log.edges[1:]) if a[1] == 0]
  stretched = max(lows) >= 32 * (stretch + 1) if stretch else None
  assert stretch == 0 or stretched
  assert wire.sda_while_scl_high == 0, wire.sda_while_scl_high
  assert await rig.err() == 0
  return {"log": log, "stretched": stretched}


# ---- SMBus block read with PEC -----------------------------------------------------------------------
# Source: SMBus Specification 2.0, section 5.2 (Packet Error Code: CRC-8, C(x) = x^8 + x^2 + x + 1, over
# every byte of the message including the address bytes with their R/W bit, initial value 0) and
# section 5.5.5 (Block Read: START, address W, command, repeated START, address R, byte count, data,
# PEC, STOP; the master ACKs each byte but the last and NACKs the PEC).

SMBUS_ADDR = 0x0B
SMBUS_CMD = 0x20
I2C_START, I2C_STOP, I2C_SEND, I2C_RECV = 0, 1, 2, 3
SHIFTCFG_I2C_MASTER = (1 << 5) | (1 << 13)  # OSR and ISR shift left


def smbus_crc8(data):
  crc = 0
  for byte in data:
    crc ^= byte
    for _ in range(8):
      crc = ((crc << 1) ^ 0x07) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
  return crc


def i2c_cmd_prog(lo, hi):
  """Engine 0: an I2C master driven by command words from its TX FIFO (kind in bits 31:30, ACK flag in
  bit 29, byte in bits 28:21). SEND pushes the target's ACK bit (0 = ACK) and RECV pushes the byte, in
  bits 31:24, to engine 1's TX FIFO. lo and hi are the SCL low and high times in ticks. Logical
  pin 0 is SDA and 1 is SCL (pindirs bit 0 and 1 pull low)."""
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
  p.set("x", 7)
  p.label("rbit").set("pindirs", 0b10, delay=lo - 1)
  p.set("pindirs", 0b00, delay=hi - 3)
  p.in_("pins", 1)
  p.jmp("x--", "rbit")
  p.in_("null", 24)
  p.push(other=True)
  p.mov("y", "none", "t")
  p.jmp("!y", "nack")
  p.set("pindirs", 0b11, delay=lo - 1)
  p.set("pindirs", 0b01, delay=hi - 3)
  p.jmp("always", "rend")
  p.label("nack").set("pindirs", 0b10, delay=lo - 1)
  p.set("pindirs", 0b00, delay=hi - 3)
  p.label("rend").set("pindirs", 0b10)
  p.jmp("always", "cmd")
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
  p.push(other=True)
  p.set("pindirs", 0b10)
  p.jmp("always", "cmd")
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


def smb_cmd(p, kind, byte=0, ack=0):
  if kind == I2C_START:
    p.in_("null", 32)
  elif kind == I2C_STOP:
    p.set("x", 1)
    p.in_("x", 2)
    p.in_("null", 30)
  elif kind == I2C_SEND:
    p.set("x", 2)
    p.in_("x", 2)
    p.in_("null", 1)
    p.set("x", byte)
    p.in_("x", 8)
    p.in_("null", 21)
  else:
    p.set("x", 3)
    p.in_("x", 2)
    p.set("x", ack)
    p.in_("x", 1)
    p.in_("null", 29)
  p.push(other=True)


def smb_feed(p, source):
  """Feed one byte to the CRC unit through the lane's LSR (MSB first, 8 bits) and wait for it."""
  p.mov("lsr", "none", source)
  p.wait(1, "lane", isa.LANE_FLAGS["lsr_empty"])


def smb_send(p, byte):
  ok = uniq("ok")
  smb_cmd(p, I2C_SEND, byte)
  p.pull()
  p.mov("x", "none", "osr")
  p.jmp("!x", ok)
  p.jmp("always", "nack")
  p.label(ok).set("x", byte)
  p.in_("x", 8)
  p.in_("null", 24)
  smb_feed(p, "isr")


def smb_recv(p, ack):
  smb_cmd(p, I2C_RECV, ack=ack)
  p.pull()
  smb_feed(p, "osr")


def smbus_prog(addr7=SMBUS_ADDR, command=SMBUS_CMD):
  """Engine 1: the block read sequence. Commands go to engine 0's TX FIFO, results come back through
  its own TX FIFO. Every byte of the message goes through the lane's CRC unit (CRC-8, polynomial
  0x07, MSB first, as a TX lane with an NRZ table), so the CRC register ends at 0 when the received
  PEC is right. Pushes each data byte (bits 31:24), then the status: 1 PEC good, 0 PEC bad, 2 the
  address or command was not acknowledged."""
  p = Prog()
  p.lane("clrcrc")
  p.lane("crcon")
  p.lane("tx")
  smb_cmd(p, I2C_START)
  smb_send(p, addr7 << 1)
  smb_send(p, command)
  smb_cmd(p, I2C_START)
  smb_send(p, (addr7 << 1) | 1)
  smb_recv(p, 1)
  p.out("y", 8)
  p.add("y", -1)
  p.label("data")
  smb_recv(p, 1)
  p.mov("isr", "none", "osr")
  p.push()
  p.jmp("y--", "data")
  smb_recv(p, 0)
  smb_cmd(p, I2C_STOP)
  p.mov("x", "none", "crc")
  p.jmp("!x", "good")
  p.set("x", 0)
  p.jmp("always", "report")
  p.label("good").set("x", 1)
  p.jmp("always", "report")
  p.label("nack")
  smb_cmd(p, I2C_STOP)
  p.set("x", 2)
  p.label("report").mov("isr", "none", "x")
  p.push()
  p.label("end").jmp("always", "end")
  return p.words()


async def scn_smbus_block_read(rig, data=(0x31, 0x32, 0x33, 0x34, 0x35), pec_error=False, target=SMBUS_ADDR):
  """Block read of `data` from a target at `target`. pec_error sends a wrong PEC; a target address
  other than SMBUS_ADDR does not acknowledge."""
  msg = [SMBUS_ADDR << 1, SMBUS_CMD, (SMBUS_ADDR << 1) | 1, len(data)] + list(data)
  pec = smbus_crc8(msg)
  reply = [len(data)] + list(data) + [pec ^ 1 if pec_error else pec]
  slave = I2cSlave(target, reply)
  I2cBus(rig, slave)
  await rig.owner(7, 0, 0)
  await rig.owner(8, 0, 1)
  await rig.insel(0, 0, 5)
  div, lo, hi = 13, 26, 24
  await rig.engine_cfg(0, div, SHIFTCFG_I2C_MASTER)
  await rig.engine_cfg(1, 1, SHIFTCFG_I2C_MASTER)
  code = lct.nrz()
  await lane_setup(rig, 1, code.tx.table, code.outmap, p=1, lsr_t=8, lsb_first=False, crc=(0x07, 8),
                   pin_a=6, pin_b=7)
  await rig.load(0, i2c_cmd_prog(lo, hi))
  await rig.load(1, smbus_prog())
  await rig.start(0)
  await rig.start(1)
  got = []
  n = len(data) + 1 if target == SMBUS_ADDR else 1
  await collect_rx(rig, 1, got, n, 100 * div * (lo + hi) * 12 * 12)
  await rig.run_until(lambda: slave.log[-1] == "P", 100 * div * (lo + hi) * 4)
  got += await rig.rx_drain(1)
  status = got[-1]
  if target != SMBUS_ADDR:
    assert slave.log == ["S", ("A", SMBUS_ADDR, "W", 0), "P"], slave.log
    assert status == 2, got
  else:
    assert slave.log == (["S", ("A", SMBUS_ADDR, "W", 1), ("W", SMBUS_CMD, 1), "S", ("A", SMBUS_ADDR, "R", 1),
                          ("R", len(data), 1)] + [("R", d, 1) for d in data] + [("R", reply[-1], 0), "P"]), slave.log
    assert [w >> 24 for w in got[:-1]] == list(data), got
    assert status == (0 if pec_error else 1), got
  assert await rig.err() == 0
  return {"data": [w >> 24 for w in got[:-1]], "status": status, "log": slave.log}
