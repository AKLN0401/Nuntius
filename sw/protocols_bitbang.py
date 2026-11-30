"""Bit-banged protocols as firmware: PS/2 device, WS2812B LED data, JTAG master, SWD master.

Same structure as protocols.py: firmware, external device models, scenarios. Each scenario is
`async def name(rig)` and returns a dict of observables; the RTL test requires the same dict from
the ISS. Each device model or decoder is written from the cited standard or datasheet, not from the
firmware. Models count rig.t only as differences, so absolute start times stay out of the results.
"""

from protocols import Prog


def bits_lsb(value, n):
  return [(value >> i) & 1 for i in range(n)]


def value_lsb(bits):
  return sum(b << i for i, b in enumerate(bits))


async def feed(rig, words, got):
  """Write words to the TX FIFO of engine 0 as space opens, draining the RX FIFO into got."""
  for w in words:
    while (await rig.levels())["tx0"] >= rig.fifo_depth:
      await rig.cycle(100)
      got += await rig.rx_drain(0)
    await rig.tx_put(0, w)


async def collect(rig, got, n, limit):
  for _ in range(limit // 100):
    if len(got) >= n:
      return
    await rig.cycle(100)
    got += await rig.rx_drain(0)
  assert len(got) >= n, "got %d of %d RX words" % (len(got), n)


# ---- PS/2 device -----------------------------------------------------------------------------
# Source: A. Chapweske, "The PS/2 Mouse/Keyboard Protocol" (computer-engineering.org). Frame: start 0,
# 8 data bits LSB first, odd parity, stop 1. Device clock 10-16.7 kHz: CLK low and high each 30-50 us;
# DATA changes 5-25 us before the CLK falling edge and 5-25 us after the rising edge; the host reads
# DATA on the falling edge. Host to device: host holds CLK low >= 100 us, pulls DATA low, releases CLK;
# the device then clocks, the host changes DATA while CLK is low, the device reads it at the rising
# edge; 8 data, parity, stop (host releases DATA), then the device pulls DATA low for one more clock.

PS2_DIV = 60  # one engine tick is 1 us at 60 MHz
PS2_SHIFTCFG = 8 | (10 << 8)  # OSR threshold 8, right shifts; ISR threshold 10


def ps2_device_prog():
  """Open-drain lines: pindirs bit 0 pulls DATA low, bit 1 pulls CLK low (outputs stay 0). Logical
  input 0 is DATA, 1 is CLK. A byte from the TX FIFO is sent as a device frame; a host request to
  send is received and its frame (data D0 at bit 22 ... stop at bit 31) pushed to the RX FIFO."""
  p = Prog()
  p.set("pins", 0)
  p.set("pindirs", 0)
  p.label("idle").jmp("pin", "chk", pin=1)
  p.jmp("always", "rts")
  p.label("chk").mov("osr", "none", "status")
  p.out("x", 4)
  p.jmp("!x", "idle")
  p.jmp("pin", "tx", pin=0)
  p.jmp("always", "idle")
  # Device to host: 80 ticks per bit; data at tick 0, CLK low at 20, CLK released at 60.
  p.label("tx").pull()
  p.set("x", 0)
  p.mov("x", "invert", "x")  # X nonzero means an even number of ones so far
  p.set("pindirs", 1, delay=19)
  sset(p, "pindirs", 3, delay=39)
  p.set("pindirs", 1, delay=17)
  p.label("dloop").out("y", 1)
  p.jmp("!y", "d0")
  p.set("pindirs", 0, delay=19)
  sset(p, "pindirs", 2, delay=39)
  p.set("pindirs", 0, delay=15)
  p.mov("x", "invert", "x")
  p.jmp("!osre", "dloop")
  p.jmp("always", "pdisp")
  p.label("d0").set("pindirs", 1, delay=19)
  sset(p, "pindirs", 3, delay=39)
  p.set("pindirs", 1, delay=16)
  p.jmp("!osre", "dloop")
  p.set("t", 0)  # pads the zero-bit exit to the tick of the one-bit exit
  p.label("pdisp").jmp("!x", "par0")
  p.set("pindirs", 0, delay=19)  # parity bit 1
  sset(p, "pindirs", 2, delay=39)
  p.set("pindirs", 0, delay=19)
  p.label("stop").set("pindirs", 0, delay=19)
  sset(p, "pindirs", 2, delay=39)
  p.set("pindirs", 0)
  for _ in range(4):
    p.set("t", 0, delay=31)
  p.jmp("always", "idle")
  p.label("par0").set("pindirs", 1, delay=19)
  sset(p, "pindirs", 3, delay=39)
  p.set("pindirs", 1, delay=18)
  p.jmp("always", "stop")
  # Host to device: 10 clocks sampling DATA after each rising edge, then the acknowledge clock.
  p.label("rts").wait(1, "pin", 1)
  p.jmp("pin", "idle", pin=0)
  p.set("t", 0, delay=19)
  p.set("x", 8)
  p.label("rclk")
  sset(p, "pindirs", 2, delay=39)
  p.set("pindirs", 0)
  p.in_("pins", 1, delay=31)
  p.set("t", 0, delay=5)
  p.jmp("x--", "rclk")
  sset(p, "pindirs", 2, delay=39)
  p.set("pindirs", 0)
  p.in_("pins", 1, delay=18)
  p.set("pindirs", 1, delay=19)
  sset(p, "pindirs", 3, delay=39)
  p.set("pindirs", 0)
  p.push()
  p.jmp("always", "idle")
  return p.words()


def sset(p, dst, imm, delay=0):
  """SET with a delay beyond the 31-tick field: the excess is a SET t no-op after it."""
  if delay > 31:
    p.set(dst, imm, delay=31)
    p.set("t", 0, delay=delay - 32)
  else:
    p.set(dst, imm, delay=delay)


def us(n):
  return n * 60  # clocks at 60 MHz


class Ps2Host:
  """Host side of the PS/2 bus: DATA on uio[0], CLK on uio[1], wired-AND with pull-ups. Receives
  device frames and checks start, odd parity, stop and the timing windows; sends one byte per send()
  with the request-to-send handshake and checks the acknowledge."""

  def __init__(self, rig):
    self.hdata_low = self.hclk_low = 0
    self.prev_clk = self.prev_data = 1
    self.prev_hclk_low = 0
    self.bits = []
    self.frames = []  # (byte, parity ok, stop ok) of device-to-host frames
    self.sent = []  # (byte, acknowledged) of host-to-device frames
    self.low_w, self.high_w, self.setup, self.hold = [], [], [], []
    self.fall_t = self.rise_t = None
    self.data_t = 0
    self.after_rise = False
    self.chip_high_drives = 0
    self.last_fall = -1
    self.tx = None
    self.sched = []
    rig.drive_uio(0, 1)
    rig.drive_uio(1, 1)
    rig.devices.append(self)

  @property
  def send_done(self):
    return self.tx is None

  def send(self, rig, byte):
    ones = bin(byte).count("1")
    bits = bits_lsb(byte, 8) + [1 - ones % 2]  # odd parity
    self.tx = {"byte": byte, "bits": bits, "t0": rig.t, "phase": "inhibit", "falls": 0, "ack": 0}
    self.hclk_low = 1

  def step(self, rig):
    t = rig.t
    oe, out = rig.uio_oe, rig.uio_out
    self.chip_high_drives += bin(oe & out & 3).count("1")
    tx = self.tx
    if tx and tx["phase"] == "inhibit":
      if t >= tx["t0"] + us(110):
        self.hdata_low = 1
      if t >= tx["t0"] + us(120):
        self.hclk_low = 0
        tx["phase"] = "clock"
    for item in [s for s in self.sched if s[0] <= t]:
      self.hdata_low = item[1]
      self.sched.remove(item)
    data = 0 if (oe & ~out & 1) or self.hdata_low else 1
    clk = 0 if (oe & ~out & 2) or self.hclk_low else 1
    rig.drive_uio(0, data)
    rig.drive_uio(1, clk)
    host_clk = self.hclk_low or self.prev_hclk_low
    fall = self.prev_clk and not clk and not host_clk
    rise = clk and not self.prev_clk and not host_clk
    if data != self.prev_data:
      if self.after_rise and self.tx is None:
        self.hold.append(t - self.rise_t)
      self.after_rise = False
      self.data_t = t
    if fall:
      self.on_fall(t, data)
    if rise:
      self.on_rise(t)
    self.prev_clk, self.prev_data, self.prev_hclk_low = clk, data, self.hclk_low

  def on_fall(self, t, data):
    tx = self.tx
    self.after_rise = False
    if tx is None:
      if len(self.bits) == 11:
        self.bits = []
      if self.rise_t is not None and self.bits:
        self.high_w.append(t - self.rise_t)
      if self.data_t > self.last_fall:
        self.setup.append(t - self.data_t)
      self.last_fall = t
      self.bits.append(data)
      self.fall_t = t
      if len(self.bits) == 11:
        b = self.bits
        byte = value_lsb(b[1:9])
        self.frames.append((byte, (sum(b[1:10]) % 2) == 1, b[0] == 0 and b[10] == 1))
        self.rise_t = None
      return
    tx["falls"] += 1
    k = tx["falls"]
    if k <= 9:
      self.sched.append((t + us(10), 1 - tx["bits"][k - 1]))
    elif k == 10:
      self.sched.append((t + us(10), 0))
    else:
      tx["ack"] = int(data == 0)

  def on_rise(self, t):
    tx = self.tx
    if tx is None:
      if self.fall_t is not None and len(self.bits) <= 11:
        self.low_w.append(t - self.fall_t)
        self.fall_t = None
      self.rise_t = t
      self.after_rise = len(self.bits) < 11
      return
    if tx["falls"] == 11:
      self.sent.append((tx["byte"], tx["ack"]))
      self.tx = None


def ps2_decode_rx(w):
  """A frame word pushed by the device: D0 at bit 22, parity at 30, stop at 31."""
  byte = (w >> 22) & 0xFF
  return byte, ((bin(byte).count("1") + ((w >> 30) & 1)) % 2) == 1, (w >> 31) == 1


async def scn_ps2(rig, dev_bytes=(0xAA, 0x1C, 0xF0), host_bytes=(0xED, 0x02)):
  host = Ps2Host(rig)
  await rig.owner(7, 0, 0)  # uio[0] = DATA <- logical 0
  await rig.owner(8, 0, 1)  # uio[1] = CLK <- logical 1
  await rig.insel(0, 0, 5)
  await rig.insel(0, 1, 6)
  await rig.engine_cfg(0, PS2_DIV, PS2_SHIFTCFG)
  await rig.load(0, ps2_device_prog())
  for b in dev_bytes:
    await rig.tx_put(0, b)
  await rig.start(0)
  await rig.run_until(lambda: len(host.frames) == len(dev_bytes), us(1300) * len(dev_bytes))
  for b in host_bytes:
    await rig.cycle(us(200))
    host.send(rig, b)
    await rig.run_until(lambda: host.send_done, us(1500))
  await rig.cycle(us(300))
  rx = [ps2_decode_rx(w) for w in await rig.rx_drain(0)]
  assert [f[0] for f in host.frames] == list(dev_bytes), host.frames
  assert all(f[1] and f[2] for f in host.frames), host.frames
  assert host.sent == [(b, 1) for b in host_bytes], host.sent
  assert rx == [(b, True, True) for b in host_bytes], rx
  assert host.chip_high_drives == 0
  assert 30 <= min(host.low_w) / 60 and max(host.low_w) / 60 <= 50, (min(host.low_w), max(host.low_w))
  assert 30 <= min(host.high_w) / 60 and max(host.high_w) / 60 <= 50, (min(host.high_w), max(host.high_w))
  assert 5 <= min(host.setup) / 60 and max(host.setup) / 60 <= 25, (min(host.setup), max(host.setup))
  assert 5 <= min(host.hold) / 60 and max(host.hold) / 60 <= 25, (min(host.hold), max(host.hold))
  return {"frames": host.frames, "sent": host.sent, "rx": rx,
          "clk_low": (min(host.low_w), max(host.low_w)), "clk_high": (min(host.high_w), max(host.high_w)),
          "setup": (min(host.setup), max(host.setup)), "hold": (min(host.hold), max(host.hold))}


# ---- WS2812B ---------------------------------------------------------------------------------
# Source: Worldsemi WS2812B datasheet (2013 revision): T0H 0.4 us, T0L 0.85 us, T1H 0.8 us, T1L 0.45 us,
# each +-150 ns; bit period 1.25 us +-600 ns; RES: low > 50 us latches the data; 24 bits per LED in the
# order G, R, B, MSB first. (The later V5 datasheet widens T0H/T1H and raises RES to 280 us; this
# firmware's 24- and 48-clock highs fit both, its 58 us reset gap does not need to.)

WS_T0H, WS_T0L, WS_T1H, WS_T1L, WS_TOL, WS_RES = 400, 850, 800, 450, 150, 50000  # ns
WS_SHIFTCFG = 24 | (1 << 5) | (1 << 6)  # OSR threshold 24, shift left, autopull


def ws2812_prog():
  """800 kHz at 60 MHz: 75 clocks per bit; high 24 clocks for 0, 48 for 1. Engine divider 1. The next
  bit is fetched while the line is low, so an empty FIFO stalls the engine with the line low."""
  p = Prog()
  p.set("pins", 0)
  p.out("y", 1)
  p.label("bit").set("pins", 1)
  p.jmp("!y", "zero")
  sset(p, "t", 0, delay=45)
  p.set("pins", 0, delay=23)
  p.jmp("always", "tail")
  p.label("zero").set("t", 0, delay=21)
  sset(p, "pins", 0, delay=48)
  p.label("tail").out("y", 1)
  p.jmp("always", "bit")
  return p.words()


def ns_close(clocks, ns, tol=WS_TOL):
  return abs(clocks * 50 - 3 * ns) <= 3 * tol  # a clock is 50/3 ns


class Ws2812Decoder:
  """Classifies each high pulse as a 0 or 1 bit and checks the low time that follows against the
  datasheet; a low longer than 50 us ends the frame. LEDs are 24-bit groups as (G, R, B)."""

  def __init__(self, rig, pad):
    self.pad = pad
    self.level, self.run = 0, 0
    self.bits, self.pending = [], None
    self.frames, self.errors = [], []
    self.widths = {"h0": [], "h1": [], "l0": [], "l1": []}
    rig.devices.append(self)

  def step(self, rig):
    v = rig.pad_out(self.pad)
    if v == self.level:
      self.run += 1
      if v == 0 and self.run * 50 == 3 * WS_RES + 50:
        self.latch()
      return
    if self.level == 1:
      self.high(self.run)
    else:
      self.low(self.run)
    self.level, self.run = v, 1

  def high(self, w):
    if ns_close(w, WS_T0H):
      self.pending = 0
    elif ns_close(w, WS_T1H):
      self.pending = 1
    else:
      self.errors.append(("high", w))
      self.pending = None
      return
    self.bits.append(self.pending)
    self.widths["h%d" % self.pending].append(w)

  def low(self, w):
    if self.pending is not None and w * 50 <= 3 * WS_RES:
      if not ns_close(w, WS_T1L if self.pending else WS_T0L):
        self.errors.append(("low", self.pending, w))
      self.widths["l%d" % self.pending].append(w)
    self.pending = None

  def latch(self):
    if self.bits:
      if len(self.bits) % 24:
        self.errors.append(("frame bits", len(self.bits)))
      leds = []
      for i in range(0, len(self.bits) - 23, 24):
        w = self.bits[i:i + 24]
        leds.append(tuple(sum(b << (7 - k) for k, b in enumerate(w[8 * j:8 * j + 8])) for j in range(3)))
      self.frames.append(leds)
    self.bits, self.pending = [], None


async def scn_ws2812(rig, frames=(((0x10, 0x20, 0x30), (0xFF, 0x00, 0x80), (0x00, 0xA5, 0x5A), (0x01, 0x02, 0x03)),
                                  ((0x55, 0xAA, 0x0F), (0x00, 0x00, 0x00), (0xF0, 0x0F, 0x81)))):
  dec = Ws2812Decoder(rig, 0)
  await rig.owner(0, 0, 0)
  await rig.engine_cfg(0, 1, WS_SHIFTCFG)
  await rig.load(0, ws2812_prog())

  def word(led):
    return (led[0] << 24) | (led[1] << 16) | (led[2] << 8)

  # The RTL host needs about 900 clocks per FIFO word and a pop that meets a host write stalls the
  # engine, so no host write is in flight at an LED boundary (every 1,800 clocks).
  first, second = frames
  for led in first:
    await rig.tx_put(0, word(led))
  await rig.start(0)
  await rig.run_until(lambda: len(dec.frames) == 1, 2000 * 24 * 8)
  await rig.cycle(600)
  await rig.tx_put(0, word(second[0]))
  await rig.tx_put(0, word(second[1]))
  await rig.cycle(1000)
  await rig.tx_put(0, word(second[2]))
  await rig.run_until(lambda: len(dec.frames) == 2, 2000 * 24 * 8)
  assert not dec.errors, dec.errors
  assert dec.frames == [list(f) for f in frames], dec.frames
  return {"frames": dec.frames,
          "widths": {k: (min(v), max(v)) for k, v in dec.widths.items()}}


# ---- JTAG master -----------------------------------------------------------------------------
# Source: IEEE 1149.1 (TAP controller state diagram, Capture/Shift/Update behaviour). TMS and TDI are
# sampled on the rising edge of TCK; TDO changes on the falling edge, in Shift-DR and Shift-IR only.
# The IDCODE and BYPASS codes and the IDCODE value follow an ARM Cortex-M JTAG-DP (IR length 4,
# IDCODE 0b1110, BYPASS 0b1111, IDCODE 0x4BA00477); the captured IR value ends in 01 (1149.1).

JTAG_DIV = 5
JTAG_IR_LEN, JTAG_IDCODE_IR, JTAG_BYPASS_IR, JTAG_IDCODE = 4, 0b1110, 0b1111, 0x4BA00477

TAP_NEXT = {  # state: (next if TMS = 0, next if TMS = 1)
  "TLR": ("RTI", "TLR"), "RTI": ("RTI", "SelDR"),
  "SelDR": ("CapDR", "SelIR"), "CapDR": ("ShDR", "Ex1DR"), "ShDR": ("ShDR", "Ex1DR"),
  "Ex1DR": ("PauDR", "UpDR"), "PauDR": ("PauDR", "Ex2DR"), "Ex2DR": ("ShDR", "UpDR"), "UpDR": ("RTI", "SelDR"),
  "SelIR": ("CapIR", "TLR"), "CapIR": ("ShIR", "Ex1IR"), "ShIR": ("ShIR", "Ex1IR"),
  "Ex1IR": ("PauIR", "UpIR"), "PauIR": ("PauIR", "Ex2IR"), "Ex2IR": ("ShIR", "UpIR"), "UpIR": ("RTI", "SelDR"),
}


def jtag_master_prog():
  """Commands from the TX FIFO: a header (bits 4:0 = clocks - 1, bit 5 = push the sampled TDO bits),
  then one word per 16 clocks holding (TMS, TDI) pairs, TMS in the even bit. Logical outputs: 0 TMS,
  1 TDI, 2 TCK; logical input 0 is TDO, sampled while TCK is high. TCK idles low."""
  p = Prog()
  p.set("pins", 0)
  p.label("cmd").pull()
  p.set("y", 0)
  p.mov("isr", "none", "y")
  p.out("x", 5)
  p.out("y", 1)
  p.mov("t", "none", "y")
  p.out("null", 26)
  p.label("clk").pull(ifempty=True)
  p.out("y", 2)
  p.mov("pins", "none", "y", delay=1)
  p.add("y", 4)
  p.mov("pins", "none", "y", delay=1)
  p.in_("pins", 1)
  p.add("y", -4)
  p.mov("pins", "none", "y")
  p.jmp("x--", "clk")
  p.mov("y", "none", "t")
  p.jmp("!y", "cmd")
  p.push()
  p.jmp("always", "cmd")
  return p.words()


def jtag_cmd(tms, tdi=None, capture=False):
  n = len(tms)
  tdi = tdi or [0] * n
  words = [(n - 1) | (int(capture) << 5)]
  for base in range(0, n, 16):
    w = 0
    for k in range(min(16, n - base)):
      w |= (tms[base + k] << (2 * k)) | (tdi[base + k] << (2 * k + 1))
    words.append(w)
  return words


class JtagTap:
  """Test access port with a 4-bit IR (IDCODE, BYPASS) and a 32-bit IDCODE register. TCK, TMS, TDI are
  pads 0, 1, 2; TDO drives ui_in[3]. Powers up in Pause-DR so that only a TAP reset reaches the
  Test-Logic-Reset state."""

  def __init__(self, rig):
    self.state = "PauDR"
    self.ir = JTAG_BYPASS_IR
    self.irs = 0
    self.dr, self.dr_len = 0, 1
    self.in_bits = []
    self.scans = []
    self.prev_tck = 0
    self.rising_edges = 0
    self.resets = 0
    rig.drive_ui(3, 0)
    rig.devices.append(self)

  def step(self, rig):
    tck, tms, tdi = rig.pad_out(0), rig.pad_out(1), rig.pad_out(2)
    if tck and not self.prev_tck:
      self.rising(tms, tdi)
    elif self.prev_tck and not tck:
      tdo = {"ShDR": self.dr & 1, "ShIR": self.irs & 1}.get(self.state, 0)
      rig.drive_ui(3, tdo)
    self.prev_tck = tck

  def rising(self, tms, tdi):
    st = self.state
    self.rising_edges += 1
    if st == "CapDR":
      self.dr, self.dr_len = (JTAG_IDCODE, 32) if self.ir == JTAG_IDCODE_IR else (0, 1)
      self.in_bits = []
    elif st == "ShDR":
      self.dr = (self.dr >> 1) | (tdi << (self.dr_len - 1))
      self.in_bits.append(tdi)
    elif st == "CapIR":
      self.irs = 0b0001
      self.in_bits = []
    elif st == "ShIR":
      self.irs = (self.irs >> 1) | (tdi << (JTAG_IR_LEN - 1))
      self.in_bits.append(tdi)
    elif st == "UpIR":
      self.ir = self.irs
      self.scans.append(("IR", value_lsb(self.in_bits)))
    elif st == "UpDR":
      self.scans.append(("DR", len(self.in_bits), value_lsb(self.in_bits)))
    self.state = TAP_NEXT[st][tms]
    if self.state == "TLR":
      self.ir = JTAG_IDCODE_IR
      self.resets += 1


async def scn_jtag(rig, pattern=0xA5):
  tap = JtagTap(rig)
  await rig.owner(0, 0, 2)  # TCK
  await rig.owner(1, 0, 0)  # TMS
  await rig.owner(2, 0, 1)  # TDI
  await rig.insel(0, 0, 0)  # TDO <- ui_in[3]
  await rig.engine_cfg(0, JTAG_DIV)
  await rig.load(0, jtag_master_prog())
  cmds = [
    jtag_cmd([1, 1, 1, 1, 1, 0] + [1, 1, 0, 0]),  # TAP reset, Run-Test/Idle, Shift-IR
    jtag_cmd([0, 0, 0, 1], bits_lsb(JTAG_IDCODE_IR, 4), capture=True),
    jtag_cmd([1, 0, 1, 0, 0]),  # Update-IR, Run-Test/Idle, Shift-DR
    jtag_cmd([0] * 31 + [1], capture=True),  # read the 32-bit IDCODE
    jtag_cmd([1, 1, 1, 0, 0]),  # Update-DR, Shift-IR
    jtag_cmd([0, 0, 0, 1], bits_lsb(JTAG_BYPASS_IR, 4), capture=True),
    jtag_cmd([1, 1, 0, 0]),  # Update-IR, Shift-DR
    jtag_cmd([0] * 8 + [1], bits_lsb(pattern, 8) + [0], capture=True),  # one-bit bypass delays TDI
    jtag_cmd([1, 0]),  # Update-DR, Run-Test/Idle
  ]
  words = [w for c in cmds for w in c]
  await rig.start(0)
  got = []
  await feed(rig, words, got)
  await collect(rig, got, 4, 400 * 11 * JTAG_DIV)
  await rig.cycle(400)
  ir_cap1, idcode, ir_cap2, bypass = got[0] >> 28, got[1], got[2] >> 28, got[3] >> 23
  assert ir_cap1 == ir_cap2 == 0b0001, (ir_cap1, ir_cap2)
  assert idcode == JTAG_IDCODE, hex(idcode)
  assert bypass == pattern << 1, hex(bypass)
  assert tap.scans == [("DR", 0, 0), ("IR", JTAG_IDCODE_IR), ("DR", 32, 0), ("IR", JTAG_BYPASS_IR), ("DR", 9, pattern)], tap.scans
  assert tap.state == "RTI" and tap.resets == 1 and tap.rising_edges == 75
  return {"ir_cap": [ir_cap1, ir_cap2], "idcode": idcode, "bypass": bypass, "scans": tap.scans,
          "state": tap.state, "tck_edges": tap.rising_edges}


# ---- SWD master ------------------------------------------------------------------------------
# Source: ARM Debug Interface Architecture Specification ADIv5.0-5.2, "Serial Wire Debug" (chapter B4
# and appendix on the SWJ-DP): after a line reset (>= 50 SWCLK cycles with SWDIO high) the JTAG-to-SWD
# sequence 0xE79E is sent LSB first, then another line reset and >= 2 idle (low) cycles. Request: Start 1,
# APnDP, RnW, A[2], A[3], Parity (even over APnDP, RnW, A[2:3]), Stop 0, Park 1. Read: 1 turnaround,
# ACK (LSB first, OK = 0b001), 32 data bits LSB first, even data parity, 1 turnaround. The host
# drives and the target samples on rising SWCLK edges; the target changes SWDIO after a rising edge.
# DPIDR 0x2BA01477 is the Cortex-M3/M4 SW-DP value.

SWD_DIV = 5
SWD_DPIDR = 0x2BA01477


def swd_master_prog():
  """Commands from the TX FIFO: a header (bits 4:0 = clocks - 1, bit 5 = read, bit 6 = push the
  sampled bits after a read), then for a write one word of bits LSB first. Logical outputs: 0 SWDIO,
  1 SWCLK; pindirs bit 0 is the SWDIO output enable; logical input 0 is SWDIO. SWCLK idles low;
  a read samples SWDIO before the rising edge."""
  p = Prog()
  p.set("pins", 0)
  p.set("pindirs", 0)
  p.label("cmd").pull()
  p.out("x", 5)
  p.out("y", 1)
  p.jmp("!y", "wcmd")
  p.out("y", 1)
  p.mov("t", "none", "y")
  p.set("y", 0)
  p.mov("isr", "none", "y")
  p.set("pindirs", 0)
  p.label("rbit").in_("pins", 1, delay=4)
  p.set("pins", 2, delay=4)
  p.set("pins", 0)
  p.jmp("x--", "rbit")
  p.mov("y", "none", "t")
  p.jmp("!y", "cmd")
  p.push()
  p.jmp("always", "cmd")
  p.label("wcmd").out("null", 1)
  p.out("null", 25)
  p.set("pindirs", 1)
  p.label("wbit").pull(ifempty=True)
  p.out("y", 1)
  p.mov("pins", "none", "y", delay=2)
  p.add("y", 2)
  p.mov("pins", "none", "y", delay=2)
  p.add("y", -2)
  p.mov("pins", "none", "y")
  p.jmp("x--", "wbit")
  p.jmp("always", "cmd")
  return p.words()


def swd_write(n, value):
  return [(n - 1), value]


def swd_read(n, push):
  return [(n - 1) | (1 << 5) | (int(push) << 6)]


def swd_request(apndp, rnw, addr):
  a2, a3 = (addr >> 2) & 1, (addr >> 3) & 1
  parity = (apndp + rnw + a2 + a3) % 2
  return value_lsb([1, apndp, rnw, a2, a3, parity, 0, 1])


class SwdTarget:
  """SW-DP with a fixed DPIDR. SWCLK is pad 0, SWDIO is uio[0]. It starts in JTAG mode, switches on
  0xE79E after a line reset, then needs a line reset again; it answers valid DPIDR reads and counts
  requests with bad parity, stop, or park. SWDIO is pulled up when nobody drives it; a master
  output enabled while the target drives counts as contention."""

  def __init__(self, rig, dpidr=SWD_DPIDR):
    self.dpidr = dpidr
    self.phase = "jtag"
    self.prev_clk = 0
    self.ones = 0
    self.reset_seen = False
    self.win = 0
    self.zero_seen = False
    self.pkt = None
    self.outq, self.j = [], 0
    self.drive = None
    self.contention = 0
    self.log = []
    self.bad_requests = 0
    self.reads = 0
    rig.drive_uio(0, 1)
    rig.devices.append(self)

  def step(self, rig):
    clk = rig.pad_out(0)
    host_drives = rig.uio_oe & 1
    if host_drives and self.drive is not None:
      self.contention += 1
    line = (rig.uio_out & 1) if host_drives else (1 if self.drive is None else self.drive)
    rig.drive_uio(0, line)
    if clk and not self.prev_clk:
      self.rising(line)
    self.prev_clk = clk

  def rising(self, bit):
    if self.phase == "resp":
      if self.j < len(self.outq):
        self.drive = self.outq[self.j]
      else:
        self.drive = None
        self.phase = "trn"
      self.j += 1
      return
    if self.phase == "trn":
      self.phase = "idle"
      return
    self.ones = self.ones + 1 if bit else 0
    if self.ones >= 50:
      self.reset_seen = True
    if self.phase == "jtag":
      self.win = (self.win >> 1) | (bit << 15)
      if self.win == 0xE79E and self.reset_seen:
        self.phase, self.ones, self.reset_seen = "swd_reset", 0, False
        self.log.append("select SWD")
    elif self.phase == "swd_reset":
      if self.ones >= 50:
        self.phase, self.zero_seen, self.pkt = "idle", False, None
        self.log.append("line reset")
    else:
      self.idle_bit(bit)

  def idle_bit(self, bit):
    if self.ones >= 50:
      self.pkt, self.zero_seen = None, False
      if self.ones == 50:
        self.log.append("line reset")
      return
    if self.pkt is None:
      if bit == 0:
        self.zero_seen = True
      elif self.zero_seen:
        self.pkt = [1]
      return
    self.pkt.append(bit)
    if len(self.pkt) == 8:
      self.request(self.pkt)
      self.pkt = None

  def request(self, pkt):
    start, apndp, rnw, a2, a3, parity, stop, park = pkt
    if (apndp + rnw + a2 + a3 + parity) % 2 or start != 1 or stop != 0 or park != 1:
      self.bad_requests += 1
      self.log.append(("bad request", value_lsb(pkt)))
      return
    addr = (a3 << 3) | (a2 << 2)
    self.log.append(("request", "AP" if apndp else "DP", "R" if rnw else "W", addr))
    if apndp == 0 and rnw == 1 and addr == 0:
      self.reads += 1
      data = bits_lsb(self.dpidr, 32)
      self.outq = [1, 0, 0] + data + [sum(data) % 2]  # ACK OK, data, even parity
      self.phase, self.j = "resp", 0


async def scn_swd(rig, reads=2):
  tgt = SwdTarget(rig)
  await rig.owner(0, 0, 1)  # SWCLK
  await rig.owner(7, 0, 0)  # SWDIO on uio[0]
  await rig.insel(0, 0, 5)
  await rig.engine_cfg(0, SWD_DIV)
  await rig.load(0, swd_master_prog())
  ones = 0xFFFFFFFF
  assert swd_request(0, 1, 0) == 0xA5  # DPIDR read request byte
  idle_and_request = swd_write(10, swd_request(0, 1, 0) << 2)  # two idle zeros, then the request
  read_dpidr = swd_read(1, 0) + swd_read(3, 1) + swd_read(32, 1) + swd_read(1, 1) + swd_read(1, 0)
  words = (swd_write(32, ones) + swd_write(32, ones) + swd_write(16, 0xE79E)
           + swd_write(32, ones) + swd_write(32, ones))
  for _ in range(reads):
    words += idle_and_request + read_dpidr
  await rig.start(0)
  got = []
  await feed(rig, words, got)
  await collect(rig, got, 3 * reads, 600 * 60 * 300)
  await rig.cycle(400)
  results = [(got[3 * i] >> 29, got[3 * i + 1], got[3 * i + 2] >> 31) for i in range(reads)]
  for ack, data, parity in results:
    assert ack == 0b001 and data == SWD_DPIDR and parity == bin(data).count("1") % 2, results
  assert tgt.contention == 0 and tgt.bad_requests == 0 and tgt.reads == reads
  assert tgt.log == ["select SWD", "line reset"] + [("request", "DP", "R", 0)] * reads, tgt.log
  return {"results": results, "log": tgt.log}
