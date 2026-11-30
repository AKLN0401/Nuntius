"""Pin-level host and pad driver: runs the Top model one cycle at a time and records vector lines.

vectors.txt columns (hex, one line per clock cycle; tb_tt_um_akln0401_nuntius.sv reads the same):
  rst_n rst_ph ui_in env_drv env_val env_low env_lb | uo_out uio_out uio_oe err irq levels | strobes addr wdata
  rst_n   pad rst_n of the cycle: the cycle starts at a rising clock edge and the pad value is in force from rst_ph
  rst_ph  time at which the pad rst_n takes this line's value, in 0.1 ns after the rising edge that starts the cycle
          (1..95, the period is 100); the model numbering of the Timing contract does not depend on it
  ui_in   pad ui_in; [0]=SCK, [1]=CS_n, [2]=MOSI, [7:3] protocol pads
  env_*   uio_in environment masks (model.pad_env): bench drive enable, drive value, pull low, loopback
  uo_out  expected {miso, uo_out[6:0]}; uio_out, uio_oe expected pads
  err irq expected u_regs.err_q (11 bits), u_regs.irq (8 bits)
  levels  expected {rx1, tx1, rx0, tx0} FIFO levels, one hex digit each (tx0 in the low digit)
  strobes {we, re, pop, host_err} of the host block (display only); addr wdata likewise
"""
from model import Top

DEFAULT_PHASE = 40
MAX_PHASE = 95

SPI_WRITE, SPI_READ, SPI_STATUS = 0x02, 0x03, 0x05


class Driver:
  def __init__(self, top, lines=None):
    self.top = top
    self.lines = [] if lines is None else lines
    self.sck = 0
    self.cs = 1
    self.mosi = 0
    self.ui_hi = 0
    self.env = [0, 0, 0, 0]
    self.hooks = []
    self.noise = None
    self.n = 0
    self.res = None

  def tick(self, sck=None, cs=None, mosi=None, rst=1, ph=DEFAULT_PHASE):
    if sck is not None:
      self.sck = sck
    if cs is not None:
      self.cs = cs
    if mosi is not None:
      self.mosi = mosi
    ui = (self.ui_hi & 0xF8) | (self.mosi << 2) | (self.cs << 1) | self.sck
    r = self.top.cycle(rst, ui, tuple(self.env))
    lv = r["levels"]
    strobes = (r["we"] << 3) | (r["re"] << 2) | (r["pop"] << 1) | r["host_err"]
    assert 1 <= ph <= MAX_PHASE
    self.lines.append("%x %02x %02x %02x %02x %02x %02x %02x %02x %02x %03x %02x %04x %x %04x %08x" % (
      rst, ph, ui, self.env[0], self.env[1], self.env[2], self.env[3], r["uo_out"], r["uio_out"],
      r["uio_oe"], r["err"], r["irq"], lv, strobes, r["addr"], r["wdata"]))
    self.n += 1
    self.res = r
    for h in list(self.hooks):
      h(self, r)
    return r

  def idle(self, n):
    """Idle cycles; with `noise` (a random.Random) and CS_n high, MOSI and SCK toggle freely (host must ignore them)."""
    for _ in range(n):
      if self.noise is not None and self.cs == 1:
        self.tick(sck=self.noise.randrange(2), mosi=self.noise.randrange(2))
      else:
        self.tick(sck=0)
    if self.noise is not None and self.cs == 1:
      self.tick(sck=0)

  def reset(self, low=2, quiet=10, in_transaction=False, phases=None):
    """Assert pad rst_n for `low` cycles, then wait out the quiet period. With `in_transaction` the host pins
    keep clocking while reset is asserted and CS_n rises on the last reset cycle (host assumption at release).
    phases = (assert, release) times of the two pad edges in 0.1 ns after the clock edge starting their cycles.
    An assertion lasts at least one clock (spec Timing contract), so with low == 1 the release may not come
    earlier in its cycle than the assertion did in its own."""
    pa, pr = DEFAULT_PHASE, DEFAULT_PHASE
    if phases is not None:
      pa, pr = phases
    assert low > 1 or pr >= pa, "reset shorter than one clock"
    if not in_transaction:
      self.sck, self.cs, self.mosi = 0, 1, 0
    for i in range(low):
      ph = pa if i == 0 else DEFAULT_PHASE
      if in_transaction and i < low - 1:
        self.tick(sck=1 - self.sck, cs=0, mosi=1 - self.mosi, rst=0, ph=ph)
      else:
        self.tick(sck=0, cs=1, mosi=0, rst=0, ph=ph)
    for k in range(quiet):
      self.tick(rst=1, ph=pr if k == 0 else DEFAULT_PHASE)

  # SPI at pin level
  def begin(self, pre=3):
    self.tick(sck=0, cs=0, mosi=0)
    for _ in range(pre - 1):
      self.tick()

  def end(self, post=3, gap=3):
    self.tick(sck=0, mosi=0)
    for _ in range(post - 1):
      self.tick()
    self.tick(cs=1)
    for _ in range(gap - 1):
      self.tick()

  def byte(self, b, lo=4, hi=4, before_last_rise=None):
    """Clock one byte out, MSB first; return the byte sampled on MISO at the SCK rising edges."""
    got = 0
    for i in range(7, -1, -1):
      bit = (b >> i) & 1
      for _ in range(lo):
        self.tick(sck=0, mosi=bit)
      if i == 0 and before_last_rise is not None:
        while not before_last_rise():
          self.tick(sck=0, mosi=bit)
      r = self.tick(sck=1, mosi=bit)
      got = (got << 1) | r["miso"]
      for _ in range(hi - 1):
        self.tick(sck=1, mosi=bit)
    return got

  def _bytes(self, data, lo, hi, hooks):
    out = []
    for k, b in enumerate(data):
      out.append(self.byte(b, lo, hi, hooks.get(k) if hooks else None))
    return out

  def write(self, addr, words, lo=4, hi=4, hooks=None, pre=3, gap=3, post=3):
    """One write transaction of consecutive words. hooks maps a byte index (3 header bytes first)
    to a condition polled before that byte's last SCK rise."""
    data = [SPI_WRITE, (addr >> 8) & 0xFF, addr & 0xFF]
    for w in words:
      data += [(w >> (8 * k)) & 0xFF for k in range(4)]
    self.begin(pre)
    self._bytes(data, lo, hi, hooks)
    self.end(post=post, gap=gap)

  def read(self, addr, n=1, lo=4, hi=4, hooks=None, pre=3, gap=3, post=3):
    """One read transaction of n consecutive words; returns the words as the host samples them."""
    data = [SPI_READ, (addr >> 8) & 0xFF, addr & 0xFF, 0] + [0] * (4 * n)
    self.begin(pre)
    got = self._bytes(data, lo, hi, hooks)
    self.end(post=post, gap=gap)
    body = got[4:]
    return [sum(body[4 * i + k] << (8 * k) for k in range(4)) for i in range(n)]

  def status(self, n=1, lo=4, hi=4, gap=3, pre=3, post=3):
    """Command 0x05 with n status bytes; returns the sampled bytes (the first is the byte after the command)."""
    self.begin(pre)
    got = self._bytes([SPI_STATUS] + [0] * n, lo, hi, None)
    self.end(post=post, gap=gap)
    return got[1:]

  def raw(self, data, lo=4, hi=4, gap=3, pre=3, post=3):
    self.begin(pre)
    got = self._bytes(data, lo, hi, None)
    self.end(post=post, gap=gap)
    return got


def new_driver(lct_states=16, fifo_depth=4, lines=None):
  return Driver(Top(lct_states, fifo_depth), lines)
