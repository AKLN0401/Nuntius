"""Golden model for pe_host_spi, written from spec.md (timing contract, R1-R10).

Cycle-visible: step(inputs) returns the outputs seen in this cycle (the state
registered at the start of the cycle), then consumes the cycle's inputs.
inputs: cs_n, sck, mosi, rdata (None when the bench leaves bus_rdata at X), status.
outputs: miso, we, re, pop, err, addr, wdata. addr is meaningful only with we, re,
or pop, and wdata only with we (spec: held otherwise, not checked).
"""

CMD, ADDR_H, ADDR_L, DUMMY, WDATA, RDATA, STATUS, IGNORE = range(8)


def advance(addr):
  if (addr >> 12) == 0x7:
    return (addr & 0xFFFC) | ((addr + 1) & 3)
  return (addr + 1) & 0xFFFF


class Model:
  def __init__(self):
    self.reset()

  def reset(self):
    self.armed = False
    self.in_txn = False
    self.sck_prev = 0
    self.phase = CMD
    self.cmd = 0
    self.bit_count = 0
    self.shift = 0
    self.addr_hi = 0
    self.addr = 0
    self.asm = 0
    self.rlatch = 0
    self.status_reg = 0
    self.load_pending = False
    self.status_pending = False
    self.miso = 0
    self.we = 0
    self.re = 0
    self.pop = 0
    self.err = 0
    self.o_addr = 0
    self.o_wdata = 0

  def outputs(self):
    return {"miso": self.miso, "we": self.we, "re": self.re, "pop": self.pop,
            "err": self.err, "addr": self.o_addr, "wdata": self.o_wdata}

  def step(self, i):
    out = self.outputs()
    if self.load_pending:
      assert i["rdata"] is not None, "bus_rdata not driven in the cycle after bus_re"
      self.rlatch = i["rdata"]
      self.load_pending = False
    if out["re"]:
      self.load_pending = True
    if self.status_pending:
      self.status_reg = i["status"]
      self.status_pending = False
    self.we = self.re = self.pop = self.err = 0
    sck = i["sck"]
    if i["cs_n"]:
      self.armed = True
      self.in_txn = False
      self.bit_count = 0
      self.phase = CMD
      self.miso = 0
    elif self.armed:
      if not self.in_txn:
        self.in_txn = True
        self.asm = 0
        self.rlatch = 0
      if sck and not self.sck_prev:
        self._rise(i["mosi"])
      elif not sck and self.sck_prev:
        self._fall()
    self.sck_prev = sck
    return out

  def _out_byte(self):
    if self.phase == RDATA:
      return (self.rlatch >> (8 * (self.addr & 3))) & 0xFF
    if self.phase == STATUS:
      return self.status_reg
    return 0

  def _fall(self):
    self.miso = (self._out_byte() >> (7 - self.bit_count)) & 1

  def _rise(self, mosi):
    self.shift = ((self.shift << 1) | mosi) & 0xFF
    self.bit_count += 1
    if self.bit_count == 8:
      self.bit_count = 0
      self._complete(self.shift)

  def _prefetch_if_offset0(self):
    if (self.addr & 3) == 0:
      self.re = 1
      self.o_addr = self.addr

  def _complete(self, v):
    ph = self.phase
    if ph == CMD:
      self.cmd = v
      if v in (0x02, 0x03):
        self.phase = ADDR_H
      elif v == 0x05:
        self.phase = STATUS
        self.status_pending = True
      else:
        self.phase = IGNORE
        self.err = 1
    elif ph == ADDR_H:
      self.addr_hi = v
      self.phase = ADDR_L
    elif ph == ADDR_L:
      self.addr = (self.addr_hi << 8) | v
      self.phase = WDATA if self.cmd == 0x02 else DUMMY
    elif ph == WDATA:
      k = self.addr & 3
      self.asm |= v << (8 * k)
      if k == 3:
        self.we = 1
        self.o_addr = self.addr & 0xFFFC
        self.o_wdata = self.asm
        self.asm = 0
      self.addr = advance(self.addr)
    elif ph == DUMMY:
      self.phase = RDATA
      self._prefetch_if_offset0()
    elif ph == RDATA:
      if (self.addr & 3) == 0:
        self.pop = 1
        self.o_addr = self.addr & 0xFFFC
      self.addr = advance(self.addr)
      self._prefetch_if_offset0()
    elif ph == STATUS:
      self.status_pending = True
