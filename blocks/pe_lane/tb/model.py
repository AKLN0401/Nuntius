"""Golden model of pe_lane, written from spec.md (R1-R19, corner cases).

step(inputs) -> outputs is called once per clock. Outputs are the values visible during the
cycle (state-only outputs from start-of-cycle state, combinational outputs from state and
this cycle's inputs); the state update takes effect for the next call. A call with
rst_n = 0 models an asynchronous reset between edges: the state returns to reset and the
outputs are those of the reset state.
"""

M32 = 0xFFFFFFFF

IN_NAMES = ["rst_n", "cfg_we", "cfg_off", "cfg_wdata", "tbl_we", "tbl_idx", "tbl_wdata",
            "op_valid", "op_code", "op_arg", "halt_dis", "mov_we_lsr", "mov_we_crc",
            "mov_we_state", "mov_wdata", "lin", "tx_empty", "tx_head", "rx_full"]
IN_WIDTHS = [1, 1, 8, 32, 1, 7, 10, 1, 4, 4, 1, 1, 1, 1, 32, 8, 1, 32, 1]
OUT_NAMES = ["cfg_rdata", "lane_cfg_set", "cfg_err_set", "tbl_rdata", "flags", "lct_state",
             "lsr", "crc", "tx_owned", "rx_owned", "drv_mask", "drv_val", "drv_oe",
             "tx_pop", "rx_push", "rx_data", "rx_overflow"]
OUT_WIDTHS = [32, 1, 1, 10, 4, 4, 32, 32, 1, 1, 8, 8, 8, 1, 1, 32, 1]

CFG_MASKS = {0x00: M32, 0x04: 0xFFF, 0x08: 0x00FF0F77, 0x0C: 0xFFF, 0x10: M32,
             0x14: 0x3F, 0x18: 0x7F}

MODE_DIS, MODE_TX, MODE_RX = 0, 1, 2


class Model:
  def __init__(self, lct_states=16):
    assert lct_states in (8, 16)
    self.n_states = lct_states
    self.state_mask = lct_states - 1
    self.depth = 8 * lct_states
    self.reset()

  def reset(self):
    self.mode = MODE_DIS
    self.timer = 0x00000001
    self.sync = 0x010
    self.lctcfg = 0
    self.outmap = 0
    self.poly = 0
    self.crcw = 1
    self.lsrcfg = 0
    self.tbl = [0] * self.depth
    self.state = 0
    self.counter = 0
    self.event = 0
    self.underrun = 0
    self.outsym = 0
    self.lsr = 0
    self.count = 32
    self.crc = 0
    self.feed = 0
    self.phase = 0
    self.prev = 0
    self.done = 0
    self.first = 0

  # decoded fields (R1)
  def P(self):
    p = self.timer & 0xFFFF
    return p if p else 1

  def S(self):
    s = self.timer >> 16
    return s if s < self.P() else 0

  def sync_mode(self):
    m = self.sync & 3
    return 0 if m == 3 else m

  def sync_edge(self):
    e = (self.sync >> 2) & 3
    return 0 if e == 3 else e

  def sjw(self):
    s = (self.sync >> 4) & 0xFF
    return s if s else 1

  def pin_a(self):
    return self.lctcfg & 7

  def pin_b(self):
    return (self.lctcfg >> 4) & 7

  def K(self):
    return (self.lctcfg >> 16) & 0xFF

  def W(self):
    w = self.crcw & 0x3F
    if w == 0:
      return 1
    return 32 if w > 32 else w

  def T(self):
    t = self.lsrcfg & 31
    return t if t else 32

  def dir(self):
    return (self.lsrcfg >> 5) & 1

  def attach(self):
    return (self.lsrcfg >> 6) & 1

  def lsr_empty(self):
    if self.mode == MODE_RX:
      return self.count == 0
    return self.count >= self.T()

  def hit(self):
    return self.counter == self.K()

  def flags(self):
    return ((self.underrun << 3) | (int(self.hit()) << 2) |
            (int(self.lsr_empty()) << 1) | self.event)

  # reads (R2)
  def cfg_read(self, off):
    off &= 0xFC
    if off == 0x00:
      return self.timer
    if off == 0x04:
      return self.sync
    if off == 0x08:
      return self.lctcfg
    if off == 0x0C:
      return self.outmap
    if off == 0x10:
      return self.poly
    if off == 0x14:
      return self.crcw
    if off == 0x18:
      return self.lsrcfg
    if off == 0x20:
      return self.state
    if off == 0x24:
      return self.counter
    if off == 0x28:
      return self.flags()
    if off == 0x2C:
      return self.lsr
    if off == 0x30:
      return self.count
    if off == 0x34:
      return self.crc
    if off == 0x38:
      return self.phase
    return 0

  def tbl_read(self, idx):
    if self.mode != MODE_DIS or idx >= self.depth:
      return 0
    return self.tbl[idx]

  def drive(self):
    if self.mode != MODE_TX:
      return 0, 0, 0
    a, b = self.pin_a(), self.pin_b()
    trip = (self.outmap >> (3 * self.outsym)) & 7
    oe, bv, av = (trip >> 2) & 1, (trip >> 1) & 1, trip & 1
    mask = (1 << a) | (1 << b)
    val = av << a
    val = (val & ~(1 << b)) | (bv << b)
    return mask, val, (mask if oe else 0)

  @staticmethod
  def cfg_errors(off, w):
    off &= 0xFC
    lane = 0
    err = 0
    if off == 0x00:
      p = w & 0xFFFF
      lane = int(p == 0 or (w >> 16) >= max(p, 1))
    elif off == 0x04:
      lane = int((w & 3) == 3 or ((w >> 2) & 3) == 3 or ((w >> 4) & 0xFF) == 0)
    elif off == 0x14:
      lane = int((w & 0x3F) == 0 or (w & 0x3F) > 32)
    elif off == 0x08:
      err = int((w & 7) == ((w >> 4) & 7))
    return lane, err

  def feed_bit(self, crc, b, w, poly):
    mask = (1 << w) - 1 if w < 32 else M32
    fb = b ^ ((crc >> (w - 1)) & 1)
    crc = (crc << 1) & mask
    if fb:
      crc ^= poly & mask
    return crc

  def step(self, i):
    if not i["rst_n"]:
      self.reset()
      return self._idle_outputs(i)

    mode = self.mode
    P, S = self.P(), self.S()
    phase = self.phase
    a, b = self.pin_a(), self.pin_b()
    lin = i["lin"]
    pin_a = (lin >> a) & 1
    pin_b = (lin >> b) & 1
    K = self.K()
    T = self.T()
    W = self.W()
    wmask = (1 << W) - 1 if W < 32 else M32
    attach = self.attach()
    ldir = self.dir()
    empty = self.lsr_empty()
    hit = self.hit()

    o = self._idle_outputs(i)

    # (1a) phase, edge, resync
    do_step = (mode == MODE_TX and phase == P - 1) or (mode == MODE_RX and phase == S)
    nphase = phase
    if mode != MODE_DIS:
      nphase = 0 if phase >= P - 1 else phase + 1
    ndone, nfirst, nprev = self.done, self.first, self.prev
    if mode == MODE_RX:
      em = self.sync_edge()
      rising = self.prev == 0 and pin_a == 1
      falling = self.prev == 1 and pin_a == 0
      edge = (rising, falling, self.prev != pin_a, rising)[em]
      smode = self.sync_mode()
      resync = (edge and phase != 0 and not self.done and (smode != 0 or self.first == 1))
      if resync:
        if self.first or smode == 1 or phase >= P:
          nphase = 1 % P
        elif phase < P // 2:
          nphase = (phase - min(phase, self.sjw()) + 1) % P
        else:
          nphase = (phase + min(P - phase, self.sjw()) + 1) % P
        ndone = 1
        nfirst = 0
      elif phase == P - 1:
        ndone = 0
      nprev = pin_a

    # (1b) LCT step
    nstate, ncounter = self.state, self.counter
    nevent, nunder = self.event, self.underrun
    noutsym, nlsr, ncount, ncrc = self.outsym, self.lsr, self.count, self.crc
    step_event = 0
    step_under = 0
    if do_step:
      if mode == MODE_TX:
        if empty:
          sel0 = 0
        else:
          sel0 = (self.lsr >> 31) & 1 if ldir else self.lsr & 1
      else:
        sel0 = pin_a
      src1 = (self.lctcfg >> 8) & 3
      src2 = (self.lctcfg >> 10) & 3
      sel1 = (0, pin_b, int(hit), int(empty))[src1]
      sel2 = (0, pin_b, int(hit), int(empty))[src2]
      j = (self.state << 3) | (sel2 << 2) | (sel1 << 1) | sel0
      e = self.tbl[j]
      ns = (e >> 6) & 0xF
      out_sym = (e >> 4) & 3
      adv = (e >> 3) & 1
      cnt_op = (e >> 1) & 3
      evt = e & 1
      if mode == MODE_TX:
        if adv and empty:
          step_under = 1
        else:
          noutsym = out_sym
          if adv:
            if ldir:
              nlsr = (self.lsr << 1) & M32
            else:
              nlsr = self.lsr >> 1
            ncount = min(32, self.count + 1)
            if self.feed:
              ncrc = self.feed_bit(self.crc, sel0, W, self.poly)
      else:
        if adv:
          bit = out_sym & 1
          if ldir:
            nlsr = ((self.lsr << 1) & M32) | bit
          else:
            nlsr = (self.lsr >> 1) | (bit << 31)
          ncount = min(32, self.count + 1)
          if self.feed:
            ncrc = self.feed_bit(self.crc, bit, W, self.poly)
      nstate = ns & self.state_mask
      if cnt_op == 1:
        ncounter = min(255, self.counter + 1)
      elif cnt_op == 2:
        ncounter = 0
      elif cnt_op == 3:
        ncounter = 1
      step_event = evt

    # (2) FIFO attach
    if attach and mode == MODE_TX:
      if ncount >= T and not i["tx_empty"]:
        o["tx_pop"] = 1
        nlsr = i["tx_head"]
        ncount = 0
    elif attach and mode == MODE_RX:
      if ncount >= T:
        if not i["rx_full"]:
          o["rx_push"] = 1
          o["rx_data"] = nlsr
        else:
          o["rx_overflow"] = 1
        nlsr = 0
        ncount = 0

    # (3) LANE op and halt_dis
    nmode = mode
    nfeed = self.feed
    clear_event = 0
    clear_under = 0
    enable = None
    if i["op_valid"]:
      op = i["op_code"]
      if op == 0:
        nmode = MODE_DIS
      elif op in (1, 2):
        enable = MODE_TX if op == 1 else MODE_RX
      elif op == 3:
        nstate = i["op_arg"] & self.state_mask
      elif op == 4:
        ncounter = 0
      elif op == 5:
        clear_event = 1
      elif op == 6:
        nfeed = 1
      elif op == 7:
        nfeed = 0
      elif op == 8:
        ncrc = 0
      elif op == 9:
        clear_under = 1
    if i["halt_dis"]:
      enable = None
      nmode = MODE_DIS
    if enable is not None:
      nmode = enable
      nphase = 0
      nprev = pin_a
      ndone = 0
      if enable == MODE_RX:
        ncount = 0
        nfirst = 1
    if clear_event:
      nevent = 0
    if clear_under:
      nunder = 0
    if step_event:
      nevent = 1
    if step_under:
      nunder = 1

    # (4) MOV writes
    if i["mov_we_lsr"]:
      nlsr = i["mov_wdata"]
      ncount = 0
    if i["mov_we_crc"]:
      ncrc = i["mov_wdata"] & wmask
    if i["mov_we_state"]:
      nstate = i["mov_wdata"] & self.state_mask

    # host writes, end of cycle; the step above used the old table and registers
    if i["tbl_we"] and i["tbl_idx"] < self.depth:
      self.tbl[i["tbl_idx"]] = i["tbl_wdata"] & 0x3FF
    if i["cfg_we"]:
      off = i["cfg_off"] & 0xFC
      if off in CFG_MASKS:
        v = i["cfg_wdata"] & CFG_MASKS[off]
        if off == 0x00:
          self.timer = v
        elif off == 0x04:
          self.sync = v
        elif off == 0x08:
          self.lctcfg = v
        elif off == 0x0C:
          self.outmap = v
        elif off == 0x10:
          self.poly = v
        elif off == 0x14:
          self.crcw = v
        else:
          self.lsrcfg = v

    self.mode, self.phase, self.prev, self.done, self.first = nmode, nphase, nprev, ndone, nfirst
    self.state, self.counter, self.event, self.underrun = nstate, ncounter, nevent, nunder
    self.outsym, self.lsr, self.count, self.crc, self.feed = noutsym, nlsr, ncount, ncrc, nfeed
    return o

  def _idle_outputs(self, i):
    """Outputs that depend on start-of-cycle state and this cycle's host inputs only."""
    mask, val, oe = self.drive()
    lane, err = (0, 0)
    if i["cfg_we"]:
      lane, err = self.cfg_errors(i["cfg_off"], i["cfg_wdata"])
    return {
        "cfg_rdata": self.cfg_read(i["cfg_off"]),
        "lane_cfg_set": lane,
        "cfg_err_set": err,
        "tbl_rdata": self.tbl_read(i["tbl_idx"]),
        "flags": self.flags(),
        "lct_state": self.state,
        "lsr": self.lsr,
        "crc": self.crc,
        "tx_owned": int(self.mode == MODE_TX and self.attach() == 1),
        "rx_owned": int(self.mode == MODE_RX and self.attach() == 1),
        "drv_mask": mask,
        "drv_val": val,
        "drv_oe": oe,
        "tx_pop": 0,
        "rx_push": 0,
        "rx_data": 0,
        "rx_overflow": 0,
    }
