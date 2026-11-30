"""Nuntius cycle-accurate chip model (instruction-set simulator), written from spec.md draft 3.

One call to Chip.step() is one clock cycle. Within a cycle every unit reads start-of-cycle
values: the chip takes a snapshot of pads, IRQ flags, FIFO levels, and lane state first, then
evaluates engines, then lanes, then commits FIFOs, IRQ flags, pad flops, and synchronizers.
Requirement numbers (R1...) refer to spec.md.

The host is modelled at register level: host_write / host_read act at a cycle boundary, as the
SPI target does once a word has committed (Timing contract). host_read of an RX FIFO port is
host_peek (the SPI prefetch) followed by host_pop (the clocked offset-0 byte), chip R4a. SPI bit timing belongs to the RTL
bench, not to this model.
"""

from isa import decode, field

MASK32 = 0xFFFFFFFF
NUM_PADS_OUT = 15  # uo_out[0..6] are pads 0-6, uio[0..7] are pads 7-14 (R26)

ERR_BITS = {
  "imem_wr_run": 0, "lct_wr_run": 1, "cfg_err": 2, "illegal_instr": 3, "bad_div": 4,
  "lane_cfg": 5, "rx_overflow": 6, "tx_overflow": 7, "rx_underflow": 8, "spi_err": 9,
  "fifo_own": 10,
}


def bit_reverse32(v):
  r = 0
  for i in range(32):
    r = (r << 1) | ((v >> i) & 1)
  return r


def sext16(v):
  v &= 0xFFFF
  return v - 0x10000 if v & 0x8000 else v


class Fifo:
  """Word FIFO with start-of-cycle push and pop decisions (R16, R19)."""

  def __init__(self, depth):
    self.depth = depth
    self.words = []
    self.host_pending = []
    self.begin()

  def begin(self):
    self.start_level = len(self.words)
    self.pops = 0
    self.pushes = []
    self.engine_pushed = False

  def can_pop(self):
    return self.start_level - self.pops > 0

  def pop(self):
    w = self.words[self.pops]
    self.pops += 1
    return w

  def can_push(self):
    return self.start_level + len(self.pushes) < self.depth

  def push(self, w):
    self.pushes.append(w & MASK32)

  def commit(self, chip):
    del self.words[:self.pops]
    self.words.extend(self.pushes)
    if self.host_pending and not self.engine_pushed:
      w = self.host_pending.pop(0)
      if self.start_level + len(self.pushes) < self.depth:
        self.words.append(w)
      else:
        chip.set_err("tx_overflow")

  def level(self):
    return len(self.words)


class Lane:
  def __init__(self, lct_states):
    self.lct_states = lct_states
    self.table = [0] * 128
    self.timer_reg = 0x00000001
    self.sync_reg = 1 << 4
    self.lctcfg = 0
    self.outmap = 0
    self.crcpoly = 0
    self.crcw_reg = 1
    self.lsrcfg = 0
    self.mode = "off"
    self.phase = 0
    self.state = 0
    self.counter = 0
    self.event = 0
    self.underrun = 0
    self.out_sym = 0
    self.lsr = 0
    self.lsr_cnt = 32
    self.crc = 0
    self.crc_feed = 0
    self.pin_a_prev = 0
    self.resync_done = False
    self.first_edge = False

  # Decoded configuration (R6). Illegal values were flagged at write time; these apply the substitutes.
  def P(self):
    return field(self.timer_reg, 15, 0) or 1

  def S(self):
    s = field(self.timer_reg, 31, 16)
    return s if s < self.P() else 0

  def sync_mode(self):
    m = field(self.sync_reg, 1, 0)
    return 0 if m == 3 else m

  def sync_edge(self):
    e = field(self.sync_reg, 3, 2)
    return 0 if e == 3 else e

  def sjw(self):
    return field(self.sync_reg, 11, 4) or 1

  def pin_a(self):
    return field(self.lctcfg, 2, 0)

  def pin_b(self):
    return field(self.lctcfg, 6, 4)

  def K(self):
    return field(self.lctcfg, 23, 16)

  def width(self):
    return min(field(self.crcw_reg, 5, 0) or 1, 32)

  def lsr_thresh(self):
    return field(self.lsrcfg, 4, 0) or 32

  def lsr_dir(self):
    return field(self.lsrcfg, 5, 5)

  def attach(self):
    return field(self.lsrcfg, 6, 6)

  def state_mask(self):
    return self.lct_states - 1

  def lsr_empty(self):
    if self.mode == "rx":
      return self.lsr_cnt == 0
    return self.lsr_cnt >= self.lsr_thresh()

  def cnt_hit(self):
    return int(self.counter == self.K())

  def flags(self):
    return self.event | (int(self.lsr_empty()) << 1) | (self.cnt_hit() << 2) | (self.underrun << 3)

  def outmap_entry(self, sym):
    e = (self.outmap >> (3 * sym)) & 7
    return e & 1, (e >> 1) & 1, (e >> 2) & 1  # A, B, oe

  def crc_bit(self, crc, b):
    w = self.width()
    mask = (1 << w) - 1
    fb = b ^ ((crc >> (w - 1)) & 1)
    crc = (crc << 1) & mask
    if fb:
      crc ^= self.crcpoly & mask
    return crc

  def sel(self, src, pin_b):
    if src == 0:
      return 0
    if src == 1:
      return pin_b
    if src == 2:
      return self.cnt_hit()
    return int(self.lsr_empty())

  def cycle(self, chip, pin_a, pin_b, txfifo, rxfifo, ops):
    """One clock cycle. pin_a and pin_b are synchronized logical inputs; ops are engine writes this cycle."""
    state = self.state
    counter = self.counter
    out_sym = self.out_sym
    lsr = self.lsr
    lsr_cnt = self.lsr_cnt
    crc = self.crc
    event_set = 0
    underrun_set = 0

    if self.mode != "off":
      P = self.P()
      ph = self.phase
      step = (self.mode == "tx" and ph == P - 1) or (self.mode == "rx" and ph == self.S())

      if step:
        sel1 = self.sel(field(self.lctcfg, 9, 8), pin_b)
        sel2 = self.sel(field(self.lctcfg, 11, 10), pin_b)
        if self.mode == "tx":
          if self.lsr_empty():
            sel0 = 0
          elif self.lsr_dir() == 0:
            sel0 = lsr & 1
          else:
            sel0 = (lsr >> 31) & 1
        else:
          sel0 = pin_a
        j = ((state & self.state_mask()) << 3) | (sel2 << 2) | (sel1 << 1) | sel0
        entry = self.table[j]
        nxt = field(entry, 9, 6) & self.state_mask()
        sym = field(entry, 5, 4)
        adv = field(entry, 3, 3)
        cnt_op = field(entry, 2, 1)
        event_set = field(entry, 0, 0)

        if self.mode == "tx":
          if adv and self.lsr_empty():
            underrun_set = 1  # R24: output unchanged, no shift, no CRC
          else:
            out_sym = sym
            if adv:
              if self.crc_feed:
                crc = self.crc_bit(crc, sel0)
              lsr = (lsr >> 1) if self.lsr_dir() == 0 else ((lsr << 1) & MASK32)
              lsr_cnt = min(32, lsr_cnt + 1)
        else:
          if adv:
            b = sym & 1
            if self.crc_feed:
              crc = self.crc_bit(crc, b)
            if self.lsr_dir() == 0:
              lsr = (lsr >> 1) | (b << 31)
            else:
              lsr = ((lsr << 1) | b) & MASK32
            lsr_cnt = min(32, lsr_cnt + 1)

        state = nxt
        if cnt_op == 1:
          counter = min(255, counter + 1)
        elif cnt_op == 2:
          counter = 0
        elif cnt_op == 3:
          counter = 1

      # Bit timer and RX resynchronization (R21, R22).
      next_ph = 0 if ph >= P - 1 else ph + 1
      wrapped = ph == P - 1
      if self.mode == "rx":
        prev = self.pin_a_prev
        edge_sel = self.sync_edge()
        if edge_sel == 0:
          edge = prev == 0 and pin_a == 1
        elif edge_sel == 1:
          edge = prev == 1 and pin_a == 0
        else:
          edge = prev != pin_a
        mode = self.sync_mode()
        if edge and ph != 0 and not self.resync_done and (mode != 0 or self.first_edge):
          if self.first_edge or mode == 1:
            next_ph = 1 % P
          elif ph < P // 2:
            next_ph = (ph - min(ph, self.sjw()) + 1) % P
          else:
            next_ph = (ph + min(P - ph, self.sjw()) + 1) % P
          self.resync_done = True
          self.first_edge = False
          wrapped = False
      if wrapped:
        self.resync_done = False
      self.pin_a_prev = pin_a
      self.phase = next_ph

      # FIFO attach (R25), after the step.
      if self.attach():
        if self.mode == "tx" and lsr_cnt >= self.lsr_thresh() and txfifo.can_pop():
          lsr = txfifo.pop()
          lsr_cnt = 0
        elif self.mode == "rx" and lsr_cnt >= self.lsr_thresh():
          if rxfifo.can_push():
            rxfifo.push(lsr)
          else:
            chip.set_err("rx_overflow")
          lsr = 0
          lsr_cnt = 0

    # Engine writes this cycle (R23 priorities): LANE ops override the step, MOV writes are final.
    event = self.event
    underrun = self.underrun
    new_mode = self.mode
    for op in ops:
      kind = op[0]
      if kind == "disable":
        new_mode = "off"
      elif kind in ("tx", "rx"):
        new_mode = kind
      elif kind == "state":
        state = op[1] & self.state_mask()
      elif kind == "clrcnt":
        counter = 0
      elif kind == "clrevent":
        event = 0
      elif kind == "crcon":
        self.crc_feed = 1
      elif kind == "crcoff":
        self.crc_feed = 0
      elif kind == "clrcrc":
        crc = 0
      elif kind == "clrunder":
        underrun = 0
    if new_mode != "off" and any(op[0] in ("tx", "rx") for op in ops):
      self.phase = 0
      self.pin_a_prev = pin_a
      self.resync_done = False
      if new_mode == "rx":
        lsr_cnt = 0
        self.first_edge = True
    for op in ops:
      if op[0] == "mov_lsr":
        lsr = op[1] & MASK32
        lsr_cnt = 0
      elif op[0] == "mov_crc":
        crc = op[1] & ((1 << self.width()) - 1)
      elif op[0] == "mov_state":
        state = op[1] & self.state_mask()

    self.state = state
    self.counter = counter
    self.out_sym = out_sym
    self.lsr = lsr
    self.lsr_cnt = lsr_cnt
    self.crc = crc
    self.event = event | event_set
    self.underrun = underrun | underrun_set
    self.mode = new_mode


class Engine:
  def __init__(self, idx, jump_penalty):
    self.idx = idx
    self.jump_penalty = jump_penalty
    self.imem = [0] * 256
    self.div_reg = 1
    self.shiftcfg = 0
    self.running = False
    self.stepping = False
    self.halt_pending = False
    self.div_cnt = 0
    self.pc = 0
    self.x = 0
    self.y = 0
    self.t = 0
    self.to = 0
    self.osr = 0
    self.osr_cnt = 32
    self.isr = 0
    self.isr_cnt = 0
    self.outs = 0
    self.oes = 0
    self.delay_cnt = 0
    self.effects_done = False
    self.last_fetch_access = -10

  def div(self):
    return self.div_reg or 1

  def osr_thresh(self):
    return field(self.shiftcfg, 4, 0) or 32

  def osr_dir(self):
    return field(self.shiftcfg, 5, 5)

  def autopull(self):
    return field(self.shiftcfg, 6, 6)

  def isr_thresh(self):
    return field(self.shiftcfg, 12, 8) or 32

  def isr_dir(self):
    return field(self.shiftcfg, 13, 13)

  def autopush(self):
    return field(self.shiftcfg, 14, 14)

  def cycle(self, ctx):
    if not self.running:
      return
    tick = self.div_cnt == self.div() - 1
    self.div_cnt = 0 if tick else self.div_cnt + 1
    if tick:
      self.tick(ctx)
      if self.stepping:
        self.running = False
        self.stepping = False
        self.delay_cnt = 0

  def tick(self, ctx):
    if self.delay_cnt > 0:
      self.delay_cnt -= 1
      return
    op, delay, side, opd = decode(self.imem[self.pc])
    first = not self.effects_done
    self.effects_done = True
    if first and side & 0b100:
      self.outs = (self.outs & ~0b11) | (side & 0b11)
    result = self.execute(ctx, op, opd, first)
    if result == "stall":
      return
    self.effects_done = False
    if result is None:
      self.pc = (self.pc + 1) & 0xFF
      self.delay_cnt = delay
    else:
      self.pc = result & 0xFF
      self.delay_cnt = delay + self.jump_penalty

  def execute(self, ctx, op, opd, first):
    """Returns 'stall', None (fall through), or a jump target."""
    chip = ctx.chip
    if op == 0:
      return self.op_jmp(ctx, opd)
    if op == 1:
      return self.op_wait(ctx, opd)
    if op == 2:
      return self.op_in(ctx, opd)
    if op == 3:
      return self.op_out(ctx, opd)
    if op == 4:
      return self.op_push(ctx, opd)
    if op == 5:
      return self.op_pull(ctx, opd)
    if op == 6:
      return self.op_mov(ctx, opd)
    if op == 7:
      return self.op_set(ctx, opd)
    if op == 8:
      d = sext16(field(opd, 15, 0))
      if field(opd, 18, 18) == 0:
        self.x = (self.x + d) & MASK32
      else:
        self.y = (self.y + d) & MASK32
      return None
    if op == 9:
      code = field(opd, 18, 15)
      names = ["disable", "tx", "rx", "state", "clrcnt", "clrevent", "crcon", "crcoff", "clrcrc", "clrunder"]
      if code >= len(names):
        chip.set_err("illegal_instr")
        return None
      ctx.lane_ops.append((names[code], field(opd, 3, 0)))
      return None
    if op == 10:
      return self.op_irq(ctx, opd, first)
    chip.set_err("illegal_instr")
    return None

  def op_jmp(self, ctx, opd):
    cond = field(opd, 11, 8)
    addr = field(opd, 7, 0)
    if cond == 0:
      taken = True
    elif cond == 1:
      taken = self.x == 0
    elif cond == 2:
      taken = self.x != 0
      self.x = (self.x - 1) & MASK32
    elif cond == 3:
      taken = self.y == 0
    elif cond == 4:
      taken = self.y != 0
      self.y = (self.y - 1) & MASK32
    elif cond == 5:
      taken = self.x != self.y
    elif cond == 6:
      taken = (ctx.inputs >> field(opd, 14, 12)) & 1 == 1
    elif cond == 7:
      taken = self.osr_cnt < self.osr_thresh()
    elif cond == 8:
      taken = self.to == 1
    elif cond == 9:
      taken = ctx.lane_flags & 1 == 1
    else:
      ctx.chip.set_err("illegal_instr")
      return None
    return addr if taken else None

  def op_wait(self, ctx, opd):
    pol = field(opd, 18, 18)
    src = field(opd, 17, 16)
    idx = field(opd, 15, 13)
    tmo = field(opd, 12, 12)
    if src == 0:
      val = (ctx.inputs >> idx) & 1
    elif src == 1:
      val = ctx.irq[idx]
    elif src == 2 and idx < 4:
      val = (ctx.lane_flags >> idx) & 1
    else:
      ctx.chip.set_err("illegal_instr")
      return None
    if val == pol:
      self.to = 0
      return None
    if tmo:
      if self.t == 0:
        self.to = 1
        return None
      self.t -= 1
    return "stall"

  def shift_in(self, data, n):
    data &= MASK32 if n == 32 else (1 << n) - 1
    if n == 32:
      isr = data
    elif self.isr_dir() == 0:
      isr = (self.isr >> n) | (data << (32 - n))
    else:
      isr = ((self.isr << n) | data) & MASK32
    return isr, min(32, self.isr_cnt + n)

  def op_in(self, ctx, opd):
    src = field(opd, 18, 16)
    n = field(opd, 4, 0) or 32
    if src == 0:
      data = ctx.inputs
    elif src == 1:
      data = self.x
    elif src == 2:
      data = self.y
    elif src == 3:
      data = 0
    elif src == 4:
      data = ctx.timestamp
    else:
      ctx.chip.set_err("illegal_instr")
      return None
    isr, cnt = self.shift_in(data, n)
    if self.autopush() and cnt >= self.isr_thresh():
      if ctx.own_rx_owned:
        ctx.chip.set_err("fifo_own")
      elif ctx.own_rx.can_push():
        ctx.own_rx.push(isr)
      else:
        return "stall"
      isr, cnt = 0, 0
    self.isr, self.isr_cnt = isr, cnt
    return None

  def try_autopull(self, ctx):
    """Returns False when the OUT must stall."""
    if not (self.autopull() and self.osr_cnt >= self.osr_thresh()):
      return True
    if ctx.own_tx_owned:
      ctx.chip.set_err("fifo_own")
      return True
    if ctx.own_tx.can_pop():
      self.osr = ctx.own_tx.pop()
      self.osr_cnt = 0
      return True
    return False

  def op_out(self, ctx, opd):
    dst = field(opd, 18, 16)
    n = field(opd, 4, 0) or 32
    if dst > 5:
      ctx.chip.set_err("illegal_instr")
      return None
    if self.autopull() and self.osr_cnt >= self.osr_thresh() and not ctx.own_tx_owned and not ctx.own_tx.can_pop():
      return "stall"
    loaded = self.autopull() and self.osr_cnt >= self.osr_thresh() and not ctx.own_tx_owned
    self.try_autopull(ctx)
    if n == 32:
      data = self.osr
      self.osr = 0
    elif self.osr_dir() == 0:
      data = self.osr & ((1 << n) - 1)
      self.osr = self.osr >> n
    else:
      data = self.osr >> (32 - n)
      self.osr = (self.osr << n) & MASK32
    self.osr_cnt = min(32, self.osr_cnt + n)
    if self.autopull() and self.osr_cnt >= self.osr_thresh() and not loaded:
      self.try_autopull(ctx)  # R16: at most one FIFO pop per tick
    if dst == 0:
      self.outs = data & 0xFF
    elif dst == 1:
      self.oes = data & 0xFF
    elif dst == 2:
      self.x = data
    elif dst == 3:
      self.y = data
    elif dst == 5:
      return data & 0xFF
    return None

  def op_push(self, ctx, opd):
    iffull = field(opd, 18, 18)
    block = field(opd, 17, 17)
    other = field(opd, 16, 16)
    if iffull and self.isr_cnt < self.isr_thresh():
      return None
    if other:
      fifo = ctx.other_tx
    else:
      if ctx.own_rx_owned:
        ctx.chip.set_err("fifo_own")
        return None
      fifo = ctx.own_rx
    if fifo.can_push():
      fifo.push(self.isr)
      if other:
        fifo.engine_pushed = True
    elif block:
      return "stall"
    else:
      ctx.chip.set_err("tx_overflow" if other else "rx_overflow")
    self.isr, self.isr_cnt = 0, 0
    return None

  def op_pull(self, ctx, opd):
    ifempty = field(opd, 18, 18)
    block = field(opd, 17, 17)
    if ifempty and self.osr_cnt < self.osr_thresh():
      return None
    if ctx.own_tx_owned:
      ctx.chip.set_err("fifo_own")
      return None
    if ctx.own_tx.can_pop():
      self.osr = ctx.own_tx.pop()
    elif block:
      return "stall"
    else:
      self.osr = self.x
    self.osr_cnt = 0
    return None

  def op_mov(self, ctx, opd):
    dst = field(opd, 18, 15)
    mop = field(opd, 14, 13)
    src = field(opd, 12, 9)
    if mop == 3 or dst in (8, 9) or dst > 11 or src > 11:
      ctx.chip.set_err("illegal_instr")
      return None
    lane = ctx.lane
    srcs = {
      0: self.x, 1: self.y, 2: self.isr, 3: self.osr, 4: ctx.inputs, 5: self.oes,
      6: self.t, 7: lane.crc, 8: ctx.timestamp, 9: ctx.levels, 10: lane.state, 11: lane.lsr,
    }
    v = srcs[src]
    if mop == 1:
      v = ~v & MASK32
    elif mop == 2:
      v = bit_reverse32(v)
    if dst == 0:
      self.x = v
    elif dst == 1:
      self.y = v
    elif dst == 2:
      self.isr, self.isr_cnt = v, 0
    elif dst == 3:
      self.osr, self.osr_cnt = v, 0
    elif dst == 4:
      self.outs = v & 0xFF
    elif dst == 5:
      self.oes = v & 0xFF
    elif dst == 6:
      self.t = v & 0xFFFF
    elif dst == 7:
      ctx.lane_ops.append(("mov_crc", v))
    elif dst == 10:
      ctx.lane_ops.append(("mov_state", v))
    elif dst == 11:
      ctx.lane_ops.append(("mov_lsr", v))
    return None

  def op_set(self, ctx, opd):
    dst = field(opd, 18, 16)
    imm = field(opd, 15, 0)
    if dst == 0:
      self.outs = imm & 0xFF
    elif dst == 1:
      self.oes = imm & 0xFF
    elif dst == 2:
      self.x = imm
    elif dst == 3:
      self.y = imm
    elif dst == 4:
      self.t = imm
    else:
      ctx.chip.set_err("illegal_instr")
    return None

  def op_irq(self, ctx, opd, first):
    iop = field(opd, 18, 17)
    idx = field(opd, 2, 0)
    if iop == 0:
      ctx.irq_set.add(idx)
      return None
    if iop == 1:
      ctx.irq_clr.add(idx)
      return None
    if iop == 2:
      # Set on the first tick, then stall until a later tick reads the flag clear.
      if first:
        ctx.irq_set.add(idx)
        return "stall"
      return None if ctx.irq[idx] == 0 else "stall"
    ctx.chip.set_err("illegal_instr")
    return None


class Ctx:
  """Start-of-cycle view handed to one engine for one clock cycle."""
  pass


class Chip:
  def __init__(self, lct_states=16, fifo_depth=4, jump_penalty=0):
    self.engines = [Engine(0, jump_penalty), Engine(1, jump_penalty)]
    self.lanes = [Lane(lct_states), Lane(lct_states)]
    self.txf = [Fifo(fifo_depth), Fifo(fifo_depth)]
    self.rxf = [Fifo(fifo_depth), Fifo(fifo_depth)]
    self.owner = [0] * NUM_PADS_OUT
    self.insel = [[0] * 8 for _ in range(2)]
    self.irq = [0] * 8
    self.err = 0
    self.timestamp = 0
    self.cycle_count = 0
    self.ui_in = 0
    self.uio_in = 0
    self.sync1 = (0, 0)
    self.sync2 = (0, 0)
    self.uo_out = 0
    self.uio_out = 0
    self.uio_oe = 0
    self.host_irq_clr = set()
    self.host_halt = [False, False]
    self.rx_peek_valid = [False, False]
    self.rx_peek_word = [0, 0]

  def set_err(self, name):
    self.err |= 1 << ERR_BITS[name]

  # Pads and crossbar (Timing contract, R26).
  def set_inputs(self, ui_in, uio_in):
    self.ui_in = ui_in & 0xFF
    self.uio_in = uio_in & 0xFF

  def pad_bit(self, sel):
    ui, uio = self.sync2
    if sel <= 4:
      return (ui >> (sel + 3)) & 1
    return (uio >> (sel - 5)) & 1

  def logical_inputs(self, e):
    v = 0
    for l in range(8):
      sel = self.insel[e][l]
      v |= self.pad_bit(sel if sel <= 12 else 0) << l
    return v

  def effective_outputs(self, e):
    eng = self.engines[e]
    outs, oes = eng.outs, eng.oes
    lane = self.lanes[e]
    if lane.mode == "tx":
      a, b, oe = lane.outmap_entry(lane.out_sym)
      for pin, val in ((lane.pin_a(), a), (lane.pin_b(), b)):
        outs = (outs & ~(1 << pin)) | (val << pin)
        oes = (oes & ~(1 << pin)) | (oe << pin)
    return outs, oes

  def crossbar(self):
    eff = [self.effective_outputs(0), self.effective_outputs(1)]
    uo = 0
    uio = 0
    uio_oe = 0
    for p in range(NUM_PADS_OUT):
      o = field(self.owner[p], 1, 0)
      if o not in (1, 2):
        continue
      lp = field(self.owner[p], 4, 2)
      outs, oes = eff[o - 1]
      val = (outs >> lp) & 1
      oe = (oes >> lp) & 1
      if p <= 6:
        uo |= val << p
      else:
        uio |= val << (p - 7)
        uio_oe |= oe << (p - 7)
    return uo, uio, uio_oe

  def levels(self):
    return (self.txf[0].level() | (self.rxf[0].level() << 4)
            | (self.txf[1].level() << 8) | (self.rxf[1].level() << 12))

  # One clock cycle.
  def step(self):
    pad_next = self.crossbar()
    inputs = [self.logical_inputs(0), self.logical_inputs(1)]
    irq_snap = list(self.irq)
    levels = self.levels()
    for f in self.txf + self.rxf:
      f.begin()
    irq_set = set()
    irq_clr = set(self.host_irq_clr)
    self.host_irq_clr = set()
    lane_ops = [[], []]

    for e in range(2):
      eng = self.engines[e]
      lane = self.lanes[e]
      ctx = Ctx()
      ctx.chip = self
      ctx.inputs = inputs[e]
      ctx.irq = irq_snap
      ctx.lane = lane
      ctx.lane_flags = lane.flags()
      ctx.timestamp = self.timestamp
      ctx.levels = levels
      ctx.own_tx = self.txf[e]
      ctx.own_rx = self.rxf[e]
      ctx.other_tx = self.txf[1 - e]
      ctx.own_tx_owned = lane.mode == "tx" and lane.attach() == 1
      ctx.own_rx_owned = lane.mode == "rx" and lane.attach() == 1
      ctx.irq_set = irq_set
      ctx.irq_clr = irq_clr
      ctx.lane_ops = lane_ops[e]
      eng.cycle(ctx)
      if self.host_halt[e]:
        self.host_halt[e] = False
        if eng.running:
          eng.running = False
          eng.stepping = False
          eng.delay_cnt = 0
          lane_ops[e].append(("disable", 0))

    for e in range(2):
      lane = self.lanes[e]
      pa = (inputs[e] >> lane.pin_a()) & 1
      pb = (inputs[e] >> lane.pin_b()) & 1
      lane.cycle(self, pa, pb, self.txf[e], self.rxf[e], lane_ops[e])

    for f in self.txf + self.rxf:
      f.commit(self)
    for i in irq_clr:
      self.irq[i] = 0
    for i in irq_set:
      self.irq[i] = 1

    self.uo_out, self.uio_out, self.uio_oe = pad_next
    self.sync2 = self.sync1
    self.sync1 = (self.ui_in, self.uio_in)
    self.timestamp = (self.timestamp + 1) & MASK32
    self.cycle_count += 1

  def run(self, cycles):
    for _ in range(cycles):
      self.step()

  # Host register access (R3-R9). Writes take effect from the next step().
  def host_write(self, addr, value):
    value &= MASK32
    region = addr >> 12
    if region in (0, 1):
      e = region
      eng = self.engines[e]
      if eng.running:
        self.set_err("imem_wr_run")
        return
      eng.imem[(addr & 0x3FF) >> 2] = value
      eng.last_fetch_access = self.cycle_count
    elif region in (2, 3):
      e = region - 2
      if self.engines[e].running:
        self.set_err("lct_wr_run")
        return
      j = (addr & 0x1FF) >> 2
      if j < self.lanes[e].lct_states * 8:
        self.lanes[e].table[j] = value & 0x3FF
    elif region == 4:
      self.write_engine_reg((addr >> 8) & 0xF, addr & 0xFF, value)
    elif region == 5:
      self.write_lane_reg((addr >> 8) & 0xF, addr & 0xFF, value)
    elif region == 6:
      self.write_crossbar(addr & 0xFFF, value)
    elif region == 7:
      e = (addr >> 4) & 0xFF
      if e < 2 and addr & 0xF == 0:
        if self.txf[e].host_pending:
          self.set_err("tx_overflow")
        else:
          self.txf[e].host_pending.append(value)
    elif region == 8:
      off = addr & 0xFFF
      if off == 0x04:
        self.err &= ~value
      elif off == 0x08:
        for i in range(8):
          if (value >> i) & 1:
            self.host_irq_clr.add(i)

  def write_engine_reg(self, e, off, value):
    if e > 1:
      return
    eng = self.engines[e]
    if off == 0x00:
      bits = value & 7
      if bits == 0:
        return
      if bits not in (1, 2, 4) or (bits == 4 and eng.running):
        self.set_err("cfg_err")
        return
      if bits == 1 and not eng.running:
        if self.cycle_count <= eng.last_fetch_access + 1:
          return
        eng.running = True
        eng.div_cnt = 0
      elif bits == 2 and eng.running:
        self.host_halt[e] = True
      elif bits == 4:
        eng.running = True
        eng.stepping = True
        eng.div_cnt = 0
      return
    if eng.running:
      self.set_err("cfg_err")
      return
    if off == 0x04:
      eng.pc = value & 0xFF
      eng.effects_done = False
      eng.delay_cnt = 0
      eng.last_fetch_access = self.cycle_count
    elif off == 0x08:
      eng.div_reg = value & 0xFFFF
      if eng.div_reg == 0:
        self.set_err("bad_div")
    elif off == 0x0C:
      eng.shiftcfg = value & 0x7F7F

  def write_lane_reg(self, e, off, value):
    if e > 1:
      return
    if self.engines[e].running:
      self.set_err("cfg_err")
      return
    lane = self.lanes[e]
    if off == 0x00:
      lane.timer_reg = value
      p = value & 0xFFFF
      if p == 0 or (value >> 16) >= (p or 1):
        self.set_err("lane_cfg")
    elif off == 0x04:
      lane.sync_reg = value & 0xFFF
      if field(value, 1, 0) == 3 or field(value, 3, 2) == 3 or field(value, 11, 4) == 0:
        self.set_err("lane_cfg")
    elif off == 0x08:
      lane.lctcfg = value & 0xFF0F77
      if field(value, 2, 0) == field(value, 6, 4):
        self.set_err("cfg_err")
    elif off == 0x0C:
      lane.outmap = value & 0xFFF
    elif off == 0x10:
      lane.crcpoly = value
    elif off == 0x14:
      lane.crcw_reg = value & 0x3F
      if lane.crcw_reg == 0 or lane.crcw_reg > 32:
        self.set_err("lane_cfg")
    elif off == 0x18:
      lane.lsrcfg = value & 0x7F

  def write_crossbar(self, off, value):
    if self.engines[0].running or self.engines[1].running:
      self.set_err("cfg_err")
      return
    if off < 0x40:
      p = off >> 2
      if p < NUM_PADS_OUT:
        self.owner[p] = value & 0x1F
        if value & 3 == 3:
          self.set_err("cfg_err")
    elif off < 0x80:
      i = (off - 0x40) >> 2
      e, l = i // 8, i % 8
      self.insel[e][l] = value & 0xF
      if value & 0xF > 12:
        self.set_err("cfg_err")

  def host_peek(self, addr):
    """Side-effect-free read (the SPI prefetch). For an RX FIFO port it latches the head and
    remembers whether a word was there, for the following host_pop."""
    region = addr >> 12
    if region == 7:
      e = (addr >> 4) & 0xFF
      if e < 2 and addr & 0xF == 4:
        f = self.rxf[e]
        self.rx_peek_valid[e] = bool(f.words)
        self.rx_peek_word[e] = f.words[0] if f.words else 0
        return self.rx_peek_word[e]
      return 0
    return self.host_read(addr)

  def host_pop(self, addr):
    """The host clocked the offset-0 byte of a read (chip R4a): pop the RX FIFO word the
    preceding peek saw, or set rx_underflow if the peek saw the FIFO empty."""
    e = (addr >> 4) & 0xFF
    if addr >> 12 != 7 or e > 1 or addr & 0xF != 4:
      return
    if self.rx_peek_valid[e]:
      self.rxf[e].words.pop(0)
      self.rx_peek_valid[e] = False
    else:
      self.set_err("rx_underflow")

  def host_read(self, addr):
    """Atomic register-level read: for an RX FIFO port, a peek followed by a pop."""
    region = addr >> 12
    if region == 7:
      e = (addr >> 4) & 0xFF
      if e < 2 and addr & 0xF == 4:
        self.host_peek(addr)
        self.host_pop(addr)
        return self.rx_peek_word[e]
      return 0
    if region in (0, 1):
      eng = self.engines[region]
      return 0 if eng.running else eng.imem[(addr & 0x3FF) >> 2]
    if region in (2, 3):
      lane = self.lanes[region - 2]
      return 0 if lane.mode != "off" else lane.table[(addr & 0x1FF) >> 2]
    if region == 4:
      return self.read_engine_reg((addr >> 8) & 0xF, addr & 0xFF)
    if region == 5:
      return self.read_lane_reg((addr >> 8) & 0xF, addr & 0xFF)
    if region == 6:
      off = addr & 0xFFF
      if off < 0x40 and (off >> 2) < NUM_PADS_OUT:
        return self.owner[off >> 2]
      if 0x40 <= off < 0x80:
        i = (off - 0x40) >> 2
        return self.insel[i // 8][i % 8]
      return 0
    if region == 8:
      off = addr & 0xFFF
      if off == 0x00:
        return self.status()
      if off == 0x04:
        return self.err
      if off == 0x08:
        return sum(b << i for i, b in enumerate(self.irq))
      if off == 0x0C:
        return self.levels()
      if off == 0x10:
        return self.timestamp
    return 0

  def read_engine_reg(self, e, off):
    if e > 1:
      return 0
    eng = self.engines[e]
    regs = {
      0x00: int(eng.running), 0x04: eng.pc, 0x08: eng.div_reg, 0x0C: eng.shiftcfg,
      0x20: eng.x, 0x24: eng.y, 0x28: eng.t, 0x2C: eng.osr, 0x30: eng.isr,
      0x34: (eng.to << 12) | (eng.osr_cnt << 6) | eng.isr_cnt,
    }
    return regs.get(off, 0)

  def read_lane_reg(self, e, off):
    if e > 1:
      return 0
    l = self.lanes[e]
    regs = {
      0x00: l.timer_reg, 0x04: l.sync_reg, 0x08: l.lctcfg, 0x0C: l.outmap, 0x10: l.crcpoly,
      0x14: l.crcw_reg, 0x18: l.lsrcfg, 0x20: l.state, 0x24: l.counter, 0x28: l.flags(),
      0x2C: l.lsr, 0x30: l.lsr_cnt, 0x34: l.crc, 0x38: l.phase,
    }
    return regs.get(off, 0)

  def status(self):
    s = int(self.engines[0].running) | (int(self.engines[1].running) << 1) | (self.irq[7] << 2)
    s |= int(self.err != 0) << 3
    s |= int(self.rxf[0].level() > 0) << 4
    s |= int(self.txf[0].level() < self.txf[0].depth) << 5
    s |= int(self.rxf[1].level() > 0) << 6
    s |= int(self.txf[1].level() < self.txf[1].depth) << 7
    return s
