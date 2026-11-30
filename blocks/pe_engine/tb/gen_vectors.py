#!/usr/bin/env python3
"""Vector generator for pe_engine: directed corners, then seeded random programs.

vectors.txt: two '#' header lines, then one line per clock cycle of whitespace-separated
hex fields: the IN_FIELDS columns then the OUT_FIELDS columns of model.py (order fixed
there and mirrored by tb_pe_engine.sv). rst_n is the first input column.
SEED comes from the environment (default 1). Exits nonzero when a coverage goal has no hits.
"""

import os
import random
import sys

from model import PeEngineModel, IN_FIELDS, OUT_FIELDS
from iss import bit_reverse32, sext16

SEED = int(os.environ.get("SEED", "1"))
RANDOM_CYCLES = int(os.environ.get("RANDOM_CYCLES", "50000"))
M32 = 0xFFFFFFFF
RD_OFFS = [0x00, 0x04, 0x08, 0x0C, 0x20, 0x24, 0x28, 0x2C, 0x30, 0x34]
OFF_POOL = RD_OFFS + [0x10, 0x14, 0x18, 0x1C, 0x38, 0x3C, 0x40, 0x7C, 0x80, 0xFC]
ERR_OUT = ["err_imem_wr_run", "err_cfg", "err_illegal", "err_bad_div", "err_fifo_own",
           "err_rx_overflow", "err_tx_overflow"]


# ---------------------------------------------------------------- coverage goals

def out_bin_names():
  n = [f"lane_op_{k}" for k in range(10)] + ["mov_we_lsr", "mov_we_crc", "mov_we_state"]
  n += [f"irq_set_{k}" for k in range(8)] + [f"irq_clr_{k}" for k in range(8)]
  n += ["tx_pop", "rx_push", "otx_push"] + ERR_OUT
  n += ["halt_dis", "halt_dis_lane_op", "halt_dis_mov_we", "step_done", "run_rise", "run_fall"]
  for k in range(8):
    n += [f"out_val_rise_{k}", f"out_val_fall_{k}", f"out_oe_rise_{k}", f"out_oe_fall_{k}"]
  n += [f"rd_run_{o:02x}" for o in RD_OFFS] + [f"rd_halt_{o:02x}" for o in RD_OFFS[1:]]
  n += ["imem_rd_halt_nonzero", "rst_mid_run", "rst_halted"]
  return n


STALL_KINDS = ["wait", "in", "out", "push", "pushother", "pull", "irq"]


def model_bin_names():
  n = [f"illegal_op_{k}" for k in range(11, 32)]
  n += ["jmp_illegal", "jmp_xdec_zero", "jmp_ydec_zero"]
  n += [f"jmp_c{c}_taken" for c in range(10)] + [f"jmp_c{c}_not" for c in range(1, 10)]
  n += [f"jmp_pin_{k}" for k in range(8)]
  n += ["wait_illegal", "wait_tmo_taken", "wait_tmo_dec", "wait_tie", "wait_to_cleared"]
  n += [f"wait_s{s}_p{p}_{r}" for s in range(3) for p in range(2) for r in ("pass", "stall")]
  n += [f"in_src{k}" for k in range(5)]
  n += ["in_illegal", "in_n32", "in_dir0", "in_dir1", "in_autopush_push", "in_autopush_stall",
        "in_autopush_owned"]
  n += [f"out_dst{k}" for k in range(6)]
  n += ["out_illegal", "out_n32", "out_over", "out_dir0", "out_dir1", "out_autopull_pop",
        "out_autopull_stall", "out_autopull_owned", "out_autopull_double", "out_autopull_after",
        "out_pc_jump"]
  n += ["push_iffull_skip", "push_own_ok", "push_own_owned", "push_own_stall", "push_own_overflow",
        "push_other_ok", "push_other_stall", "push_other_overflow"]
  n += ["pull_ifempty_skip", "pull_ok", "pull_owned", "pull_stall", "pull_nb_x"]
  n += [f"mov_src{k}" for k in range(12)] + [f"mov_dst{k}" for k in (0, 1, 2, 3, 4, 5, 6, 7, 10, 11)]
  n += ["mov_invert", "mov_reverse", "mov_illegal_op3", "mov_illegal_dst", "mov_illegal_src",
        "mov_isr_cnt_clear", "mov_osr_cnt_clear", "mov_t_trunc"]
  n += [f"set_dst{k}" for k in range(5)] + ["set_illegal"]
  n += ["add_x_pos", "add_x_neg", "add_y_pos", "add_y_neg"]
  n += [f"lane_illegal_{k}" for k in range(10, 16)]
  n += ["irq_wait_first", "irq_wait_stall", "irq_wait_release", "irq_illegal", "halt_resume_irq2"]
  n += ["delay_0", "delay_31", "delay_mid", "delay_jump", "delay_tick"]
  n += ["side_applied", "side_override_set", "side_override_out", "side_override_mov"]
  n += [f"stall_enter_{k}" for k in STALL_KINDS] + [f"stall_release_{k}" for k in STALL_KINDS]
  n += ["div_0", "div_1", "div_2", "div_65535", "div_other", "jump_back_to_back"]
  n += ["step_exec", "step_stall", "step_discard_delay", "step_div_gt1"]
  n += ["hs_run", "hs_halt", "hs_step", "hs_pcwr", "hs_divwr", "hs_shiftwr", "hs_imem_we", "hs_imem_re"]
  n += ["halt_in_stall", "halt_in_delay", "halt_same_tick", "halt_idle_cycle", "halt_pending_step",
        "halt_lost_to_step"]
  n += ["ctrl_none", "ctrl_multi_bit", "ctrl_run_halted", "ctrl_run_running", "ctrl_halt_running",
        "ctrl_halt_halted", "ctrl_step_halted", "ctrl_step_running", "ctrl_upper_ignored"]
  n += ["wr_run_pc", "wr_run_div", "wr_run_shift", "wr_run_other", "wr_halt_pc", "wr_halt_div",
        "wr_halt_div0", "wr_halt_shift", "wr_halt_shift_masked", "wr_halt_other", "pcwr_clears_effects"]
  n += ["imem_we_run", "imem_we_halt", "imem_we_at_pc", "imem_re_run", "imem_re_halt"]
  n += ["run_after_pcwr_min", "run_after_imem_we_min", "run_after_imem_re_min", "pcwr_after_halt_min",
        "run_imem_we_at_pc_min"]
  n += ["exec_after_reset_running", "exec_after_reset_stalled", "exec_after_reset_delay",
        "hs_imem_then_exec"]
  n += ["rst_running", "rst_stalled", "rst_in_delay", "rst_halted_state", "rst_halt_pending"]
  return n


GOALS = out_bin_names() + model_bin_names()
COUNTS = {g: 0 for g in GOALS}


def hit(name):
  COUNTS[name] += 1


def out_bins(prev, o, i):
  """Bins computed from outputs alone; the bench recounts the same bins from DUT values."""
  if not i["rst_n"]:
    if prev["running"]:
      hit("rst_mid_run")
    else:
      hit("rst_halted")
  if o["lane_op_valid"]:
    hit(f"lane_op_{o['lane_op_code']}")
  for k in ("lsr", "crc", "state"):
    if o["mov_we_" + k]:
      hit("mov_we_" + k)
  for k in range(8):
    if (o["irq_set"] >> k) & 1:
      hit(f"irq_set_{k}")
    if (o["irq_clr"] >> k) & 1:
      hit(f"irq_clr_{k}")
  for k in ("tx_pop", "rx_push", "otx_push"):
    if o[k]:
      hit(k)
  for k in ERR_OUT:
    if o[k]:
      hit(k)
  if o["halt_dis"]:
    hit("halt_dis")
    if o["lane_op_valid"]:
      hit("halt_dis_lane_op")
    if o["mov_we_lsr"] or o["mov_we_crc"] or o["mov_we_state"]:
      hit("halt_dis_mov_we")
  if o["running"] and not o["running_end"]:
    hit("step_done")
  if o["running"] and not prev["running"]:
    hit("run_rise")
  if not o["running"] and prev["running"]:
    hit("run_fall")
  for k in range(8):
    for nm, key in (("out_val", "out_val"), ("out_oe", "out_oe")):
      a, b = (prev[key] >> k) & 1, (o[key] >> k) & 1
      if not a and b:
        hit(f"{nm}_rise_{k}")
      if a and not b:
        hit(f"{nm}_fall_{k}")
  if i["rst_n"] and (i["reg_off"] & 0xFC) in RD_OFFS and o["reg_rdata"] != 0:
    off = i["reg_off"] & 0xFC
    if o["running"]:
      hit(f"rd_run_{off:02x}")
    elif off != 0:
      hit(f"rd_halt_{off:02x}")
  if o["chk_imem"] and o["imem_rdata"] != 0 and not prev["running"]:
    hit("imem_rd_halt_nonzero")


# ---------------------------------------------------------------- assembler

def E(op, opd=0, d=0, s=None):
  sb = 0 if s is None else 4 | (s & 3)
  return (op << 27) | (d << 22) | (sb << 19) | (opd & 0x7FFFF)


def JMP(c, addr, pin=0, **kw): return E(0, (pin << 12) | (c << 8) | addr, **kw)
def WAIT(pol, src, idx, tmo=0, **kw): return E(1, (pol << 18) | (src << 16) | (idx << 13) | (tmo << 12), **kw)
def IN(src, n, **kw): return E(2, (src << 16) | (n & 31), **kw)
def OUT(dst, n, **kw): return E(3, (dst << 16) | (n & 31), **kw)
def PUSH(iffull, block, other, **kw): return E(4, (iffull << 18) | (block << 17) | (other << 16), **kw)
def PULL(ifempty, block, **kw): return E(5, (ifempty << 18) | (block << 17), **kw)
def MOV(dst, op, src, **kw): return E(6, (dst << 15) | (op << 13) | (src << 9), **kw)
def SET(dst, imm, **kw): return E(7, (dst << 16) | (imm & 0xFFFF), **kw)
def ADD(dst, simm, **kw): return E(8, (dst << 18) | (simm & 0xFFFF), **kw)
def LANE(code, arg, **kw): return E(9, (code << 15) | arg, **kw)
def IRQ(iop, idx, **kw): return E(10, (iop << 17) | idx, **kw)


# ---------------------------------------------------------------- environment

PROFILES = {
  "normal": dict(change=0.15, empty=0.4, rxfull=0.35, otxfull=0.35, own=0),
  "slow": dict(change=0.02, empty=0.4, rxfull=0.35, otxfull=0.35, own=0),
  "fast": dict(change=0.5, empty=0.4, rxfull=0.35, otxfull=0.35, own=0),
  "heavy": dict(change=0.3, empty=0.8, rxfull=0.8, otxfull=0.8, own=0),
  "free": dict(change=0.2, empty=0.0, rxfull=0.0, otxfull=0.0, own=0),
  "txown": dict(change=0.15, empty=0.4, rxfull=0.35, otxfull=0.35, own=1),
  "rxown": dict(change=0.15, empty=0.4, rxfull=0.35, otxfull=0.35, own=2),
}


class Env:
  def __init__(self, rng):
    self.rng = rng
    self.v = dict(lin=0, tx_empty=0, tx_head=0, rx_full=0, otx_full=0, levels=0, lane_flags=0,
                  lane_state=0, lane_lsr=0, lane_crc=0, lane_tx_owned=0, lane_rx_owned=0, irq=0,
                  timestamp=0)
    self.p = PROFILES["normal"]
    self.auto = True

  def profile(self, name):
    self.p = PROFILES[name]
    self.auto = True
    self.v["lane_tx_owned"] = int(self.p["own"] == 1)
    self.v["lane_rx_owned"] = int(self.p["own"] == 2)

  def bits(self, n):
    r = self.rng
    dens = r.choice([0.1, 0.5, 0.9])
    return sum(1 << k for k in range(n) if r.random() < dens)

  def word(self):
    r = self.rng
    c = r.random()
    if c < 0.15:
      return 0
    if c < 0.3:
      return r.getrandbits(8)
    return r.getrandbits(32)

  def evolve(self):
    v, r, p = self.v, self.rng, self.p
    v["timestamp"] = (v["timestamp"] + 1) & M32
    if not self.auto:
      return
    if r.random() < p["change"]:
      v["lin"] = self.bits(8)
    if r.random() < p["change"]:
      v["irq"] = self.bits(8)
    if r.random() < p["change"]:
      v["lane_flags"] = self.bits(4)
    if r.random() < p["change"]:
      v["tx_empty"] = int(r.random() < p["empty"])
      v["rx_full"] = int(r.random() < p["rxfull"])
      v["otx_full"] = int(r.random() < p["otxfull"])
    if r.random() < p["change"]:
      v["tx_head"] = self.word()
      v["levels"] = r.getrandbits(16)
      v["lane_state"] = r.getrandbits(4)
      v["lane_lsr"] = self.word()
      v["lane_crc"] = self.word()


# ---------------------------------------------------------------- random program words

def rand_delay_side(r):
  c = r.random()
  d = 0 if c < 0.7 else (r.randint(1, 3) if c < 0.9 else (31 if c > 0.98 else r.randint(4, 30)))
  s = r.randint(0, 3) if r.random() < 0.25 else None
  return dict(d=d, s=s)


def rand_word(r, nw):
  kw = rand_delay_side(r)
  if r.random() < 0.04:
    return E(r.randint(0, 31), r.getrandbits(19), **kw)
  op = r.choices([0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10], [10, 8, 8, 10, 6, 6, 12, 12, 5, 6, 6])[0]
  nn = r.choice([0, 1, 4, 8, 16, 31, r.randint(0, 31)])
  if op == 0:
    c = r.randint(0, 9) if r.random() < 0.95 else r.randint(10, 15)
    return JMP(c, r.randrange(nw) if r.random() < 0.9 else r.randrange(256), r.randrange(8), **kw)
  if op == 1:
    return WAIT(r.randint(0, 1), r.choice([0, 1, 2, 2]), r.randrange(8) if r.random() < 0.8 else r.randrange(4),
                r.randint(0, 1), **kw)
  if op == 2:
    return IN(r.choice([0, 1, 2, 3, 4, 0, 1]) if r.random() < 0.95 else r.randint(5, 7), nn, **kw)
  if op == 3:
    return OUT(r.choice([0, 1, 2, 3, 4, 0, 1, 2]) if r.random() < 0.95 else r.randint(5, 7), nn, **kw)
  if op == 4:
    return PUSH(r.randint(0, 1), r.randint(0, 1), int(r.random() < 0.3), **kw)
  if op == 5:
    return PULL(r.randint(0, 1), r.randint(0, 1), **kw)
  if op == 6:
    dst = r.choice([0, 1, 2, 3, 4, 5, 6, 7, 10, 11, 0, 1, 3])
    return MOV(dst, r.choice([0, 0, 1, 2]), r.randint(0, 11), **kw)
  if op == 7:
    return SET(r.choice([0, 1, 2, 3, 4]), r.choice([0, 1, 2, 3, 5, 0xFF, r.getrandbits(16)]), **kw)
  if op == 8:
    return ADD(r.randint(0, 1), r.choice([1, -1, 2, -2, r.getrandbits(16)]), **kw)
  if op == 9:
    return LANE(r.randint(0, 9) if r.random() < 0.95 else r.randint(10, 15), r.randrange(16), **kw)
  return IRQ(r.choice([0, 0, 1, 1, 2]) if r.random() < 0.97 else 3, r.randrange(8), **kw)


# ---------------------------------------------------------------- generator

class G:
  def __init__(self, seed):
    self.rng = random.Random(seed)
    self.m = PeEngineModel()
    self.env = Env(self.rng)
    self.rows = []
    self.gap = 99
    self.prev = {n: 0 for n, _ in OUT_FIELDS}
    self.last_kind = None
    self.last_gap = 99
    self.last_we_idx = None
    self.resume_pending = False
    self.last_jump = None
    self.cycle = 0
    self.rst_clean = None
    self.hs_flag = 0

  # --- cycle driver
  def cyc(self, **kw):
    self.env.evolve()
    i = {n: 0 for n, _ in IN_FIELDS}
    i["rst_n"] = 1
    i.update(self.env.v)
    i["reg_off"] = self.rng.choice(RD_OFFS) if self.rng.random() < 0.8 else self.rng.choice(OFF_POOL)
    i.update(kw)
    strobe = i["reg_we"] + i["imem_we"] + i["imem_re"]
    assert strobe <= 1 and not (strobe and not i["rst_n"])
    gap_before = self.gap
    if strobe:
      assert self.gap >= 3, "strobe spacing"
      self.gap = 0
    else:
      self.gap += 1
    if not i["rst_n"]:
      self.gap = 0
    S = self.snap()
    o = self.m.step(i)
    self.track(i, o, S, gap_before)
    out_bins(self.prev, o, i)
    self.prev = o
    self.rows.append((i, o))
    self.cycle += 1
    return o

  def snap(self):
    e = self.m.eng
    return dict(
      running=e.running, stepping=e.stepping, pc=e.pc, x=e.x, y=e.y, t=e.t, to=e.to, isr=e.isr,
      osr=e.osr, isr_cnt=e.isr_cnt, osr_cnt=e.osr_cnt, outs=e.outs, oes=e.oes, delay_cnt=e.delay_cnt,
      effects_done=e.effects_done, div_reg=e.div_reg, osr_thr=e.osr_thresh(), isr_thr=e.isr_thresh(),
      autopull=e.autopull(), autopush=e.autopush(), osr_dir=e.osr_dir(), isr_dir=e.isr_dir(),
      host_halt=self.m.host_halt)

  # --- coverage tracking from the model's view of the cycle
  def track(self, i, o, S, gap_before):
    L = self.m.last
    if L.get("reset"):
      if S["running"]:
        hit("rst_running")
        if S["effects_done"]:
          hit("rst_stalled")
        if S["delay_cnt"] > 0:
          hit("rst_in_delay")
      elif S["pc"] != 0 or S["x"] != 0:
        hit("rst_halted_state")
      if S["host_halt"]:
        hit("rst_halt_pending")
      self.resume_pending = False
      self.last_kind = None
      self.hs_flag = 0
      if S["running"] and S["effects_done"]:
        self.rst_clean = "stalled"
      elif S["running"] and S["delay_cnt"] > 0:
        self.rst_clean = "delay"
      elif S["running"] and S["pc"] != 0:
        self.rst_clean = "running"
      else:
        self.rst_clean = None
      return
    pre = L["pre"]
    tick = pre["tick"]
    stepping_tick = S["stepping"] and tick
    just_hs = False
    eng = self.m.eng
    if tick:
      dv = S["div_reg"]
      hit("div_0" if dv == 0 else "div_1" if dv == 1 else "div_2" if dv == 2 else
          "div_65535" if dv == 65535 else "div_other")
      if not pre["exec"]:
        hit("delay_tick")
    if pre["exec"]:
      if self.rst_clean:
        hit("exec_after_reset_" + self.rst_clean)
        self.rst_clean = None
      if self.hs_flag == 2:
        hit("hs_imem_then_exec")
        self.hs_flag = 0
      self.track_exec(i, o, S, L)
    elif not tick:
      self.last_jump = None
    if o["halt_dis"]:
      if L["post_effects_done"]:
        hit("halt_in_stall")
        self.resume_pending = True
      if S["delay_cnt"] > 0:
        hit("halt_in_delay")
      hit("halt_same_tick" if tick else "halt_idle_cycle")
      if S["stepping"] and not tick:
        hit("halt_pending_step")
    if L["halt_lost"]:
      hit("halt_lost_to_step")
    if stepping_tick:
      if (S["div_reg"] or 1) > 1:
        hit("step_div_gt1")
      for key, nm in (("reg_we", None), ("imem_we", "hs_imem_we"), ("imem_re", "hs_imem_re")):
        if i[key] and nm:
          hit(nm)
          self.hs_flag = 1
          just_hs = True
      if i["reg_we"]:
        off = i["reg_off"] & 0xFC
        if off == 0:
          b = i["reg_wdata"] & 7
          if b == 1:
            hit("hs_run")
          elif b == 2:
            hit("hs_halt")
          elif b == 4:
            hit("hs_step")
        elif off == 4:
          hit("hs_pcwr")
        elif off == 8:
          hit("hs_divwr")
        elif off == 0xC:
          hit("hs_shiftwr")
    if not just_hs and (i["imem_we"] or i["imem_re"] or (i["reg_we"] and (i["reg_off"] & 0xFC) == 4)):
      self.hs_flag = 0
    if i["reg_we"] and (i["reg_off"] & 0xFC) != 0 or i["imem_we"] or i["imem_re"]:
      self.rst_clean = None
    self.track_host(i, o, S, L, gap_before, eng)

  def track_host(self, i, o, S, L, gap_before, eng):
    re = L["running_end"]
    kind = None
    if i["reg_we"]:
      off, v = i["reg_off"] & 0xFC, i["reg_wdata"]
      if off == 0:
        b = v & 7
        if b == 0:
          hit("ctrl_none")
        elif b not in (1, 2, 4):
          hit("ctrl_multi_bit")
        else:
          if b == 1:
            hit("ctrl_run_running" if re else "ctrl_run_halted")
            if not re:
              kind = "run"
              if self.hs_flag == 1:
                self.hs_flag = 2
              self.check_run_min(gap_before, eng)
          elif b == 2:
            hit("ctrl_halt_running" if re else "ctrl_halt_halted")
            if re:
              kind = "halt"
          else:
            hit("ctrl_step_running" if re else "ctrl_step_halted")
            if not re and self.hs_flag == 1:
              self.hs_flag = 2
          if v >> 3:
            hit("ctrl_upper_ignored")
      elif re:
        hit({4: "wr_run_pc", 8: "wr_run_div", 0xC: "wr_run_shift"}.get(off, "wr_run_other"))
      else:
        if off == 4:
          hit("wr_halt_pc")
          kind = "pcwr"
          if S["effects_done"]:
            hit("pcwr_clears_effects")
          if self.last_kind == "halt" and gap_before == 3:
            hit("pcwr_after_halt_min")
        elif off == 8:
          hit("wr_halt_div")
          if v & 0xFFFF == 0:
            hit("wr_halt_div0")
        elif off == 0xC:
          hit("wr_halt_shift")
          if v & ~0x7F7F & M32:
            hit("wr_halt_shift_masked")
        else:
          hit("wr_halt_other")
    if i["imem_we"]:
      if re:
        hit("imem_we_run")
      else:
        hit("imem_we_halt")
        kind = "imem_we"
        self.last_we_idx = i["imem_idx"]
        if i["imem_idx"] == eng.pc:
          hit("imem_we_at_pc")
    if i["imem_re"]:
      kind = "imem_re"
      nz = self.m.imem[i["imem_idx"]] != 0
      if nz:
        hit("imem_re_run" if S["running"] else "imem_re_halt")
    if kind in ("halt", "pcwr", "imem_we", "imem_re", "run") or i["reg_we"] or i["imem_we"] or i["imem_re"]:
      self.last_kind = kind
      self.last_gap = gap_before

  def check_run_min(self, gap_before, eng):
    if gap_before != 3:
      return
    if self.last_kind == "pcwr":
      hit("run_after_pcwr_min")
    elif self.last_kind == "imem_we":
      hit("run_after_imem_we_min")
      if self.last_we_idx == eng.pc:
        hit("run_imem_we_at_pc_min")
    elif self.last_kind == "imem_re":
      hit("run_after_imem_re_min")

  def track_exec(self, i, o, S, L):
    op, delay, side, opd = L["op"], L["delay"], L["side"], L["opd"]
    first = L["first"]
    res = L["result"]
    stalled = res == "stall"
    jumped = res is not None and not stalled
    eng = self.m.eng
    pc = S["pc"]
    tx_ok = not i["tx_empty"]
    rx_ok = not i["rx_full"]
    if self.last_jump is not None and self.last_jump == (self.cycle - 1, pc):
      hit("jump_back_to_back")
    self.last_jump = (self.cycle, res) if jumped and delay == 0 else None
    if op >= 11:
      hit(f"illegal_op_{op}")
    elif op == 0:
      cond, addr = (opd >> 8) & 15, opd & 255
      if cond >= 10:
        hit("jmp_illegal")
      else:
        if jumped and addr != (pc + 1) & 255:
          hit(f"jmp_c{cond}_taken")
          if cond == 6:
            hit(f"jmp_pin_{(opd >> 12) & 7}")
        if res is None:
          hit(f"jmp_c{cond}_not")
        if cond == 2 and S["x"] == 0:
          hit("jmp_xdec_zero")
        if cond == 4 and S["y"] == 0:
          hit("jmp_ydec_zero")
    elif op == 1:
      pol, src, idx, tmo = (opd >> 18) & 1, (opd >> 16) & 3, (opd >> 13) & 7, (opd >> 12) & 1
      if src == 3 or (src == 2 and idx >= 4):
        hit("wait_illegal")
      else:
        val = ((i["lin"] if src == 0 else i["irq"] if src == 1 else i["lane_flags"]) >> idx) & 1
        if val == pol:
          hit(f"wait_s{src}_p{pol}_pass")
          if S["to"] == 1:
            hit("wait_to_cleared")
          if tmo and S["t"] == 0:
            hit("wait_tie")
        else:
          if tmo and S["t"] == 0:
            hit("wait_tmo_taken")
          elif tmo:
            hit("wait_tmo_dec")
          if stalled:
            hit(f"wait_s{src}_p{pol}_stall")
    elif op == 2:
      src, n5 = (opd >> 16) & 7, opd & 31
      n = n5 or 32
      if src > 4:
        hit("in_illegal")
      else:
        data = [i["lin"], S["x"], S["y"], 0, i["timestamp"]][src]
        if data != 0 or src == 3:
          hit(f"in_src{src}")
        if n5 == 0 and data != 0:
          hit("in_n32")
        if n5 and data & ((1 << n) - 1):
          hit(f"in_dir{S['isr_dir']}")
        cnt = min(32, S["isr_cnt"] + n)
        if S["autopush"] and cnt >= S["isr_thr"]:
          if i["lane_rx_owned"]:
            hit("in_autopush_owned")
          elif rx_ok:
            hit("in_autopush_push")
          else:
            hit("in_autopush_stall")
    elif op == 3:
      dst, n5 = (opd >> 16) & 7, opd & 31
      n = n5 or 32
      if dst > 5:
        hit("out_illegal")
      else:
        if S["osr"] != 0 or o["tx_pop"]:
          hit(f"out_dst{dst}")
          if n5 == 0:
            hit("out_n32")
          if n5:
            hit(f"out_dir{S['osr_dir']}")
        if S["osr_cnt"] + n > 32:
          hit("out_over")
        need = S["autopull"] and S["osr_cnt"] >= S["osr_thr"]
        if need:
          if i["lane_tx_owned"]:
            hit("out_autopull_owned")
          elif not tx_ok:
            hit("out_autopull_stall")
          else:
            hit("out_autopull_pop")
            if n >= S["osr_thr"]:
              hit("out_autopull_double")
        elif S["autopull"] and min(32, S["osr_cnt"] + n) >= S["osr_thr"] and o["tx_pop"]:
          hit("out_autopull_after")
        if dst == 5 and jumped:
          hit("out_pc_jump")
    elif op == 4:
      iffull, other = (opd >> 18) & 1, (opd >> 16) & 1
      if iffull and S["isr_cnt"] < S["isr_thr"]:
        if S["isr"] != 0:
          hit("push_iffull_skip")
      elif other:
        hit("push_other_ok" if o["otx_push"] else "push_other_stall" if stalled else "push_other_overflow")
      elif i["lane_rx_owned"]:
        hit("push_own_owned")
      else:
        hit("push_own_ok" if o["rx_push"] else "push_own_stall" if stalled else "push_own_overflow")
    elif op == 5:
      ifempty = (opd >> 18) & 1
      if ifempty and S["osr_cnt"] < S["osr_thr"]:
        hit("pull_ifempty_skip")
      elif i["lane_tx_owned"]:
        hit("pull_owned")
      elif o["tx_pop"]:
        hit("pull_ok")
      elif stalled:
        hit("pull_stall")
      elif S["x"] != S["osr"]:
        hit("pull_nb_x")
    elif op == 6:
      dst, mop, src = (opd >> 15) & 15, (opd >> 13) & 3, (opd >> 9) & 15
      bad = False
      if mop == 3:
        hit("mov_illegal_op3")
        bad = True
      if dst in (8, 9) or dst > 11:
        hit("mov_illegal_dst")
        bad = True
      if src > 11:
        hit("mov_illegal_src")
        bad = True
      if not bad:
        srcs = [S["x"], S["y"], S["isr"], S["osr"], i["lin"], S["oes"], S["t"], i["lane_crc"],
                i["timestamp"], i["levels"], i["lane_state"], i["lane_lsr"]]
        v = srcs[src]
        w = v if mop == 0 else (~v & M32) if mop == 1 else bit_reverse32(v)
        if v != 0:
          hit(f"mov_src{src}")
        if w != 0:
          hit(f"mov_dst{dst}")
        if mop == 1:
          hit("mov_invert")
        if mop == 2 and w != v:
          hit("mov_reverse")
        if dst == 2 and S["isr_cnt"] > 0:
          hit("mov_isr_cnt_clear")
        if dst == 3 and S["osr_cnt"] < 32:
          hit("mov_osr_cnt_clear")
        if dst == 6 and w >> 16:
          hit("mov_t_trunc")
    elif op == 7:
      dst, imm = (opd >> 16) & 7, opd & 0xFFFF
      if dst > 4:
        hit("set_illegal")
      elif (imm & 0xFF if dst < 2 else imm) != 0:
        hit(f"set_dst{dst}")
    elif op == 8:
      d = sext16(opd & 0xFFFF)
      which = "y" if (opd >> 18) & 1 else "x"
      if d > 0:
        hit(f"add_{which}_pos")
      elif d < 0:
        hit(f"add_{which}_neg")
    elif op == 9:
      code = (opd >> 15) & 15
      if code >= 10:
        hit(f"lane_illegal_{code}")
    elif op == 10:
      iop = (opd >> 17) & 3
      if iop == 3:
        hit("irq_illegal")
      elif iop == 2:
        if first:
          hit("irq_wait_first")
        else:
          hit("irq_wait_stall" if stalled else "irq_wait_release")
          if self.resume_pending and o["irq_set"] == 0:
            hit("halt_resume_irq2")
    if first:
      self.resume_pending = False
    # stalls
    kind = {1: "wait", 2: "in", 3: "out", 5: "pull", 10: "irq"}.get(op)
    if op == 4:
      kind = "pushother" if (opd >> 16) & 1 else "push"
    if kind:
      if stalled and first:
        hit(f"stall_enter_{kind}")
      if not first and not stalled:
        hit(f"stall_release_{kind}")
    # delay and side-set
    if not stalled:
      if delay == 0:
        hit("delay_0")
      elif delay == 31:
        hit("delay_31")
      else:
        hit("delay_mid")
      if delay > 0 and jumped:
        hit("delay_jump")
    if first and side & 4:
      if (S["outs"] & 3) != (side & 3):
        hit("side_applied")
      if (eng.outs & 3) != (side & 3):
        if op == 7:
          hit("side_override_set")
        elif op == 3:
          hit("side_override_out")
        elif op == 6:
          hit("side_override_mov")
    if S["stepping"] and L["pre"]["tick"]:
      if stalled:
        hit("step_stall")
      else:
        hit("step_exec")
        if delay > 0:
          hit("step_discard_delay")

  # --- host primitives
  def idle(self, n):
    for _ in range(n):
      self.cyc()

  def wait_gap(self):
    while self.gap < 3:
      self.cyc()

  def reg(self, off, val):
    self.wait_gap()
    return self.cyc(reg_we=1, reg_off=off, reg_wdata=val & M32)

  def imem_w(self, idx, val):
    self.wait_gap()
    return self.cyc(imem_we=1, imem_idx=idx, imem_wdata=val & M32)

  def imem_r(self, idx):
    self.wait_gap()
    return self.cyc(imem_re=1, imem_idx=idx)

  def run(self):
    return self.reg(0, 1)

  def step(self):
    return self.reg(0, 4)

  def halt(self):
    self.reg(0, 2)
    self.idle(3)

  def ensure_halted(self):
    if self.m.eng.running:
      self.halt()

  def load(self, words, base=0):
    for k, w in enumerate(words):
      self.imem_w((base + k) & 255, w)

  def setup(self, words, pc=0, div=1, shift=0, base=0):
    self.ensure_halted()
    self.reg(4, pc)
    self.reg(8, div)
    self.reg(0xC, shift)
    self.load(words, base)

  def reset(self, n=1):
    for _ in range(n):
      self.cyc(rst_n=0)

  def read_all(self):
    for off in OFF_POOL:
      self.cyc(reg_off=off)

  def run_prog(self, words, cycles, prof="normal", div=1, shift=0, pc=0):
    self.env.profile(prof)
    self.setup(words, pc, div, shift)
    self.run()
    self.idle(cycles)
    self.read_all()


# ---------------------------------------------------------------- directed programs

PREFIX = [SET(2, 0x1234), SET(3, 0x0F0F), SET(4, 3), MOV(2, 0, 11), MOV(3, 0, 7)]


def with_loop(words):
  w = PREFIX + words
  assert len(w) < 255, len(w)
  return w + [JMP(0, 0)]


def sweep_jmp(r):
  w = []
  for c in range(10):
    for k, (xv, yv) in enumerate([(0, 0), (1, 0), (0, 1), (2, 3)]):
      w += [SET(2, xv), SET(3, yv)]
      if c == 7:
        w.append(MOV(3, 0, 0))
      if c == 8:
        w += [SET(4, 0), WAIT(1, 0, k)]
      base = len(PREFIX) + len(w)
      w += [JMP(c, base + 1 + 1, pin=(len(w) + k) % 8), SET(4, 9)]
  for p in range(8):
    base = len(PREFIX) + len(w)
    w += [JMP(6, base + 2, pin=p), SET(4, 9)]
  for c in range(10, 16):
    w.append(JMP(c, 0))
  return w


def sweep_wait(r):
  w = []
  for src in range(3):
    for idx in range(8):
      for pol in range(2):
        for tmo in range(2):
          if tmo:
            w.append(SET(4, 0 if pol == idx % 2 else 2))
          w.append(WAIT(pol, src, idx, tmo))
  return w[:240]


def sweep_inout():
  w = []
  for src in range(8):
    for n in (0, 1, 5, 8, 31):
      w.append(IN(src, n))
  for dst in range(8):
    for n in (0, 1, 5, 8, 31):
      w.append(OUT(dst, n))
      if dst == 5:
        w[-1] = OUT(dst, n)
    w.append(MOV(3, 0, 11))
  return w


def sweep_pushpull():
  w = []
  for k in range(8):
    w += [IN(1, 8), PUSH(k >> 2, (k >> 1) & 1, k & 1), MOV(2, 0, 11), PUSH(k >> 2, (k >> 1) & 1, k & 1)]
  for k in range(4):
    w += [MOV(3, 0, 11), PULL(k >> 1, k & 1), SET(2, 7 + k), PULL(k >> 1, k & 1), PULL(k >> 1, k & 1)]
  return w


def sweep_mov():
  w = []
  for dst in range(14):
    for src in range(13):
      w.append(MOV(dst, 0, src))
  return w[:240]


def sweep_mov_ops():
  w = []
  valid = [0, 1, 2, 3, 4, 5, 6, 7, 10, 11]
  for mop in (1, 2, 3):
    for src in range(12):
      w.append(MOV(valid[(src + mop) % len(valid)], mop, src))
      w.append(MOV(0, 0, 11))
  return w


def sweep_misc(r):
  w = []
  for dst in range(8):
    for imm in (0, 0xA5, 0xFFFF, 1):
      w.append(SET(dst, imm))
  for dst in (0, 1):
    for s in (1, -1, 0x7FFF, 0x8000, 0):
      w.append(ADD(dst, s))
  for code in range(16):
    for arg in (0, 5, 15):
      w.append(LANE(code, arg))
  for iop in range(4):
    for idx in range(8):
      w.append(IRQ(iop, idx))
  for op in range(11, 32):
    w.append(E(op, r.getrandbits(19)))
  return w


def sweep_side_delay():
  w = []
  for s in range(4):
    for imm in (0, 1, 2, 3):
      w.append(SET(0, imm, s=s))
  for s in range(4):
    w += [MOV(3, 0, 11), OUT(0, 2, s=s), MOV(4, 0, 4, s=s), SET(1, 3, s=s, d=1)]
  w += [SET(2, 1, d=1), SET(2, 2, d=31), SET(2, 3, d=2, s=1), WAIT(1, 0, 0, d=3, s=2),
        JMP(0, len(PREFIX) + len(w) + 6, d=2, s=3), SET(2, 4), SET(2, 5), SET(2, 6, d=5)]
  return w


def directed(g):
  r = g.rng
  # reset at start, reset-state reads, prefill of all 256 words
  g.reset(3)
  g.idle(4)
  g.read_all()
  for k in range(256):
    g.imem_w(k, rand_word(r, 32))
  for k in (0, 1, 255, 128):
    g.imem_r(k)
  g.idle(2)
  g.imem_r(7)
  g.idle(1)
  # DIV and register behaviour while halted, then while running
  g.reg(4, 0x1AB)
  g.reg(8, 0)
  g.reg(8, 0x30000)
  g.reg(8, 7)
  g.reg(8, 0xFFFF)
  g.reg(0xC, 0xFFFFFFFF)
  g.reg(0xC, 0x6565)
  g.reg(0x20, 5)
  g.reg(0x38, 5)
  g.reg(0x10, 5)
  g.read_all()
  g.reg(0, 0)
  for v in (3, 5, 6, 7, 0x10, 0x18):
    g.reg(0, v)
  g.reg(0, 2)
  g.reg(0, 0x103)
  g.reg(0, 0x101)
  g.read_all()
  g.run()
  g.read_all()
  g.reg(0, 1)
  g.reg(0, 4)
  for v in (3, 6, 7):
    g.reg(0, v)
  for off in (4, 8, 0xC, 0x20, 0x10, 0x38, 0x34, 0xFC):
    g.reg(off, 0x55)
  g.imem_w(3, 0x12345678)
  g.imem_r(3)
  g.idle(2)
  g.imem_r(255)
  g.idle(2)
  g.reg(0, 2)
  g.idle(4)
  g.imem_r(3)
  g.idle(2)
  g.reg(0, 2)
  g.reg(0, 0)
  # opcode sweeps
  g.run_prog(with_loop(sweep_jmp(r)), 1500, "fast")
  g.run_prog(with_loop(sweep_jmp(r)), 1200, "slow")
  g.run_prog(with_loop(sweep_wait(r)), 2500, "fast")
  g.run_prog(with_loop(sweep_wait(r)), 1500, "slow")
  g.run_prog(with_loop(sweep_wait(r)), 1000, "normal", div=3)
  shifts = [0, 0x4008, 0x0048, 0x6060, 0x6565, 0x4310, 0x0000 | (16 << 8) | 0x40 | 16 | 0x2000]
  for sh in shifts:
    for prof in ("normal", "txown", "rxown", "heavy"):
      g.run_prog(with_loop(sweep_inout()), 500, prof, shift=sh)
  for sh in (0, 0x4008, 0x0048, 0x6565):
    for prof in ("normal", "heavy", "txown", "rxown", "free"):
      g.run_prog(with_loop(sweep_pushpull()), 400, prof, shift=sh)
  g.run_prog(with_loop(sweep_mov()), 1500, "normal")
  g.run_prog(with_loop(sweep_mov_ops()), 600, "normal")
  g.run_prog(with_loop(sweep_misc(r)), 1500, "fast")
  g.run_prog(with_loop(sweep_side_delay()), 600, "normal")
  g.run_prog(with_loop(sweep_side_delay()), 600, "normal", div=2)
  g.run_prog(with_loop(sweep_misc(r)), 800, "slow", div=2)

  directed_halts(g)
  directed_steps(g)
  directed_reset(g)
  directed_reset_run(g)
  directed_big_div(g)
  directed_imem(g)
  directed_div(g)


LANE_LOOP = [LANE(1, 1), MOV(11, 0, 0), MOV(7, 0, 1), MOV(10, 0, 0), LANE(0, 3), SET(4, 2), JMP(0, 0)]


def directed_halts(g):
  r = g.rng
  # halt coinciding with a tick, with lane ops and mov writes, and idle halts
  for d in (5, 6, 7):
    for k in range(d + 1):
      g.env.profile("normal")
      g.setup(LANE_LOOP, div=d)
      g.run()
      g.idle(4 + k)
      g.halt()
      g.read_all()
  # halt in a stall, in delay ticks, and IRQ op 2 resume
  g.env.profile("slow")
  g.env.v["irq"] = 0
  g.setup([SET(2, 3), WAIT(1, 1, 0), SET(2, 4), JMP(0, 0)])
  g.run()
  g.idle(12)
  g.halt()
  g.read_all()
  g.run()
  g.idle(6)
  g.env.v["irq"] = 1
  g.idle(8)
  g.halt()
  for div in (1, 3):
    g.setup([SET(2, 1, d=31), SET(3, 2, d=31), JMP(0, 0)], div=div)
    g.run()
    g.idle(7 * div + 3)
    g.halt()
    g.read_all()
    g.run()
    g.idle(40 * div)
    g.halt()
  # IRQ op 2: set once, halt, run again without a repeat set, release when flag clears
  g.env.auto = False
  g.env.v["irq"] = 0x08
  g.setup([IRQ(2, 3), SET(2, 9), JMP(0, 0)], div=2)
  g.run()
  g.idle(10)
  g.halt()
  g.run()
  g.idle(10)
  g.halt()
  g.run()
  g.idle(4)
  g.env.v["irq"] = 0
  g.idle(12)
  g.halt()
  g.env.v["irq"] = 0x08
  # PC write while an IRQ-wait stall is in progress: effects-done cleared, set repeats
  g.setup([IRQ(2, 3), SET(2, 9), JMP(0, 0)], div=2)
  g.run()
  g.idle(8)
  g.halt()
  g.reg(4, 0)
  g.run()
  g.idle(8)
  g.halt()
  # halt then PC write at the minimum spacing; run after PC write at the minimum spacing
  g.env.profile("normal")
  g.setup(LANE_LOOP, div=2)
  g.run()
  g.idle(9)
  g.reg(0, 2)
  g.idle(3)
  g.cyc(reg_we=1, reg_off=4, reg_wdata=2)
  g.idle(3)
  g.cyc(reg_we=1, reg_off=0, reg_wdata=1)
  g.idle(30)
  g.halt()
  g.reg(4, 1)
  g.idle(3)
  g.cyc(reg_we=1, reg_off=0, reg_wdata=1)
  g.idle(20)
  g.halt()
  g.imem_w(2, SET(2, 0x77))
  g.reg(4, 2)
  g.imem_w(2, LANE(2, 2))
  g.idle(3)
  g.cyc(reg_we=1, reg_off=0, reg_wdata=1)
  g.idle(20)
  g.halt()
  g.imem_r(2)
  g.idle(3)
  g.cyc(reg_we=1, reg_off=0, reg_wdata=1)
  g.idle(10)
  g.halt()
  # a second stall kind interrupted: wait with timeout, halt, run
  g.env.auto = False
  g.env.v["lin"] = 0
  g.setup([SET(4, 6), WAIT(1, 0, 0, 1), JMP(8, 5), JMP(0, 0), SET(2, 1), JMP(0, 0)], div=2)
  g.run()
  g.idle(40)
  g.halt()
  g.env.profile("normal")


def directed_steps(g):
  r = g.rng
  prog = [SET(2, 1, d=4), SET(3, 2), WAIT(1, 1, 5), LANE(1, 2), JMP(0, 0)]
  other = {
    "run": lambda: g.cyc(reg_we=1, reg_off=0, reg_wdata=1),
    "halt": lambda: g.cyc(reg_we=1, reg_off=0, reg_wdata=2),
    "step": lambda: g.cyc(reg_we=1, reg_off=0, reg_wdata=4),
    "pc": lambda: g.cyc(reg_we=1, reg_off=4, reg_wdata=3),
    "div": lambda: g.cyc(reg_we=1, reg_off=8, reg_wdata=9),
    "shift": lambda: g.cyc(reg_we=1, reg_off=0xC, reg_wdata=0x6060),
    "imem_we": lambda: g.cyc(imem_we=1, imem_idx=g.m.eng.pc, imem_wdata=SET(2, 0x42)),
    "imem_we2": lambda: g.cyc(imem_we=1, imem_idx=1, imem_wdata=LANE(4, 4)),
    "imem_re": lambda: g.cyc(imem_re=1, imem_idx=1),
    "other": lambda: g.cyc(reg_we=1, reg_off=0x20, reg_wdata=3),
  }
  g.env.profile("normal")
  for d in (4, 5, 8):
    for name, fn in other.items():
      g.env.v["irq"] = 0
      g.env.auto = False
      g.setup(prog, div=d)
      g.step()
      g.idle(d - 1)
      fn()
      g.idle(3)
      g.read_all()
      g.idle(d + 3)
      g.ensure_halted()
      g.reg(0, 0)
  # host imem access in the step-completing cycle, then run or step with no PC or imem access
  for d in (4, 5, 8):
    for name in ("imem_we2", "imem_re"):
      for follow in ("step", "run"):
        g.env.v["irq"] = 0
        g.env.auto = False
        g.setup(prog, div=d)
        g.step()
        g.idle(d - 1)
        other[name]()
        g.idle(3)
        if follow == "step":
          g.step()
          g.idle(d + 3)
        else:
          g.run()
          g.idle(3 * d + 3)
        g.ensure_halted()
        g.read_all()
  # single steps on each program position, including a stall and a delayed instruction
  for d in (1, 2, 5):
    g.env.auto = False
    g.env.v["irq"] = 0
    g.setup(prog, div=d)
    for _ in range(7):
      g.step()
      g.idle(d + 1)
      g.read_all()
    g.env.v["irq"] = 0x20
    for _ in range(3):
      g.step()
      g.idle(d + 1)
  # halt landing before a pending single step ticks (R15), with lane ops pending
  for d in (7, 9):
    for k in range(0, 4):
      g.env.profile("normal")
      g.setup(LANE_LOOP, div=d)
      g.step()
      g.idle(k)
      g.reg(0, 2)
      g.idle(d + 2)
      g.read_all()
  # halt strobed one cycle before the single step completes: the halt has no further effect
  for d in (5, 6):
    g.env.profile("normal")
    g.setup(LANE_LOOP, div=d)
    g.step()
    g.idle(d - 2)
    g.reg(0, 2)
    g.idle(d + 2)
    g.read_all()
  # run strobe and step strobe in a stepped halted state, delay on a stepped instruction
  g.env.profile("normal")
  g.setup([SET(2, 5, d=7), SET(3, 6, d=7), JMP(0, 0)], div=2)
  g.step()
  g.idle(6)
  g.step()
  g.idle(6)
  g.run()
  g.idle(25)
  g.halt()


def directed_reset(g):
  g.env.profile("normal")
  progs = [
    ([SET(2, 5), SET(3, 6), MOV(3, 0, 11), JMP(0, 0)], 1, 20),
    ([SET(2, 5), WAIT(1, 1, 0), SET(3, 6), JMP(0, 0)], 2, 14),
    ([SET(2, 5), SET(3, 6, d=31), JMP(0, 0)], 1, 12),
    ([SET(2, 5), SET(4, 8), WAIT(1, 0, 0, 1), JMP(0, 0)], 3, 25),
  ]
  for words, div, n in progs:
    g.env.auto = False
    g.env.v["irq"] = 0
    g.env.v["lin"] = 0
    g.setup(words, pc=0, div=div, shift=0x6060)
    g.run()
    g.idle(n)
    g.reset(1)
    g.read_all()
    g.idle(3)
    g.reset(2)
    g.idle(4)
    g.setup(words, div=div)
    g.run()
    g.idle(n)
    g.reg(0, 2)
    g.idle(0)
    g.reset(1)
    g.read_all()
  g.env.profile("normal")
  g.setup([SET(2, 5), JMP(0, 0)], pc=9, div=300, shift=0x1234)
  g.reset(1)
  g.read_all()
  g.idle(4)
  g.run()
  g.idle(30)
  g.halt()
  g.reset(1)


def directed_reset_run(g):
  cases = {
    "running": [SET(2, 4), SET(3, 6), LANE(1, 2), JMP(0, 0)],
    "stalled": [SET(2, 4), IRQ(2, 3), SET(3, 9), JMP(0, 0)],
    "delay": [SET(2, 1, d=31), LANE(1, 3), SET(3, 5, d=31), JMP(0, 0)],
  }
  g.env.auto = False
  for div in (1, 2):
    for name, words in cases.items():
      g.env.v["irq"] = 0x08
      g.setup(words, div=div, shift=0x6060)
      g.run()
      g.idle({"running": 5 * div + 3, "stalled": 4 * div + 3, "delay": 3 * div + 3}[name])
      g.reset(1)
      g.idle(3)
      g.run()
      g.idle(12)
      g.halt()
      g.read_all()
  g.env.profile("normal")


def directed_big_div(g):
  g.env.profile("normal")
  for d in (257, 300, 4096):
    g.setup([LANE(1, 1), LANE(2, 2), SET(2, 7), LANE(3, 3), JMP(0, 0)], div=d)
    g.run()
    g.idle(4 * d + 5)
    g.halt()
    g.read_all()


def directed_imem(g):
  g.env.profile("normal")
  g.setup([SET(2, 1), SET(3, 2), JMP(0, 0)], div=1)
  g.run()
  g.idle(5)
  g.imem_r(0)
  g.idle(3)
  g.imem_w(1, SET(3, 0x55))
  g.idle(3)
  g.imem_r(1)
  g.idle(3)
  g.halt()
  g.imem_w(1, SET(3, 0x66))
  g.imem_r(1)
  g.idle(2)
  g.run()
  g.idle(8)
  g.halt()


def directed_div(g):
  g.env.profile("normal")
  for d in (1, 2):
    g.run_prog([SET(2, d), LANE(1, d), JMP(0, 0)], 30, "normal", div=d)
  g.env.auto = False
  g.env.v["irq"] = 0
  g.setup([SET(2, 5), LANE(1, 3), SET(2, 6), JMP(0, 0)], div=0)
  g.run()
  g.idle(12)
  g.read_all()
  g.halt()
  g.setup([SET(2, 5), LANE(1, 3), SET(2, 6), JMP(0, 0)], div=65535)
  g.run()
  g.idle(65535 + 3)
  g.read_all()
  g.halt()
  g.env.profile("normal")


# ---------------------------------------------------------------- random phase

def rand_prog(g):
  r = g.rng
  nw = r.randint(4, 40)
  words = [rand_word(r, nw) for _ in range(nw)]
  if r.random() < 0.7:
    words[-1] = JMP(0, 0)
  return words


def rand_div(r):
  c = r.random()
  if c < 0.45:
    return 1
  if c < 0.6:
    return 2
  if c < 0.97:
    return r.randint(3, 9)
  return r.choice([0, r.randint(10, 40)])


def rand_shift(r):
  c = r.random()
  if c < 0.3:
    return 0
  if c < 0.5:
    return r.choice([0x6060, 0x4008, 0x0048, 0x6565])
  return r.getrandbits(15)


def rand_host_action(g):
  r = g.rng
  c = r.random()
  eng = g.m.eng
  if c < 0.25:
    g.reg(0, r.choice([1, 2, 4, 0, 3, 5, 6, 7, 1, 2, 0x101, 0x102]))
  elif c < 0.45:
    g.reg(r.choice([4, 8, 0xC, 0x20, 0x34, 0x10, 0x14, 0x00]), r.choice([0, 1, r.getrandbits(32), r.getrandbits(8)]))
  elif c < 0.6:
    g.imem_w(r.choice([eng.pc, r.randrange(48)]), rand_word(r, 24))
  elif c < 0.75:
    g.imem_r(r.choice([eng.pc, r.randrange(48), r.randrange(256)]))
  elif c < 0.9:
    g.ensure_halted()
    g.reg(4, r.choice([0, 0, r.randrange(32), r.randrange(256)]))
    if r.random() < 0.5:
      g.reg(8, rand_div(r))
    if r.random() < 0.3:
      g.reg(0xC, rand_shift(r))
    if r.random() < 0.3:
      g.imem_w(r.randrange(24), rand_word(r, 24))
    g.reg(0, r.choice([1, 1, 4, 4, 1]))
  else:
    # a strobe timed on the cycle the pending single step completes
    g.ensure_halted()
    d = r.randint(4, 8)
    g.reg(8, d)
    g.step()
    g.idle(d - 1)
    c2 = r.random()
    if c2 < 0.3:
      g.cyc(reg_we=1, reg_off=0, reg_wdata=r.choice([1, 2, 4]))
    elif c2 < 0.5:
      g.cyc(reg_we=1, reg_off=r.choice([4, 8, 0xC, 0x20]), reg_wdata=r.getrandbits(8))
    elif c2 < 0.75:
      g.cyc(imem_we=1, imem_idx=eng.pc, imem_wdata=rand_word(r, 24))
    else:
      g.cyc(imem_re=1, imem_idx=r.randrange(48))


def random_phase(g, n_cycles):
  r = g.rng
  start = g.cycle
  while g.cycle - start < n_cycles:
    g.env.profile(r.choice(["normal", "normal", "fast", "slow", "heavy", "free", "txown", "rxown"]))
    words = rand_prog(g)
    g.setup(words, pc=r.choice([0, 0, r.randrange(len(words))]), div=rand_div(r), shift=rand_shift(r))
    g.run()
    for _ in range(r.randint(100, 800)):
      g.cyc()
      if r.random() < 0.03:
        rand_host_action(g)
      if r.random() < 0.15:
        g.env.v["lane_tx_owned"], g.env.v["lane_rx_owned"] = r.choice([(0, 0), (0, 0), (1, 0), (0, 1)])
      if r.random() < 0.002:
        g.reset(r.randint(1, 2))
        break


# ---------------------------------------------------------------- main

def main():
  print(f"SEED {SEED}")
  g = G(SEED)
  directed(g)
  directed_cycles = g.cycle
  random_phase(g, RANDOM_CYCLES)
  with open("vectors.txt", "w") as f:
    f.write(f"# SEED {SEED}\n")
    f.write("# " + " ".join(n for n, _ in IN_FIELDS) + " | " + " ".join(n for n, _ in OUT_FIELDS) + "\n")
    for i, o in g.rows:
      f.write(" ".join("%x" % i[n] for n, _ in IN_FIELDS) + " " + " ".join("%x" % o[n] for n, _ in OUT_FIELDS) + "\n")
  print(f"CYCLES {len(g.rows)} directed {directed_cycles}")
  gaps = 0
  for name in GOALS:
    print(f"COVER {name} {COUNTS[name]}")
    if COUNTS[name] == 0:
      gaps += 1
  print(f"COVERGAPS {gaps}")
  sys.exit(1 if gaps else 0)


main()
