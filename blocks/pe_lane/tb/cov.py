"""Functional-coverage tracker for pe_lane vectors.

The tracker sees only what a bench can see: the stimulus inputs of each cycle and the
observed outputs of that cycle and the next. It keeps a shadow of the host-written
configuration, the table, the mode (a function of the ops), and the bit timer, which it
re-derives independently of model.py. gen_vectors.py asserts that the shadow timer agrees
with the model every cycle; tb_pe_lane.sv implements the same predicates on DUT outputs.
"""
import programs as pg

M32 = 0xFFFFFFFF
RESET_CFG = dict(timer=1, sync=0x10, lct=0, out=0, poly=0, crcw=1, lsrcfg=0)

NAMES = []


def _add(*names):
  NAMES.extend(names)


_add("m_en_tx_from_dis", "m_en_rx_from_dis", "m_reen_tx", "m_reen_rx", "m_tx_to_rx",
     "m_rx_to_tx", "m_disable_op", "m_halt_alone", "m_halt_with_en", "m_reen_tx_step")
for _s in (1, 2):
  for _k in range(4):
    for _v in range(2):
      if _k == 0 and _v == 1:
        continue
      _add("s%d_src%d_v%d" % (_s, _k, _v))
_add("c_op0", "c_op1", "c_op2", "c_op3", "c_inc255", "c_hit0_step", "c_hit1_step")
_add("tx_adv0", "tx_adv0_empty", "tx_adv1", "rx_adv0", "rx_adv1", "tx_underrun",
     "sh_tx_d0", "sh_tx_d1", "sh_rx_d0", "sh_rx_d1", "rx_count_sat")
_add("ev_set", "ev_clear_op", "ev_race", "ur_set", "ur_clear_op", "ur_race", "ur_feed_crc_hold")
for _k in range(16):
  _add("op%d" % _k)
_add("op_ignored_no_valid", "op3_arg_bit3")
_add("p_op3_step", "p_op4_step", "p_op8_feed", "p_mov_crc_feed", "p_mov_lsr_tx",
     "p_mov_lsr_rx", "p_mov_state_step", "p_mov_state_op3", "mov_lsr_alone", "mov_crc_alone",
     "mov_state_alone", "p_op6_step", "p_op7_step", "p_en_rx_push", "p_attach_halt",
     "p_attach_op0", "p_stale_push")
for _k in range(4):
  _add("rs_mode%d" % _k)
for _k in range(4):
  _add("rs_edge%d" % _k)
_add("rs_first_mode0", "rs_ign_mode0", "rs_ign_phase0", "rs_at_pm1", "rs_at_S",
     "rs_below_half", "rs_above_half", "rs_sjw_limit", "rs_sjw_free", "rs_second_ign",
     "rs_skip", "rs_p1", "rs_p2", "rs_hard", "rs_ge_P", "ph_ge_P_noresync",
     "s_ge_P_strobe", "p1_tx_tick", "p1_rx_strobe")
_add("cw_timer_red_edge", "cw_timer_red_noedge", "cw_crcw_reduce", "cw_crcw_raise", "cw_T_below_count", "cw_dir_flip",
     "cw_outmap_drv", "cw_lctcfg_drv", "cw_sync_enabled", "cw_tbl_step", "cw_cfg_tbl_same")
_add("lc_timer_p0", "lc_timer_s_ge_p", "lc_timer_ok", "lc_sync_mode3", "lc_sync_edge3",
     "lc_sync_sjw0", "lc_sync_ok", "lc_crcw_0", "lc_crcw_gt32", "lc_crcw_ok", "ce_lct_eq",
     "ce_lct_ne", "wr_reserved")
for _o in range(0, 0x40, 4):
  _add("rd_off_%02x" % _o)
_add("rd_off_hi", "rd_off_unaligned")
_add("f_tx_pop_t32", "f_tx_pop_tlt32", "f_tx_wait", "f_tx_retry_pop", "f_tx_noattach",
     "f_rx_push_t32", "f_rx_push_tlt32", "f_rx_ovf", "f_rx_noattach")
_add("d_sym0", "d_sym1", "d_sym2", "d_sym3", "d_aeqb")
_add("t_hi_write", "t_hi_read", "t_ns_hi_step", "t_rd_active_tx", "t_rd_active_rx")
_add("r_tx", "r_rx", "r_flags", "r_tbl", "r_cfg")
for _c in pg.KAT:
  _add("k_%s_rx" % _c[0])
for _c in pg.KAT:
  _add("k_%s_tx" % _c[0])
_add("feed_w1", "feed_w0raw", "feed_wgt32")

# Bins that must be hit at least this often (default 1): rare coincidences that one lucky hit does not prove.
MIN_HITS = dict((n, 2) for n in ("rs_ge_P", "p_mov_lsr_rx", "p_mov_state_op3", "p_attach_halt",
                                 "p_attach_op0"))


def gaps(cnt):
  """Names whose hit count is below the required minimum."""
  return [n for n in NAMES if cnt[n] < MIN_HITS.get(n, 1)]


CFG_RESET_VALUES = {0x00: 1, 0x04: 0x10, 0x08: 0, 0x0C: 0, 0x10: 0, 0x14: 1, 0x18: 0}


class Tracker:
  def __init__(self, states):
    self.states = states
    self.depth = 8 * states
    self.sm = states - 1
    self.cnt = dict((n, 0) for n in NAMES)
    self.pend = None
    self.shadow_reset()

  def shadow_reset(self):
    self.cfg = dict(RESET_CFG)
    self.tbl = [0] * 128
    self.hi_written = [0] * 128
    self.mode = 0
    self.feed = 0
    self.phase = 0
    self.prev = 0
    self.done = 0
    self.first = 0
    self.count = 32
    self.outsym = 0
    self.red_pend = 0
    self.stale = 0
    self.tx_wait = 0
    self.red_chk = 0

  def bump(self, name, cond):
    if cond:
      self.cnt[name] += 1

  # decoders over the shadow configuration
  def P(self):
    p = self.cfg["timer"] & 0xFFFF
    return p if p else 1

  def S(self):
    s = self.cfg["timer"] >> 16
    return s if s < self.P() else 0

  def T(self):
    t = self.cfg["lsrcfg"] & 31
    return t if t else 32

  def W(self):
    w = self.cfg["crcw"] & 0x3F
    if w == 0:
      return 1
    return 32 if w > 32 else w

  @staticmethod
  def feed_result(crc, b, w, poly):
    mask = (1 << w) - 1 if w < 32 else M32
    fb = b ^ ((crc >> (w - 1)) & 1)
    crc = (crc << 1) & mask
    if fb:
      crc ^= poly & mask
    return crc

  def process(self, I, O, mark):
    if mark:
      case = pg.KAT[(mark - 1) % 4]
      kind = "rx" if mark <= 4 else "tx"
      if pg.kat_final(case, O["crc"]) == case[7]:
        self.cnt["k_%s_%s" % (case[0], kind)] += 1
    if not I["rst_n"]:
      if self.pend is not None:
        self.reset_bins(I, O, self.pend[1])
      self.shadow_reset()
      self.pend = None
      return
    if self.pend is not None:
      self.evaluate(self.pend[0], self.pend[1], O)
    self.pend = (I, O)

  def reset_bins(self, I, O, pre):
    ok = (O["flags"] == 6 and O["lsr"] == 0 and O["crc"] == 0 and O["lct_state"] == 0 and
          O["drv_mask"] == 0)
    dirty = pre["lct_state"] != 0 or pre["lsr"] != 0 or pre["crc"] != 0
    self.bump("r_tx", self.mode == 1 and dirty and ok)
    self.bump("r_rx", self.mode == 2 and dirty and ok)
    self.bump("r_flags", O["flags"] == 6 and pre["flags"] != 6)
    idx = I["tbl_idx"]
    self.bump("r_tbl", idx < self.depth and self.tbl[idx] != 0 and O["tbl_rdata"] == 0)
    off = I["cfg_off"] & 0xFC
    key = {0x00: "timer", 0x04: "sync", 0x08: "lct", 0x0C: "out", 0x10: "poly",
           0x14: "crcw", 0x18: "lsrcfg"}.get(off)
    if key is not None:
      self.bump("r_cfg", self.cfg[key] != CFG_RESET_VALUES[off] and
                O["cfg_rdata"] == CFG_RESET_VALUES[off])

  def evaluate(self, I, O, O2):
    cfg = self.cfg
    bump = self.bump
    mode = self.mode
    tx = mode == 1
    rx = mode == 2
    P = self.P()
    S = self.S()
    phase = self.phase
    sync = cfg["sync"]
    smode = sync & 3
    if smode == 3:
      smode = 0
    sedge = (sync >> 2) & 3
    if sedge == 3:
      sedge = 0
    sjw = (sync >> 4) & 0xFF
    if sjw == 0:
      sjw = 1
    lct = cfg["lct"]
    A = lct & 7
    Bp = (lct >> 4) & 7
    src1 = (lct >> 8) & 3
    src2 = (lct >> 10) & 3
    K = (lct >> 16) & 0xFF
    W = self.W()
    wmask = (1 << W) - 1 if W < 32 else M32
    T = self.T()
    ldir = (cfg["lsrcfg"] >> 5) & 1
    attach = (cfg["lsrcfg"] >> 6) & 1
    lin = I["lin"]
    pin_a = (lin >> A) & 1
    pin_b = (lin >> Bp) & 1
    flags = O["flags"]
    ur = (flags >> 3) & 1
    hit = (flags >> 2) & 1
    empty = (flags >> 1) & 1
    ev = flags & 1
    ev2 = O2["flags"] & 1
    ur2 = (O2["flags"] >> 3) & 1
    hit2 = (O2["flags"] >> 2) & 1
    state = O["lct_state"]
    lsr = O["lsr"]
    crc = O["crc"]
    state2 = O2["lct_state"]
    lsr2 = O2["lsr"]
    crc2 = O2["crc"]
    opv = I["op_valid"]
    op = I["op_code"]
    arg = I["op_arg"]
    halt = I["halt_dis"]
    mwl = I["mov_we_lsr"]
    mwc = I["mov_we_crc"]
    mws = I["mov_we_state"]
    mdata = I["mov_wdata"]
    pop = O["tx_pop"]
    push = O["rx_push"]
    ovf = O["rx_overflow"]
    en_op = opv and (op == 1 or op == 2)
    eff_en = en_op and not halt
    dis = halt or (opv and op == 0)
    nmode = mode
    if dis:
      nmode = 0
    elif eff_en:
      nmode = op

    step = (tx and phase == P - 1) or (rx and phase == S)
    edge_det = 0
    if rx:
      rising = self.prev == 0 and pin_a == 1
      falling = self.prev == 1 and pin_a == 0
      either = self.prev != pin_a
      edge_det = (rising, falling, either, rising)[sedge]
    resync = rx and edge_det and phase != 0 and not self.done and (smode != 0 or self.first)
    raw = 0
    newp = 0
    if resync:
      if self.first or smode == 1 or phase >= P:
        raw = 1
        newp = 1 % P
      elif phase < P // 2:
        raw = phase - min(phase, sjw) + 1
        newp = raw % P
      else:
        raw = phase + min(P - phase, sjw) + 1
        newp = raw % P
    bounded = resync and not self.first and smode == 2 and phase < P

    sel0 = pin_a
    if tx:
      sel0 = 0 if empty else ((lsr >> 31) & 1 if ldir else lsr & 1)
    v1 = (0, pin_b, hit, empty)[src1]
    v2 = (0, pin_b, hit, empty)[src2]
    j = (state << 3) | (v2 << 2) | (v1 << 1) | sel0
    e = self.tbl[j]
    ns = (e >> 6) & 0xF
    out_sym = (e >> 4) & 3
    adv = (e >> 3) & 1
    cnt_op = (e >> 1) & 3
    evt = e & 1
    under = tx and step and adv and empty
    feeding = step and self.feed and adv and not under
    stepping_adv = step and adv and not under
    cnt_after = self.count
    if stepping_adv:
      cnt_after = min(32, self.count + 1)

    # modes
    bump("m_en_tx_from_dis", eff_en and op == 1 and mode == 0)
    bump("m_en_rx_from_dis", eff_en and op == 2 and mode == 0)
    bump("m_reen_tx", eff_en and op == 1 and mode == 1)
    bump("m_reen_rx", eff_en and op == 2 and mode == 2)
    bump("m_tx_to_rx", eff_en and op == 2 and mode == 1)
    bump("m_rx_to_tx", eff_en and op == 1 and mode == 2)
    bump("m_disable_op", opv and op == 0 and not halt and mode != 0)
    bump("m_halt_alone", halt and mode != 0 and not en_op)
    bump("m_halt_with_en", halt and en_op)
    bump("m_reen_tx_step", eff_en and op == 1 and mode == 1 and step)

    # step
    if step:
      for k in range(4):
        for v in range(2):
          if k == 0 and v == 1:
            continue
          bump("s1_src%d_v%d" % (k, v), src1 == k and v1 == v)
          bump("s2_src%d_v%d" % (k, v), src2 == k and v2 == v)
      for k in range(4):
        bump("c_op%d" % k, cnt_op == k)
      bump("c_hit0_step", hit == 0)
      bump("c_hit1_step", hit == 1)
    bump("c_inc255", step and cnt_op == 1 and K == 255 and hit and hit2 and
         not (opv and op == 4))
    bump("tx_adv0", tx and step and not adv)
    bump("tx_adv0_empty", tx and step and not adv and empty)
    bump("tx_adv1", tx and step and adv and not empty)
    bump("rx_adv0", rx and step and not adv)
    bump("rx_adv1", rx and step and adv)
    bump("tx_underrun", under and ur2)
    shift_ok = stepping_adv and not mwl and lsr2 != lsr
    bump("sh_tx_d0", tx and shift_ok and not pop and ldir == 0)
    bump("sh_tx_d1", tx and shift_ok and not pop and ldir == 1)
    bump("sh_rx_d0", rx and shift_ok and not push and not ovf and ldir == 0)
    bump("sh_rx_d1", rx and shift_ok and not push and not ovf and ldir == 1)
    bump("rx_count_sat", rx and step and adv and attach == 0 and self.count == 32)

    would = self.feed_result(crc, 0, W, cfg["poly"])
    bump("ur_feed_crc_hold", under and self.feed and would != crc and crc2 == crc and not mwc and
         not (opv and op == 8))

    # events
    bump("ev_set", step and evt and not ev and not (opv and op == 5) and ev2)
    bump("ev_clear_op", opv and op == 5 and ev and not (step and evt) and not ev2)
    bump("ev_race", opv and op == 5 and step and evt and ev2)
    bump("ur_set", under and not ur and not (opv and op == 9) and ur2)
    bump("ur_clear_op", opv and op == 9 and ur and not under and not ur2)
    bump("ur_race", opv and op == 9 and under and ur2)

    # ops
    for k in range(16):
      bump("op%d" % k, opv and op == k and (k not in (1, 2) or not halt))
    bump("op_ignored_no_valid", (not opv) and 1 <= op <= 9)
    bump("op3_arg_bit3", opv and op == 3 and (arg & 8) and not mws and
         state2 == (arg & self.sm))

    # priority pairs
    bump("p_op3_step", opv and op == 3 and step and (ns & self.sm) != (arg & self.sm) and
         not mws and state2 == (arg & self.sm))
    bump("p_op4_step", opv and op == 4 and step and K == 0 and cnt_op in (1, 3) and hit2)
    bump("p_op8_feed", opv and op == 8 and feeding and not mwc and crc2 == 0)
    above = (mdata & M32 & ~wmask) != 0
    bump("p_mov_crc_feed", mwc and feeding and above and not (opv and op == 8) and
         crc2 == (mdata & wmask))
    bump("p_mov_lsr_tx", mwl and pop and lsr2 == mdata and mdata != I["tx_head"])
    bump("p_mov_lsr_rx", mwl and push and lsr2 == mdata and mdata != 0)
    bump("p_mov_state_step", mws and step and state2 == (mdata & self.sm) and
         (mdata & self.sm) != (ns & self.sm) and not (opv and op == 3))
    bump("p_mov_state_op3", mws and opv and op == 3 and state2 == (mdata & self.sm) and
         (mdata & self.sm) != (arg & self.sm))
    bump("mov_lsr_alone", mwl and not pop and not push and not ovf and lsr2 == mdata)
    bump("mov_crc_alone", mwc and not feeding and above and not (opv and op == 8) and
         crc2 == (mdata & wmask))
    bump("mov_state_alone", mws and not step and not (opv and op == 3) and
         state2 == (mdata & self.sm))
    bump("p_op6_step", opv and op == 6 and not self.feed and stepping_adv and crc != 0 and
         crc2 == crc and not mwc)
    bump("p_op7_step", opv and op == 7 and self.feed and stepping_adv and crc2 != crc and
         not mwc)
    bump("p_en_rx_push", eff_en and op == 2 and push)
    bump("p_attach_halt", attach and mode != 0 and halt and (pop or push or ovf))
    bump("p_attach_op0", attach and mode != 0 and opv and op == 0 and not halt and
         (pop or push or ovf))
    bump("p_stale_push", push and self.stale and O["rx_data"] != 0)

    # timer and resync
    bump("rs_mode0", resync and (sync & 3) == 0)
    bump("rs_mode1", resync and (sync & 3) == 1)
    bump("rs_mode2", resync and (sync & 3) == 2)
    bump("rs_mode3", resync and (sync & 3) == 3)
    for k in range(4):
      bump("rs_edge%d" % k, resync and ((sync >> 2) & 3) == k)
    bump("rs_first_mode0", resync and self.first and smode == 0)
    bump("rs_ign_mode0", rx and edge_det and phase != 0 and not self.done and
         not self.first and smode == 0)
    bump("rs_ign_phase0", rx and edge_det and phase == 0 and P > 1 and
         (smode != 0 or self.first))
    bump("rs_at_pm1", resync and phase == P - 1 and P > 1)
    bump("rs_at_S", resync and phase == S and P > 1)
    below = phase < P // 2
    limited = (below and sjw < phase) or ((not below) and sjw < P - phase)
    bump("rs_below_half", bounded and below)
    bump("rs_above_half", bounded and not below)
    bump("rs_sjw_limit", bounded and limited)
    bump("rs_sjw_free", bounded and not limited)
    bump("rs_second_ign", rx and edge_det and phase != 0 and self.done and
         (smode != 0 or self.first))
    bump("rs_skip", bounded and raw >= P)
    bump("rs_p1", rx and edge_det and P == 1)
    bump("rs_p2", resync and P == 2)
    bump("rs_hard", resync and not self.first and smode == 1)
    bump("rs_ge_P", resync and phase >= P)
    bump("ph_ge_P_noresync", mode != 0 and phase >= P and not resync)
    bump("s_ge_P_strobe", rx and step and (cfg["timer"] >> 16) >= P and phase == 0)
    bump("p1_tx_tick", tx and step and P == 1)
    bump("p1_rx_strobe", rx and step and P == 1)

    # next-cycle shadow of the timer
    nphase = phase
    if mode != 0:
      nphase = 0 if phase >= P - 1 else phase + 1
    ndone, nfirst, nprev = self.done, self.first, self.prev
    if rx:
      if resync:
        nphase = newp
        ndone = 1
        nfirst = 0
      elif phase == P - 1:
        ndone = 0
      nprev = pin_a
    if eff_en and not dis:
      nphase = 0
      nprev = pin_a
      ndone = 0
      if op == 2:
        nfirst = 1
    c_end = cnt_after
    if pop or push or ovf or mwl or (eff_en and op == 2):
      c_end = 0

    # host configuration written while enabled
    cwe = I["cfg_we"]
    off = I["cfg_off"] & 0xFC
    w = I["cfg_wdata"]
    bump("cw_cfg_tbl_same", cwe and I["tbl_we"])
    newP = (w & 0xFFFF) if (w & 0xFFFF) else 1
    bump("cw_timer_red_edge", self.red_chk and resync and phase >= P)
    bump("cw_timer_red_noedge", self.red_chk and mode != 0 and phase >= P and not edge_det)
    self.red_chk = int(cwe and off == 0x00 and mode != 0 and nmode != 0 and newP <= nphase)
    wn = w & 0x3F
    wn = 1 if wn == 0 else (32 if wn > 32 else wn)
    bump("cw_crcw_reduce", cwe and off == 0x14 and mode != 0 and wn < W and (crc >> wn) != 0)
    bump("cw_crcw_raise", cwe and off == 0x14 and wn > W and self.red_pend)
    tn = w & 31
    tn = 32 if tn == 0 else tn
    bump("cw_T_below_count", cwe and off == 0x18 and mode != 0 and nmode != 0 and
         ((w >> 6) & 1) and tn <= c_end and c_end > 0)
    bump("cw_dir_flip", cwe and off == 0x18 and mode != 0 and ((w >> 5) & 1) != ldir and
         lsr != 0)
    bump("cw_outmap_drv", cwe and off == 0x0C and tx and nmode == 1 and not step and
         (O2["drv_val"] != O["drv_val"] or O2["drv_oe"] != O["drv_oe"]))
    bump("cw_lctcfg_drv", cwe and off == 0x08 and tx and nmode == 1 and
         O2["drv_mask"] != O["drv_mask"])
    bump("cw_sync_enabled", cwe and off == 0x04 and rx)
    bump("cw_tbl_step", I["tbl_we"] and step and I["tbl_idx"] == j and
         (I["tbl_wdata"] & 0x3FF) != e and I["tbl_idx"] < self.depth)

    # errors
    lc = O["lane_cfg_set"]
    ce = O["cfg_err_set"]
    pw = w & 0xFFFF
    bump("lc_timer_p0", cwe and off == 0x00 and pw == 0 and lc)
    bump("lc_timer_s_ge_p", cwe and off == 0x00 and pw != 0 and (w >> 16) >= pw and lc)
    bump("lc_timer_ok", cwe and off == 0x00 and pw != 0 and (w >> 16) < pw and not lc)
    bump("lc_sync_mode3", cwe and off == 0x04 and (w & 3) == 3 and lc)
    bump("lc_sync_edge3", cwe and off == 0x04 and ((w >> 2) & 3) == 3 and lc)
    bump("lc_sync_sjw0", cwe and off == 0x04 and ((w >> 4) & 0xFF) == 0 and lc)
    bump("lc_sync_ok", cwe and off == 0x04 and (w & 3) != 3 and ((w >> 2) & 3) != 3 and
         ((w >> 4) & 0xFF) != 0 and not lc)
    bump("lc_crcw_0", cwe and off == 0x14 and (w & 0x3F) == 0 and lc)
    bump("lc_crcw_gt32", cwe and off == 0x14 and (w & 0x3F) > 32 and lc)
    bump("lc_crcw_ok", cwe and off == 0x14 and 1 <= (w & 0x3F) <= 32 and not lc)
    bump("ce_lct_eq", cwe and off == 0x08 and (w & 7) == ((w >> 4) & 7) and ce)
    bump("ce_lct_ne", cwe and off == 0x08 and (w & 7) != ((w >> 4) & 7) and not ce)
    bump("wr_reserved", cwe and off not in (0, 4, 8, 0xC, 0x10, 0x14, 0x18) and not lc and
         not ce)

    # reads
    roff = I["cfg_off"] & 0xFC
    if roff < 0x40:
      bump("rd_off_%02x" % roff, True)
    else:
      bump("rd_off_hi", True)
    bump("rd_off_unaligned", (I["cfg_off"] & 3) != 0)

    # fifo
    bump("f_tx_pop_t32", tx and attach and pop and T == 32)
    bump("f_tx_pop_tlt32", tx and attach and pop and T < 32)
    tx_wait_now = tx and attach and cnt_after >= T and I["tx_empty"] and not pop
    bump("f_tx_wait", tx_wait_now)
    bump("f_tx_retry_pop", pop and self.tx_wait)
    bump("f_tx_noattach", tx and not attach and cnt_after >= T and not I["tx_empty"] and
         not pop)
    bump("f_rx_push_t32", rx and attach and push and T == 32)
    bump("f_rx_push_tlt32", rx and attach and push and T < 32)
    bump("f_rx_ovf", rx and attach and ovf)
    bump("f_rx_noattach", rx and not attach and cnt_after >= T and not push and not ovf)

    # drive
    om = cfg["out"]
    trips = [(om >> (3 * s)) & 7 for s in range(4)]
    distinct = len(set(trips)) == 4
    av = (O["drv_val"] >> A) & 1
    bv = (O["drv_val"] >> Bp) & 1
    oe = (O["drv_oe"] >> A) & 1
    obs = (oe << 2) | (bv << 1) | av
    for s in range(4):
      bump("d_sym%d" % s, tx and self.outsym == s and distinct and A != Bp and obs == trips[s])
    cur = trips[self.outsym]
    bump("d_aeqb", tx and A == Bp and ((O["drv_val"] >> Bp) & 1) == ((cur >> 1) & 1) and
         (cur & 1) != ((cur >> 1) & 1) and O["drv_mask"] == (1 << Bp))

    # table
    ti = I["tbl_idx"]
    bump("t_hi_write", I["tbl_we"] and ti >= 64 and (I["tbl_wdata"] & 0x3FF) != 0)
    bump("t_hi_read", ti >= 64 and self.hi_written[ti] and
         (self.states == 8 or self.tbl[ti] != 0) and O["tbl_rdata"] == self.tbl[ti])
    act_hit = ti < self.depth and self.tbl[ti] != 0 and O["tbl_rdata"] == 0
    bump("t_rd_active_tx", tx and act_hit)
    bump("t_rd_active_rx", rx and act_hit)
    bump("t_ns_hi_step", step and (ns & 8) and state2 == (ns & self.sm))

    # feed widths
    rw = cfg["crcw"] & 0x3F
    bump("feed_w1", feeding and rw == 1)
    bump("feed_w0raw", feeding and rw == 0)
    bump("feed_wgt32", feeding and rw > 32)

    # shadow updates
    if tx and attach and cnt_after >= T and False:
      pass
    if rx and phase == P - 1 and False:
      pass
    if step and tx and not under:
      self.outsym = out_sym
    self.feed = 1 if (opv and op == 6) else (0 if (opv and op == 7) else self.feed)
    if eff_en and op == 2:
      self.stale = 1 if (lsr != 0 and T < 32) else 0
    elif eff_en and op == 1:
      self.stale = 0
    elif push or ovf:
      self.stale = 0
    if tx_wait_now:
      self.tx_wait = 1
    elif pop or nmode != 1:
      self.tx_wait = 0
    if cwe and off == 0x14 and mode != 0 and wn < W and (crc >> wn) != 0:
      self.red_pend = 1
    elif cwe and off == 0x14 and wn > W and self.red_pend:
      self.red_pend = 0
    self.count = c_end
    self.mode = nmode
    self.phase, self.prev, self.done, self.first = nphase, nprev, ndone, nfirst
    if cwe:
      key = {0x00: "timer", 0x04: "sync", 0x08: "lct", 0x0C: "out", 0x10: "poly",
             0x14: "crcw", 0x18: "lsrcfg"}.get(off)
      masks = {"timer": M32, "sync": 0xFFF, "lct": 0x00FF0F77, "out": 0xFFF, "poly": M32,
               "crcw": 0x3F, "lsrcfg": 0x7F}
      if key is not None:
        cfg[key] = w & masks[key]
    if I["tbl_we"]:
      if ti < self.depth:
        self.tbl[ti] = I["tbl_wdata"] & 0x3FF
      if ti >= 64 and (I["tbl_wdata"] & 0x3FF) != 0:
        self.hi_written[ti] = 1
