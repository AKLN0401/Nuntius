#!/usr/bin/env python3
"""Vector generator for tt_um_akln0401_nuntius: directed suite, then seeded random programs.

Runs the chip-level model (model.Top) through a pin-level SPI host and pad driver and writes
tb/vectors.txt, one line per clock cycle (column order in driver.py; the bench reads the same).
Environment: SEED (default fixed), FIFO_DEPTH (2|4), LCT_STATES (8|16), RANDOM_PROGRAMS (default 1 adds the random
programs). Stimulus coverage is checked per spec Verification notes: one `COVER <goal> <hits>` line
per goal and a `GAP <goal> <hits> need <min>` line for each goal below its minimum hit count (MIN_HITS);
nonzero exit when any goal is short.
"""
import os
import random
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

from model import Top, rx_port  # noqa: E402
from driver import Driver  # noqa: E402
import isa  # noqa: E402

SEED = int(os.environ.get("SEED", "20261122"))
DEPTH = int(os.environ.get("FIFO_DEPTH", "4"))
LCT = int(os.environ.get("LCT_STATES", "8"))
RANDOM = os.environ.get("RANDOM_PROGRAMS", "1") == "1"
NRAND = int(os.environ.get("NRAND", "18"))
HOST_OPS = int(os.environ.get("HOST_OPS", "24"))
OUT_PATH = os.environ.get("VECTORS", os.path.join(HERE, "vectors.txt"))
print("SEED", SEED)
print("CONFIG FifoDepth=%d LctStates=%d random=%d" % (DEPTH, LCT, int(RANDOM)))
rng = random.Random(SEED * 1000 + DEPTH * 16 + LCT)
rst_rng = random.Random(SEED * 31 + DEPTH * 16 + LCT)

# ---------------------------------------------------------------- coverage
BIN_NAMES = []
for r in range(16):
  BIN_NAMES += ["wr_region_%x" % r, "rd_region_%x" % r]
BIN_NAMES += [
  "imem_alias_wr", "imem_alias_rd", "lct_alias_wr", "lct_alias_rd",
  "eng_idx_rsv_wr", "eng_idx_rsv_rd", "lane_idx_rsv_wr", "lane_idx_rsv_rd",
  "eng_off_rsv_wr", "eng_off_rsv_rd", "lane_off_rsv_wr", "lane_off_rsv_rd",
  "xbar_rsv_wr", "xbar_rsv_rd", "chip_off_rsv_wr", "chip_off_rsv_rd",
  "port_off_rsv_wr", "port_off_rsv_rd", "port_hi_rsv_wr", "port_hi_rsv_rd", "port_idx_rsv_wr", "port_idx_rsv_rd",
  "tx_port_read_e0", "tx_port_read_e1", "rx_port_write_e0", "rx_port_write_e1",
  "rd_running_imem", "rd_running_lct", "rd_running_eng", "rd_running_lane", "rd_running_xbar", "rd_running_chip",
  "wr_gated_imem", "wr_gated_lct", "wr_gated_lane", "wr_gated_xbar", "wr_gated_eng",
  "wr_stepend_imem", "wr_stepend_lct", "wr_stepend_lane", "wr_stepend_xbar", "wr_stepend_eng",
  "stage_second_write_drop_e0", "stage_second_write_drop_e1", "stage_write_commit_same_cycle_e0",
  "stage_write_commit_same_cycle_e1", "stage_wait_engine_push_e0", "stage_wait_engine_push_e1",
  "stage_drop_full_tx0", "stage_drop_full_tx1", "stage_commit_plain_e0", "stage_commit_plain_e1",
  "levels_read_while_staged_e0", "levels_read_while_staged_e1", "status_read_while_staged_e0", "status_read_while_staged_e1",
  "rx_pop_nonempty_e0", "rx_pop_nonempty_e1", "rx_pop_empty_underflow_e0", "rx_pop_empty_underflow_e1",
  "rx_late_word_e0", "rx_late_word_e1", "rx_re_same_cycle_push_e0", "rx_re_same_cycle_push_e1",
  "full_tx0", "full_tx1", "full_rx0", "full_rx1", "nonempty_tx0", "nonempty_tx1", "nonempty_rx0", "nonempty_rx1",
  "reset_startup", "reset_mid_run_engine_running", "reset_mid_run_err_set", "reset_mid_run_fifo_nonempty",
  "reset_mid_run_lane_enabled", "reset_quiet_8",
  "uart_tx_ok", "uart_rx_loopback_ok", "spi_master_mode0_ok", "i2c_start", "i2c_stop", "i2c_byte_ok",
  "lane_nrzi_tx_ok_l0", "lane_nrzi_tx_ok_l1", "lane_nrzi_stuff_seen_l0", "lane_nrzi_stuff_seen_l1",
  "lane_tx_consumed_l0", "lane_tx_consumed_l1", "lane_rx_loopback_ok_l0", "lane_rx_loopback_ok_l1",
  "pad_mirror_inputs",
  "rst_assert_early", "rst_assert_mid", "rst_assert_late", "rst_release_early", "rst_release_mid", "rst_release_late",
  "rst_one_clock", "rst_one_clock_assert_early", "rst_one_clock_assert_late",
]
BIN_NAMES += ["err%d" % i for i in range(11)] + ["irq%d" % i for i in range(8)]
BIN_NAMES += [
  "src_imem_wr_run", "src_lct_wr_run", "src_cfg_engine", "src_cfg_engine_gated", "src_cfg_lane", "src_cfg_xbar",
  "src_cfg_lane_gated", "src_cfg_xbar_gated", "src_illegal", "src_bad_div", "src_lane_cfg", "src_rx_overflow_engine",
  "src_rx_overflow_lane_l0", "src_rx_overflow_lane_l1", "src_tx_overflow_engine", "src_tx_overflow_staging",
  "src_rx_underflow", "src_spi_err", "src_fifo_own_pull_e0", "src_fifo_own_pull_e1", "src_fifo_own_push_e0", "src_fifo_own_push_e1",
]
if LCT == 8:
  BIN_NAMES += ["lct_beyond_states_wr", "lct_beyond_states_rd"]
if RANDOM:
  BIN_NAMES += [
    "random_program_e0", "random_program_e1", "random_pad_noise", "random_region_spread",
    "random_host_we", "random_host_re", "random_host_pop", "random_tx_write_e0", "random_tx_write_e1",
    "random_rx_pop_e0", "random_rx_pop_e1", "random_stage_wait",
    "random_rx_peek_race", "random_wr_gated", "random_reset_mid_transaction", "random_reset_idle", "random_reset_mid_run",
  ]
BINS = dict((n, 0) for n in BIN_NAMES)
MIN_HITS = {}
FEW_HITS = ("tx_port_read", "rx_port_write", "stage_", "levels_read_while_staged", "status_read_while_staged", "rx_pop_",
            "rx_late_word", "rx_re_same_cycle_push", "lct_alias_", "imem_alias_", "wr_gated_", "wr_stepend_")
for n in BIN_NAMES:
  if n.startswith("random_") or n.startswith(FEW_HITS) or n.startswith("rst_"):
    MIN_HITS[n] = 3
for n in ("random_program_e0", "random_program_e1", "random_pad_noise", "random_region_spread"):
  MIN_HITS[n] = max(3, NRAND // 3)
for n in ("random_rx_peek_race", "random_wr_gated", "random_stage_wait"):
  MIN_HITS[n] = 1

# state of the random-program phase: bins prefixed random_ count only conditions observed while it is on
rnd = {"on": False, "run": [0, 0], "noise": 0, "regions": set(), "pads": None}
prog_len = [0, 0]
push_idx = [None, None]


def hit(name):
  BINS[name] += 1


def rhit(name):
  if rnd["on"]:
    BINS[name] += 1


# ---------------------------------------------------------------- driver and probes
lines = []
top = Top(LCT, DEPTH)
d = Driver(top, lines)
plain_read = d.read


def checked_read(addr, n=1, **kw):
  """A host read of n words also issues bus_re for the next word (pe_host_spi R6, R9): all n + 1 must be loaded."""
  for k in range(n + 1):
    a = (addr + 4 * k) & 0xFFFF
    if a >> 12 in (0, 1):
      idx = (a & 0x3FF) >> 2
      assert idx in loaded[a >> 12], "host read at 0x%04x touches unloaded imem word %d of engine %d (word %d of %d + prefetch)" % (
        addr, idx, a >> 12, k, n)
  return plain_read(addr, n, **kw)


d.read = checked_read
loaded = [set(), set()]


class TrackedImem(list):
  """Model instruction memory that records which words the host has written since reset (spec Corner cases:
  contents are undefined after reset and the RTL simulation model returns X for them)."""

  def __init__(self, defined):
    list.__init__(self, [0] * 256)
    self.defined = defined

  def __setitem__(self, i, v):
    list.__setitem__(self, i, v)
    self.defined.add(i)


def track_imem(top_):
  """Install write tracking on both engines and assert that no instruction is fetched from an unloaded word."""
  for e in range(2):
    eng = top_.chip.engines[e]
    loaded[e] = set()
    eng.imem = TrackedImem(loaded[e])
    plain_tick = eng.tick

    def checked_tick(ctx, eng=eng, e=e, plain_tick=plain_tick):
      assert eng.delay_cnt > 0 or eng.pc in loaded[e], "engine %d fetches unloaded imem word %d" % (e, eng.pc)
      plain_tick(ctx)
    eng.tick = checked_tick

REGION_KIND = {0: "imem", 1: "imem", 2: "lct", 3: "lct", 4: "eng", 5: "lane", 6: "xbar", 7: "port", 8: "chip"}
MASKS = {"imem": 0xFFFFFFFF, "lct": 0x3FF, "xbar_owner": 0x1F, "xbar_insel": 0xF}
ENG_MASK = {0x04: 0xFF, 0x08: 0xFFFF, 0x0C: 0x7F7F}
LANE_MASK = {0x00: 0xFFFFFFFF, 0x04: 0xFFF, 0x08: 0xFF0F77, 0x0C: 0xFFF, 0x10: 0xFFFFFFFF, 0x14: 0x3F, 0x18: 0x7F}
ENG_OFFS = (0x00, 0x04, 0x08, 0x0C, 0x20, 0x24, 0x28, 0x2C, 0x30, 0x34)
LANE_OFFS = (0x00, 0x04, 0x08, 0x0C, 0x10, 0x14, 0x18, 0x20, 0x24, 0x28, 0x2C, 0x30, 0x34, 0x38)

prev_pads = {"uo": 0, "uio": 0, "oe": 0}


def write_mask(addr):
  region = addr >> 12
  kind = REGION_KIND.get(region)
  if kind == "imem" or kind == "lct":
    return MASKS[kind]
  if kind == "eng":
    return ENG_MASK.get(addr & 0xFF, 0)
  if kind == "lane":
    return LANE_MASK.get(addr & 0xFF, 0)
  if kind == "xbar":
    off = addr & 0xFFF
    return MASKS["xbar_owner"] if off < 0x3C else (MASKS["xbar_insel"] if 0x40 <= off < 0x80 else 0)
  return 0


def engine_of(addr):
  region = addr >> 12
  if region in (0, 1):
    return region
  if region in (2, 3):
    return region - 2
  if region in (4, 5):
    return (addr >> 8) & 0xF
  return None


def probe(dd, r):
  if not r["live"]:
    return
  chip = dd.top.chip
  lv = r["levels"]
  for i, n in enumerate(("tx0", "rx0", "tx1", "rx1")):
    v = (lv >> (4 * i)) & 0xF
    if v == DEPTH:
      hit("full_" + n)
    if v:
      hit("nonempty_" + n)
  for k in range(11):
    if (r["err"] >> k) & 1:
      hit("err%d" % k)
  for k in range(8):
    if (r["irq"] >> k) & 1:
      hit("irq%d" % k)
  if rnd["on"]:
    for e in range(2):
      rnd["run"][e] += r["running"][e]
    pads = (d.ui_hi, d.env[0] & d.env[1])
    if any(r["running"]) and pads != rnd["pads"]:
      rnd["noise"] += 1
    rnd["pads"] = pads
  for e in range(2):
    sb = r["staged_before"][e]
    if sb and r["tx_engine_pushed"][e]:
      hit("stage_wait_engine_push_e%d" % e)
      rhit("random_stage_wait")
    if r["staged_drop"][e]:
      hit("stage_drop_full_tx%d" % e)
    if sb and r["staged_commit"][e] and not r["staged_drop"][e]:
      hit("stage_commit_plain_e%d" % e)
    if r["status_sampled"] and sb:
      hit("status_read_while_staged_e%d" % e)
  if rnd["on"] and (r["we"] or r["re"] or r["pop"]):
    rnd["regions"].add(r["addr"] >> 12)
    rhit("random_host_we" if r["we"] else "random_host_re" if r["re"] else "random_host_pop")
  if r["we"]:
    probe_write(r)
  if r["re"]:
    probe_read(r, chip)
  if r["pop"]:
    pe = r.get("pop_peek_valid")
    if pe is not None:
      pe_idx = rx_port(r["addr"])
      if pe:
        hit("rx_pop_nonempty_e%d" % pe_idx)
        rhit("random_rx_pop_e%d" % pe_idx)
      else:
        hit("rx_pop_empty_underflow_e%d" % pe_idx)
        if r["pop_rx_level"]:
          hit("rx_late_word_e%d" % pe_idx)
          rhit("random_rx_peek_race")


def classify_rsv(a, wr):
  """Reserved decode bins of an access at word address a."""
  s = "wr" if wr else "rd"
  region = a >> 12
  if region in (4, 5):
    e = (a >> 8) & 0xF
    name = "eng" if region == 4 else "lane"
    if e >= 2:
      hit("%s_idx_rsv_%s" % (name, s))
    elif (a & 0xFF) not in (ENG_OFFS if region == 4 else LANE_OFFS):
      hit("%s_off_rsv_%s" % (name, s))
  elif region == 6:
    off = a & 0xFFF
    if off >= 0x80 or (0x3C <= off < 0x40):
      hit("xbar_rsv_" + s)
  elif region == 7:
    if (a >> 8) & 0xF:
      hit("port_hi_rsv_" + s)
    elif ((a >> 4) & 0xFF) >= 2:
      hit("port_idx_rsv_" + s)
    elif (a & 0xF) not in (0, 4):
      hit("port_off_rsv_" + s)
  elif region == 8:
    if (a & 0xFFF) > 0x10 or (a & 0xFFF) not in (0, 4, 8, 0xC, 0x10):
      hit("chip_off_rsv_" + s)


def probe_write(r):
  a, w = r["addr"], r["wdata"]
  region = a >> 12
  hit("wr_region_%x" % region)
  classify_rsv(a, True)
  kind = REGION_KIND.get(region)
  if kind == "port":
    e = (a >> 4) & 0xFF
    if (a >> 8) & 0xF == 0 and e < 2:
      if a & 0xF == 0:
        rhit("random_tx_write_e%d" % e)
        sb, sc = r["staged_before"][e], r["staged_commit"][e]
        if sb and not sc:
          hit("stage_second_write_drop_e%d" % e)
        if sb and sc:
          hit("stage_write_commit_same_cycle_e%d" % e)
      elif a & 0xF == 4:
        hit("rx_port_write_e%d" % e)
    return
  old, new = r["old"], r["new"]
  e = engine_of(a)
  mask = write_mask(a)
  if kind == "imem" and a & 0xC00 and new != old:
    hit("imem_alias_wr")
  if kind == "lct":
    if a & 0x600 and new != old:
      hit("lct_alias_wr")
    if LCT == 8 and ((a & 0x1FF) >> 2) >= LCT * 8 and (w & 0x3FF):
      hit("lct_beyond_states_wr")
  if kind in ("imem", "lct", "lane", "eng", "xbar") and (e is None or e < 2):
    if kind == "xbar":
      running = any(r["running"])
      ending = any(r["step_end"]) and sum(r["running"]) == 1
    else:
      running = r["running"][e]
      ending = r["step_end"][e] or r["halt_end"][e]
    if kind == "eng" and (a & 0xFF) == 0:
      return
    if running and not ending and new == old and (w & mask) != old:
      hit("wr_gated_" + kind)
      rhit("random_wr_gated")
    if kind != "eng" or (a & 0xFF) != 0:
      se = any(r["step_end"]) if kind == "xbar" else r["step_end"][e]
      if se and new != old and (kind != "xbar" or sum(r["running"]) == 1):
        hit("wr_stepend_" + kind)


def probe_read(r, chip):
  a = r["addr"]
  region = a >> 12
  hit("rd_region_%x" % region)
  classify_rsv(a, False)
  kind = REGION_KIND.get(region)
  peek = r.get("peek", 0)
  e = engine_of(a)
  if kind == "imem":
    idx = (a & 0x3FF) >> 2
    if a & 0xC00 and chip.engines[e].imem[idx] and not r["running"][e]:
      hit("imem_alias_rd")
    if r["running"][e] and chip.engines[e].imem[idx]:
      hit("rd_running_imem")
  elif kind == "lct":
    if a & 0x600 and peek:
      hit("lct_alias_rd")
    if LCT == 8 and ((a & 0x1FF) >> 2) >= LCT * 8:
      hit("lct_beyond_states_rd")
    if r["running"][e] and peek:
      hit("rd_running_lct")
  elif kind in ("eng", "lane"):
    if e < 2 and r["running"][e] and peek:
      hit("rd_running_" + kind)
  elif kind == "xbar":
    if any(r["running"]) and peek:
      hit("rd_running_xbar")
  elif kind == "chip":
    if any(r["running"]) and peek:
      hit("rd_running_chip")
    if (a & 0xFFF) == 0xC:
      for q in range(2):
        if r["staged_before"][q]:
          hit("levels_read_while_staged_e%d" % q)
  elif kind == "port":
    p = (a >> 4) & 0xFF
    if (a >> 8) & 0xF == 0 and p < 2:
      if a & 0xF == 0:
        hit("tx_port_read_e%d" % p)
      elif a & 0xF == 4 and r["rx_pushed"][p] and ((r["levels"] >> (4 + 8 * p)) & 0xF) == 0:
        hit("rx_re_same_cycle_push_e%d" % p)
        rhit("random_rx_peek_race")


d.hooks.append(probe)


class Rec:
  """Records (uo_out, uio_out, uio_oe, uio_in) per live cycle while attached."""

  def __init__(self):
    self.t = []
    d.hooks.append(self.cb)

  def cb(self, dd, r):
    self.t.append((r["uo_out"], r["uio_out"], r["uio_oe"], r["uio_in"]))

  def stop(self):
    d.hooks.remove(self.cb)
    return self.t


# ---------------------------------------------------------------- helpers
def asm(op, operand=0, delay=0, side=None):
  return isa.encode(op, operand, delay, side)


def jmp(addr, cond="always", pin=0, delay=0):
  return asm("JMP", isa.jmp(cond, addr, pin), delay)


def setp(dst, imm, delay=0, side=None):
  return asm("SET", isa.set_operand(dst, imm), delay, side)


def load(e, words, start=0):
  d.write(0x1000 * e + 4 * start, words)


def define_imem(e, lo, hi):
  """Write the model's current value (0 after reset) to every unloaded word in [lo, hi) so host reads and
  their prefetch see defined data; one transaction per run of consecutive words."""
  idx = lo
  while idx < hi:
    if idx in loaded[e]:
      idx += 1
      continue
    end = idx
    while end < hi and end not in loaded[e]:
      end += 1
    load(e, [d.top.chip.engines[e].imem[i] for i in range(idx, end)], idx)
    idx = end


def rd_imem(e, idx, n=1):
  assert all(i in loaded[e] for i in range(idx, idx + n))
  return d.read(0x1000 * e + 4 * idx, n)


def run_e(e):
  d.write(0x4000 + 0x100 * e, [1])


def halt_e(e):
  d.write(0x4000 + 0x100 * e, [2])
  d.idle(4)


def step_e(e):
  d.write(0x4000 + 0x100 * e, [4])


def clear_err():
  d.write(0x8004, [0xFFFFFFFF])


def clear_irq(mask=0xFF):
  d.write(0x8008, [mask])


def reg(addr, val):
  d.write(addr, [val])


def owner_word(e, pin):
  return (e + 1) | (pin << 2)


def xbar_owners(m):
  """m: pad -> (engine, logical pin); one burst from the lowest to the highest pad (gaps written as 0)."""
  lo, hi = min(m), max(m)
  d.write(0x6000 + 4 * lo, [owner_word(*m[p]) if p in m else 0 for p in range(lo, hi + 1)])


def xbar_insel(m):
  """m: (engine, logical pin) -> pad."""
  idx = [8 * e + l for (e, l) in m]
  lo, hi = min(idx), max(idx)
  d.write(0x6040 + 4 * lo, [m.get((i // 8, i % 8), 0) for i in range(lo, hi + 1)])


class Src:
  """Error-source scenario: ERR clear on entry, bit must be set on exit and is read back over SPI."""

  def __init__(self, name, bit):
    self.name, self.bit = name, bit

  def __enter__(self):
    if d.top.chip.err:
      clear_err()
    assert d.top.chip.err == 0

  def __exit__(self, et, ev, tb):
    if et:
      return False
    assert (d.top.chip.err >> self.bit) & 1, "error source %s did not set ERR[%d]" % (self.name, self.bit)
    hit(self.name)
    d.read(0x8004, 1)
    clear_err()
    return False


def readback(engines=(0, 1)):
  """Host-side read-back of the observation set (spec Verification notes); TIME excluded."""
  d.read(0x8000, 4)
  for e in engines:
    d.read(0x4000 + 0x100 * e + 0x20, 6)
    d.read(0x5000 + 0x100 * e + 0x20, 7)


RST_PHASES = [1, 2, 5, 20, 40, 60, 80, 90, 94, 95]


def pick_phases(low):
  """Pad rst_n edge times (0.1 ns after the clock edge); a one-clock assertion releases no earlier in its cycle."""
  pa, pr = rst_rng.choice(RST_PHASES), rst_rng.choice(RST_PHASES)
  if low == 1 and pr < pa:
    pa, pr = pr, pa
  return pa, pr


def do_reset(low=2, startup=False, in_transaction=False, rand=False, phases=None):
  """Assert the pad reset between clock edges, then wait out the 8-cycle quiet period. `rand` marks a reset
  inside a random round: its bins count the state actually present when the reset is applied."""
  chip = d.top.chip
  if rand:
    hit("random_reset_mid_transaction" if d.cs == 0 else "random_reset_idle")
    if any(e.running for e in chip.engines):
      hit("random_reset_mid_run")
  if startup:
    hit("reset_startup")
  else:
    if any(e.running for e in chip.engines):
      hit("reset_mid_run_engine_running")
    if chip.err:
      hit("reset_mid_run_err_set")
    if any(f.level() for f in chip.txf + chip.rxf):
      hit("reset_mid_run_fifo_nonempty")
    if any(l.mode != "off" for l in chip.lanes):
      hit("reset_mid_run_lane_enabled")
  d.reset(low=low, quiet=10, in_transaction=in_transaction, phases=phases or pick_phases(low))
  hit("reset_quiet_8")
  track_imem(d.top)


def pad_noise(rate=0.2, uio_mask=0x07):
  """Hook: random ui_in[7:3] and random uio drive values; returns the hook to remove later."""
  def cb(dd, r):
    if rng.random() < rate:
      dd.ui_hi = rng.randrange(256) & 0xF8
      dd.env[0] = uio_mask
      dd.env[1] = rng.randrange(256)
      dd.env[2] = 0
  d.hooks.append(cb)
  return cb


def stop_noise(cb):
  d.hooks.remove(cb)
  d.ui_hi = 0
  d.env[:] = [0, 0, 0, 0]


# ---------------------------------------------------------------- decoders for protocol checks
def uart_frames(bits, cyc):
  out = []
  i = 0
  n = len(bits)
  while i < n:
    while i < n and not (bits[i] == 0 and i > 0 and bits[i - 1] == 1):
      i += 1
    if i + 10 * cyc > n:
      break
    s = [bits[i + cyc // 2 + k * cyc] for k in range(10)]
    if s[0] == 0 and s[9] == 1:
      out.append(sum(b << j for j, b in enumerate(s[1:9])))
    i += 10 * cyc
  return out


def nrzi_unstuff_decode(levels, start_level):
  out = []
  prev = start_level
  ones = 0
  for lv in levels:
    if ones == 6:
      ones = 0
      prev = lv
      continue
    if lv == prev:
      out.append(1)
      ones += 1
    else:
      out.append(0)
      ones = 0
    prev = lv
  return out


def bits_lsb_first(data):
  return [(b >> i) & 1 for b in data for i in range(8)]


def measure_two_word_write():
  """Ticks from the first tick of a two-word TX-port write to the cycle of its second `we` strobe."""
  t = Top(LCT, DEPTH)
  dd = Driver(t, [])
  dd.reset()
  seen = []
  dd.hooks.append(lambda x, r: seen.append(x.n) if r["we"] else None)
  start = dd.n
  dd.write(0x7000, [0x100, 0x200])
  return seen[1] - 1 - start


# ---------------------------------------------------------------- directed scenarios
def sweep_regions():
  """Every address region read and written, reserved decodes, aliases, halted."""
  load(0, [0x11111111, 0x22222222, 0x33333333, 0x44444444])
  load(1, [0x55555555, 0x66666666])
  d.write(0x0C08, [0xA5A5A5A5])
  d.write(0x1804, [0x5A5A5A5A])
  assert rd_imem(0, 0, 4) == [0x11111111, 0x22222222, 0xA5A5A5A5, 0x44444444]
  d.read(0x0808, 1)
  d.read(0x1804, 1)
  d.write(0x2000, [0x3FF, 0x155, 0x2AA, 0x001])
  d.write(0x3000 + 4 * 5, [0x0F0])
  d.write(0x2204, [0x1AA])
  d.write(0x2604, [0x0F1])
  d.write(0x3A08, [0x2C3])
  d.write(0x2E0C, [0x1B2])
  d.write(0x0810, [0x0BADF00D])
  d.write(0x1C14, [0x0BADF00E])
  d.write(0x0C18, [0x0BADF00F])
  d.read(0x2000, 4)
  d.read(0x2404, 1)
  d.read(0x3000 + 4 * 5, 1)
  d.write(0x2000 + 4 * 127, [0x3C3])
  d.write(0x2000 + 4 * 64, [0x2D2])
  d.read(0x2000 + 4 * 64, 1)
  d.read(0x2000 + 4 * 127, 1)
  # engine registers, reserved offsets and indices
  reg(0x4004, 0x13)
  reg(0x4008, 3)
  reg(0x400C, 0x7F7F)
  d.read(0x4000, 15)
  reg(0x4104, 0x21)
  d.read(0x4100, 4)
  reg(0x4200, 1)
  d.read(0x4200, 1)
  reg(0x4F00, 0xFF)
  d.read(0x4F04, 1)
  reg(0x4010, 0xFF)
  reg(0x401C, 0xFF)
  reg(0x4040, 0xFF)
  reg(0x4020, 0xFF)
  d.read(0x4040, 1)
  # lane registers
  lct = isa_lctcfg(1, 2, 1, 2, 5)
  d.write(0x5000, [0x00020005, 0x31, lct, 0x2D5, 0x8005, 16, 0x48])
  d.read(0x5000, 15)
  reg(0x5100, 0x00010003)
  d.read(0x5100, 2)
  reg(0x5200, 1)
  d.read(0x5200, 1)
  d.read(0x5F04, 1)
  reg(0x5020, 0x1234)
  reg(0x503C, 1)
  reg(0x501C, 1)
  d.read(0x5040, 1)
  # crossbar
  d.write(0x6000, [((p % 2) + 1) | ((p % 8) << 2) for p in range(15)])
  d.write(0x6040, [i % 13 for i in range(16)])
  d.read(0x6000, 4)
  d.read(0x6038, 3)
  d.read(0x6040, 4)
  d.read(0x607C, 2)
  reg(0x603C, 7)
  reg(0x6080, 0xFF)
  reg(0x6FFC, 0xFF)
  d.read(0x6FFC, 1)
  # FIFO ports: TX-port reads, RX-port writes and empty RX-port reads, three per engine index
  for e in range(2):
    for _ in range(3):
      d.read(0x7000 + 0x10 * e, 1)
      reg(0x7004 + 0x10 * e, 5)
      d.read(0x7004 + 0x10 * e, 1)
  d.read(0x7008, 1)
  d.read(0x700C, 1)
  reg(0x7008, 1)
  d.read(0x7020, 1)
  reg(0x7030, 2)
  d.read(0x7100, 1)
  reg(0x7104, 1)
  d.read(0x7F00, 1)
  reg(0x7FFC, 1)
  reg(0x7110, 1)
  with Src("src_rx_underflow", 8):
    d.read(0x7004, 1)
  d.read(0x7014, 1)
  # chip registers
  d.read(0x8000, 4)
  reg(0x8000, 0xFFFFFFFF)
  reg(0x8010, 5)
  reg(0x8014, 1)
  d.read(0x8014, 1)
  d.read(0x8FFC, 1)
  clear_err()
  clear_irq()
  # regions 9..F
  for r in range(9, 16):
    reg((r << 12) | 0x004, 0x1234)
    d.read((r << 12) | 0x004, 1)
  d.read(0xF000, 1)
  readback()


def isa_lctcfg(a, b, s1, s2, k):
  return a | (b << 4) | (s1 << 8) | (s2 << 10) | (k << 16)


def gating_and_running_reads():
  """Writes while running are gated with sticky errors; every region reads state while running."""
  load(0, [setp("pins", 5), jmp(0)])
  load(1, [setp("pins", 6), jmp(0)])
  define_imem(0, 0, 3)
  define_imem(1, 0, 3)
  d.write(0x2000, [0x3FF, 0x155])
  reg(0x5008, isa_lctcfg(1, 2, 1, 2, 5))
  reg(0x5000, 0x00020005)
  reg(0x6004, 5)
  reg(0x6044, 3)
  d.write(0x7000, [0x1])
  d.write(0x7010, [0x2])
  run_e(0)
  d.idle(4)
  for q in range(3):
    with Src("src_imem_wr_run", 0):
      reg(0x0004, 0xDEADBEEF - q)
    with Src("src_lct_wr_run", 1):
      reg(0x2004, 0x2AA - 0x40 * q)
    with Src("src_cfg_lane_gated", 2):
      reg(0x500C, 0x1A5 + q)
    with Src("src_cfg_engine_gated", 2):
      reg(0x4008, 7 + q)
    with Src("src_cfg_xbar_gated", 2):
      reg(0x6008, [0x5, 0x6, 0x9][q])
  with Src("src_cfg_engine", 2):
    reg(0x4000, 3)
  with Src("src_cfg_engine", 2):
    reg(0x4000, 4)
  reg(0x4004, 5)
  reg(0x5010, 0x1234)
  reg(0x6048, 9)
  reg(0x2008, 0x111)
  reg(0x1000 + 4, jmp(0, delay=1))
  clear_err()
  # reads while running: imem returns 0, everything else returns stored state
  d.read(0x0000, 2)
  d.read(0x1000, 2)
  d.read(0x2000, 2)
  d.read(0x3000, 1)
  d.read(0x4000, 3)
  d.read(0x4020, 2)
  d.read(0x5000, 3)
  d.read(0x6000, 3)
  d.read(0x6040, 3)
  d.read(0x7000, 1)
  d.read(0x8000, 4)
  halt_e(0)
  run_e(1)
  d.idle(3)
  with Src("src_cfg_xbar_gated", 2):
    reg(0x6000, 1)
  d.read(0x1000, 2)
  d.read(0x0000, 2)
  d.read(0x6000, 2)
  halt_e(1)
  readback()


def stepend_writes():
  """Host writes accepted in the cycle a single step completes (running_end), one per target kind, on both
  engines and in two passes with different data so each kind is hit several times."""
  load(0, [setp("pins", 1), jmp(0)])
  load(1, [setp("pins", 2), jmp(0)])
  reg(0x4008, 700)
  reg(0x4108, 700)

  def cond_for(e):
    eng = d.top.chip.engines[e]
    return lambda: (not eng.running) or (eng.stepping and eng.div_cnt + 3 == eng.div() - 1)

  for q in range(2):
    for e in range(2):
      cases = [
        (0x1000 * e + 4 * (9 + q), 0xCAFEF00D + q),
        (0x2000 + 0x1000 * e + 4 * (3 + q), [0x155, 0x2AA][q]),
        (0x500C + 0x100 * e, [0x555, 0x2AA][q]),
        (0x4004 + 0x100 * e, lambda e=e: d.top.chip.engines[e].pc),
        (0x4008 + 0x100 * e, 701 + 2 * q + e),
        (0x6008, [0x5, 0x6, 0x9, 0xA][2 * q + e]),
      ]
      for addr, val in cases:
        step_e(e)
        d.write(addr, [val() if callable(val) else val], hooks={6: cond_for(e)})
        d.idle(4)
        assert not d.top.chip.engines[e].running
  readback()


def fifo_scenarios():
  """TX FIFO full with staging drop, RX overflow, PUSH other overflow, drains."""
  # host fills TX0 and TX1 beyond depth; the extra word is dropped at commit
  with Src("src_tx_overflow_staging", 7):
    d.write(0x7000, list(range(0x10, 0x10 + DEPTH + 3)))
  d.status()
  d.read(0x800C, 1)
  d.write(0x7010, list(range(0x20, 0x20 + DEPTH + 3)))
  d.status()
  # engines drain their own TX FIFO with PULL
  load(0, [asm("PULL", isa.pull(), 0), asm("OUT", isa.shift_operand(isa.OUT_DSTS["x"], 32)), jmp(0)])
  load(1, [asm("PULL", isa.pull(), 0), asm("OUT", isa.shift_operand(isa.OUT_DSTS["y"], 32)), jmp(0)])
  run_e(0)
  run_e(1)
  d.idle(30)
  halt_e(0)
  halt_e(1)
  d.read(0x4020, 6)
  d.read(0x4120, 6)
  # engine PUSH to own RX overflows, both engines
  loop = lambda e: [
    asm("ADD", isa.add_operand("x", 1)),
    asm("MOV", isa.mov("isr", "none", "x")),
    asm("PUSH", isa.push(block=False)),
    jmp(0),
  ]
  load(0, loop(0))
  load(1, loop(1))
  reg(0x4004, 0)
  reg(0x4104, 0)
  with Src("src_rx_overflow_engine", 6):
    run_e(0)
    run_e(1)
    d.idle(40)
    halt_e(0)
    halt_e(1)
  d.read(0x7004, DEPTH)
  d.read(0x7014, DEPTH)
  with Src("src_rx_underflow", 8):
    d.read(0x7004, DEPTH + 1)
  d.read(0x7014, 1)
  clear_err()
  # PUSH other into a full TX FIFO from the engine side
  load(0, [
    asm("ADD", isa.add_operand("x", 1)),
    asm("MOV", isa.mov("isr", "none", "x")),
    asm("PUSH", isa.push(block=False, other=True)),
    jmp(0),
  ])
  reg(0x4004, 0)
  with Src("src_tx_overflow_engine", 7):
    run_e(0)
    d.idle(30)
    halt_e(0)
  readback()
  # blocking PUSH other stalls; the host word waits for an engine-free cycle
  load(0, [
    asm("ADD", isa.add_operand("x", 1)),
    asm("MOV", isa.mov("isr", "none", "x")),
    asm("PUSH", isa.push(block=True, other=True)),
    jmp(0),
  ])
  load(1, [asm("PULL", isa.pull()), jmp(0)])
  reg(0x4004, 0)
  reg(0x4104, 0)
  run_e(0)
  d.idle(20)
  d.write(0x7010, [0x77])
  d.idle(5)
  run_e(1)
  d.idle(40)
  d.write(0x7010, [0x78])
  d.idle(20)
  halt_e(0)
  halt_e(1)
  readback()


def push256_scenario(k_commit, p):
  """256-instruction PUSH-other program on engine p at DIV 1 against a continuous consumer on engine 1 - p: the
  staged-word races of TX FIFO 1 - p. Variant A drops three staged words; variant B runs three times."""
  c = 1 - p
  reg(0x400C + 0x100 * c, 0x40)  # autopull, threshold 32
  load(c, [asm("OUT", isa.shift_operand(isa.OUT_DSTS["pc"], 32))])
  d.write(0x1000 * p, [asm("PUSH", isa.push(block=False, other=True))] * 256)
  reg(0x4008 + 0x100 * p, 1)
  reg(0x4008 + 0x100 * c, 1)
  reg(0x4004 + 0x100 * p, 0)
  run_e(c)
  run_e(p)
  # variant A: the staged word waits for a cycle without an engine push; later words are dropped
  with Src("src_tx_overflow_staging", 7):
    d.write(0x7000 + 0x10 * c, [0x1100, 0x2200, 0x3300, 0x4400])
  d.status()
  for _ in range(3):
    d.read(0x800C, 1)
  d.status()
  halt_e(p)
  d.idle(4)
  d.read(0x800C, 1)
  halt_e(c)
  clear_err()
  # variant B: one instruction without a push, aligned so the second write commits in that cycle
  reg(0x1000 * p + 4 * 255, jmp(0))
  eng_p = d.top.chip.engines[p]
  for q in range(3):
    reg(0x4004 + 0x100 * p, 0)
    reg(0x4004 + 0x100 * c, 0)
    run_e(c)
    run_e(p)
    while (eng_p.pc + k_commit) % 256 != 255:
      d.tick(sck=0)
    d.write(0x7000 + 0x10 * c, [(0x33 + q) << 8, (0x44 + q) << 8])
    d.idle(8)
    halt_e(p)
    halt_e(c)
    d.idle(4)
  readback()


def protocol_uart():
  """UART TX (8N1, LSB first) on uio[0] looped into an engine-1 UART RX; both checked."""
  bit_ticks, div = 8, 4
  xbar_owners({7: (0, 0)})
  xbar_insel({(1, 0): 5})
  reg(0x4008, div)
  reg(0x4108, div)
  reg(0x410C, 0x4800)
  load(0, [
    setp("pindirs", 1),
    setp("pins", 1),
    asm("PULL", isa.pull()),
    setp("x", 7),
    setp("pins", 0, delay=bit_ticks - 1),
    asm("OUT", isa.shift_operand(isa.OUT_DSTS["pins"], 1), delay=bit_ticks - 2),
    jmp(5, "x--"),
    setp("pins", 1, delay=bit_ticks - 2),
    jmp(2),
  ])
  load(1, [
    asm("WAIT", isa.wait(0, "pin", 0)),
    setp("x", 7, delay=10),
    asm("IN", isa.shift_operand(isa.IN_SRCS["pins"], 1), delay=bit_ticks - 2),
    jmp(2, "x--"),
    asm("WAIT", isa.wait(1, "pin", 0)),
    jmp(0),
  ])
  data = [0xA5, 0x3C, 0xFF]
  d.write(0x7000, data[:2])
  run_e(1)
  rec = Rec()
  run_e(0)
  d.write(0x7000, [data[2]])
  d.idle(20 * bit_ticks * div)
  trace = rec.stop()
  frames = uart_frames([t[1] & 1 for t in trace], bit_ticks * div)
  assert frames[:3] == data, frames
  hit("uart_tx_ok")
  words = list(d.top.chip.rxf[1].words)
  assert [w >> 24 for w in words[:3]] == data[:DEPTH][:3], words
  hit("uart_rx_loopback_ok")
  halt_e(0)
  halt_e(1)
  d.read(0x7014, min(len(words), DEPTH))
  readback()


def protocol_spi_master():
  """SPI master, mode 0 (MOSI changes while SCK is low, sampled on the rising edge), on uo_out[2:0]."""
  xbar_owners({0: (0, 0), 1: (0, 1), 2: (0, 2)})
  reg(0x4008, 2)
  load(0, [
    setp("pins", 4),
    asm("PULL", isa.pull()),
    setp("x", 15),
    setp("pins", 0, delay=3),
    asm("OUT", isa.shift_operand(isa.OUT_DSTS["pins"], 2), delay=3),
    jmp(4, "x--"),
    setp("pins", 4, delay=3),
    jmp(1),
  ])
  data = [0x9B, 0x62]
  words = []
  for b in data:
    w = 0
    for j in range(8):
      bit = (b >> (7 - j)) & 1
      w |= (bit | 0) << (4 * j)
      w |= (bit | 2) << (4 * j + 2)
    words.append(w)
  d.write(0x7000, words)
  rec = Rec()
  run_e(0)
  d.idle(700)
  trace = rec.stop()
  got = []
  cur = 0
  nb = 0
  prev_sck = 0
  for t in trace:
    uo = t[0]
    sck, cs, mosi = (uo >> 1) & 1, (uo >> 2) & 1, uo & 1
    if sck and not prev_sck and not cs:
      cur = (cur << 1) | mosi
      nb += 1
      if nb == 8:
        got.append(cur)
        cur, nb = 0, 0
    prev_sck = sck
  assert got[:2] == data, got
  hit("spi_master_mode0_ok")
  halt_e(0)
  readback((0,))


def protocol_i2c():
  """I2C START, address byte, ACK clock, STOP with open-drain pull-down on uio[2] (SDA) and uio[3] (SCL)."""
  xbar_owners({9: (1, 0), 10: (1, 1)})
  reg(0x4108, 4)
  prog = [setp("pins", 0), setp("pindirs", 0, delay=3), setp("pindirs", 1, delay=3), setp("pindirs", 3, delay=3)]
  byte = 0xA5
  for i in range(7, -1, -1):
    sda = 0 if (byte >> i) & 1 else 1
    prog += [setp("pindirs", sda | 2, delay=3), setp("pindirs", sda, delay=3), setp("pindirs", sda | 2, delay=3)]
  prog += [setp("pindirs", 2, delay=3), setp("pindirs", 0, delay=3), setp("pindirs", 2, delay=3)]
  prog += [setp("pindirs", 3, delay=3), setp("pindirs", 1, delay=3), setp("pindirs", 0, delay=3)]
  prog += [jmp(len(prog))]
  load(1, prog)
  rec = Rec()
  run_e(1)
  d.idle(len(prog) * 16 + 80)
  trace = rec.stop()
  sda_p, scl_p = 1, 1
  starts = stops = 0
  bits = []
  in_byte = False
  for t in trace:
    sda, scl = (t[3] >> 2) & 1, (t[3] >> 3) & 1
    if scl and scl_p and sda_p and not sda:
      starts += 1
      bits = []
      in_byte = True
    elif scl and scl_p and not sda_p and sda:
      stops += 1
      in_byte = False
    elif scl and not scl_p and in_byte:
      bits.append(sda)
    sda_p, scl_p = sda, scl
  assert starts >= 1 and stops >= 1
  hit("i2c_start")
  hit("i2c_stop")
  assert sum(b << (7 - i) for i, b in enumerate(bits[:8])) == byte, bits
  hit("i2c_byte_ok")
  halt_e(1)
  readback((1,))


NRZI_TX_OUTMAP = 0b110 | (0b101 << 3)


def lct_entry(next_state, out_sym, adv, cnt_op, event=0):
  return (next_state << 6) | (out_sym << 4) | (adv << 3) | (cnt_op << 1) | event


def lct_index(state, sel2, sel1, sel0):
  return (state << 3) | (sel2 << 2) | (sel1 << 1) | sel0


def nrzi_stuff_tx_table():
  table = [0] * 16
  for level in (0, 1):
    for b in (0, 1):
      table[lct_index(level, 0, 1, b)] = lct_entry(1 - level, 1 - level, 0, 2)
      if b == 1:
        table[lct_index(level, 0, 0, 1)] = lct_entry(level, level, 1, 1)
      else:
        table[lct_index(level, 0, 0, 0)] = lct_entry(1 - level, 1 - level, 1, 2)
  return table


HUNT = 2


def nrzi_unstuff_rx_table():
  table = [0] * 24
  for sel1 in (0, 1):
    table[lct_index(HUNT, 0, sel1, 0)] = lct_entry(HUNT, 0, 0, 2)
    table[lct_index(HUNT, 0, sel1, 1)] = lct_entry(1, 0, 1, 2)
  for level in (0, 1):
    for a in (0, 1):
      table[lct_index(level, 0, 1, a)] = lct_entry(a, 0, 0, 2)
      if a == level:
        table[lct_index(level, 0, 0, a)] = lct_entry(level, 1, 1, 1)
      else:
        table[lct_index(level, 0, 0, a)] = lct_entry(a, 0, 1, 2)
  return table


def lane_setup(t, P, s_rx):
  """Lane t transmits on uio[1:0], the other lane receives on uio[0] (crossbar input of its engine)."""
  r = 1 - t
  d.env[2] = 0x01  # idle line is pulled low while the lane TX has released it
  xbar_owners({7: (t, 0), 8: (t, 1)})
  xbar_insel({(r, 0): 5})
  d.write(0x2000 + 0x1000 * t, nrzi_stuff_tx_table())
  d.write(0x2000 + 0x1000 * r, nrzi_unstuff_rx_table())
  cfg = isa_lctcfg(0, 1, 2, 0, 6)
  d.write(0x5000 + 0x100 * t, [P, 0x10, cfg, NRZI_TX_OUTMAP, 0, 1, 8 | (1 << 6)])
  d.write(0x5000 + 0x100 * r, [P | (s_rx << 16), 1 | (2 << 2) | (1 << 4), cfg, 0, 0, 1, 8 | (1 << 6)])


def protocol_lane(t):
  """Lane t NRZI TX with bit stuffing on uio[1:0], consuming TX FIFO t, looped into the other lane's RX (hunt for the
  sync byte), which pushes into RX FIFO 1 - t. The pad waveform and both FIFOs are checked."""
  r = 1 - t
  P = 4
  lane_setup(t, P, 2)
  load(t, [
    asm("LANE", isa.lane("tx")),
    asm("WAIT", isa.wait(1, "lane", isa.LANE_FLAGS["underrun"])),
    asm("LANE", isa.lane("disable")),
    jmp(3),
  ])
  load(r, [asm("LANE", isa.lane("state", HUNT)), asm("LANE", isa.lane("rx")), jmp(2)])
  data = [0x80, 0xFF, 0x3C, 0xA7][:DEPTH]
  d.write(0x7000 + 0x10 * t, data)
  run_e(r)
  rec = Rec()
  run_e(t)
  d.idle(70 * P)
  trace = rec.stop()
  line = [x[1] & 1 for x in trace]
  first = next(i for i in range(1, len(line)) if line[i] != line[i - 1])
  levels = [line[i] for i in range(first + P // 2, len(line), P)]
  bits = nrzi_unstuff_decode(levels, 0)
  need = bits_lsb_first(data)
  assert bits[:len(need)] == need, (bits[:len(need)], need)
  hit("lane_nrzi_tx_ok_l%d" % t)
  assert d.top.chip.txf[t].level() == 0 and not d.top.chip.txf[t].host_pending
  hit("lane_tx_consumed_l%d" % t)
  if any(levels[i:i + 7] == [1] * 7 for i in range(len(levels) - 6)):
    hit("lane_nrzi_stuff_seen_l%d" % t)
  got = list(d.top.chip.rxf[r].words)
  assert [w >> 24 for w in got] == data, (got, data)
  hit("lane_rx_loopback_ok_l%d" % r)
  halt_e(t)
  halt_e(r)
  d.read(0x7004 + 0x10 * r, len(got))
  d.env[2] = 0
  readback()


def lane_rx_overflow(t):
  """Lane 1 - t RX into a full RX FIFO drops the word with rx_overflow; an engine PULL or PUSH against an owned FIFO sets fifo_own."""
  r = 1 - t
  P = 16
  lane_setup(t, P, 8)
  load(t, [asm("LANE", isa.lane("tx")), asm("PULL", isa.pull(block=False)),
           asm("WAIT", isa.wait(1, "lane", isa.LANE_FLAGS["underrun"])), asm("LANE", isa.lane("disable")), jmp(4)])
  load(r, [asm("LANE", isa.lane("state", HUNT)), asm("LANE", isa.lane("rx")),
           asm("PUSH", isa.push(block=False)), jmp(3)])
  data = [0x80, 0xFF, 0x3C, 0xA7, 0x55, 0x99, 0x66, 0x5A]
  d.write(0x7000 + 0x10 * t, data[:DEPTH])
  with Src("src_fifo_own_push_e%d" % r, 10):
    run_e(r)
    d.idle(10)
  with Src("src_fifo_own_pull_e%d" % t, 10):
    run_e(t)
    d.idle(40)
  with Src("src_rx_overflow_lane_l%d" % r, 6):
    d.write(0x7000 + 0x10 * t, data[DEPTH:DEPTH + 3])
    d.idle(int(P * 12 * (DEPTH + 4)))
  halt_e(t)
  halt_e(r)
  d.read(0x7004 + 0x10 * r, DEPTH)
  d.env[2] = 0
  readback()


def irq_scenario():
  prog0 = [asm("IRQ", isa.irq("set", i), delay=1) for i in range(8)]
  prog0 += [asm("IRQ", isa.irq("clear", 3)), asm("IRQ", isa.irq("wait", 4)), jmp(10)]
  load(0, prog0)
  load(1, [asm("WAIT", isa.wait(1, "irq", 6)), asm("IRQ", isa.irq("clear", 4)), jmp(2)])
  reg(0x4008, 2)
  run_e(0)
  d.idle(80)
  d.status()
  d.read(0x8008, 1)
  clear_irq(0x03)
  d.read(0x8008, 1)
  run_e(1)
  d.idle(60)
  d.read(0x8008, 1)
  clear_irq(0xFF)
  d.read(0x8008, 1)
  halt_e(0)
  halt_e(1)
  readback()


def error_sources():
  load(0, [31 << 27, jmp(0)])
  with Src("src_illegal", 3):
    run_e(0)
    d.idle(10)
    halt_e(0)
  with Src("src_bad_div", 4):
    reg(0x4008, 0)
  reg(0x4008, 1)
  with Src("src_lane_cfg", 5):
    reg(0x5000, 0)
  reg(0x5000, 1)
  with Src("src_cfg_engine", 2):
    reg(0x4000, 3)
  with Src("src_cfg_lane", 2):
    reg(0x5008, 0)
  with Src("src_cfg_xbar", 2):
    reg(0x6000, 3)
  with Src("src_cfg_xbar", 2):
    reg(0x6040, 13)
  with Src("src_spi_err", 9):
    d.raw([0x99, 0x00])
    d.idle(8)
  with Src("src_spi_err", 9):
    d.raw([0x00])
    d.idle(8)
  reg(0x6000, 0)
  reg(0x6040, 0)
  readback((0,))


def pad_sweep():
  """Every output pad and enable toggles; engine inputs mirror every input pad to an output pad."""
  xbar_owners(dict([(p, (0, p)) for p in range(7)] + [(p, (1, p - 7)) for p in range(7, 15)]))
  load(0, [setp("pins", 0x7F, delay=2), setp("pins", 0, delay=2), setp("pins", 0x2A, delay=2),
           setp("pins", 0x55, delay=2), jmp(0)])
  load(1, [setp("pindirs", 0xFF, delay=2), setp("pins", 0xFF, delay=2), setp("pins", 0, delay=2),
           setp("pins", 0xAA, delay=2), setp("pins", 0x55, delay=2), setp("pindirs", 0x0F, delay=2),
           setp("pindirs", 0xF0, delay=2), setp("pindirs", 0, delay=2), jmp(0)])
  run_e(0)
  run_e(1)
  d.idle(240)
  halt_e(0)
  halt_e(1)
  # mirror: engine 1 pads 5..12 to uo_out[6:0], engine 0 pads 0..7 to uio[7:3]
  xbar_owners(dict([(p, (1, p)) for p in range(7)] + [(p, (0, p - 7)) for p in range(10, 15)]))
  xbar_insel(dict([((0, l), l) for l in range(8)] + [((1, l), 5 + l) for l in range(8)]))
  load(0, [setp("pindirs", 0xF8), asm("MOV", isa.mov("pins", "none", "pins")), jmp(1)])
  load(1, [asm("MOV", isa.mov("pins", "none", "pins")), jmp(0)])
  reg(0x4004, 0)
  reg(0x4104, 0)
  noise = pad_noise(0.35, 0x07)
  run_e(0)
  run_e(1)
  d.idle(400)
  halt_e(0)
  halt_e(1)
  stop_noise(noise)
  hit("pad_mirror_inputs")
  readback()


def rx_race(e):
  """Host RX-port read racing a lane-free engine push into the empty FIFO e: sweeps the push cycle across
  the re strobe, covering the same-cycle push (peek sees empty) and the late word (pop sees data). One full sweep,
  then two short sweeps around the race so the corner is hit repeatedly."""
  port = 0x7004 + 0x10 * e
  load(e, [asm("WAIT", isa.wait(1, "pin", 0)), asm("PUSH", isa.push(block=False)),
           asm("WAIT", isa.wait(0, "pin", 0)), jmp(0)])
  xbar_insel({(e, 0): 0})
  run_e(e)
  d.idle(10)
  seen = []

  def rec(dd, r):
    if r["re"]:
      seen.append(dd.n - 1)
  d.hooks.append(rec)
  begin = d.n
  d.read(port, 1)
  d.hooks.remove(rec)
  k_re = seen[0] - begin
  for js in (range(-14, 9), range(-3, 4), range(-3, 4)):
    for j in js:
      while d.top.chip.rxf[e].level():
        d.read(port, 1)
      d.idle(8)
      state = {"t": d.n + k_re + j}

      def cb(dd, r):
        if dd.n == state["t"]:
          dd.ui_hi = 0x08
      d.hooks.append(cb)
      d.read(port, 1)
      d.hooks.remove(cb)
      d.ui_hi = 0
      d.idle(10)
  while d.top.chip.rxf[e].level():
    d.read(port, 1)
  halt_e(e)
  readback((e,))


RESET_PLAN = [(1, 1, 1), (1, 1, 95), (1, 95, 95), (1, 40, 60), (1, 2, 3), (1, 90, 94), (1, 94, 95),
              (2, 1, 1), (2, 95, 95), (2, 95, 1), (2, 1, 95), (2, 60, 20), (3, 95, 1), (3, 1, 95)]


def reset_phase_sweep():
  """Pad rst_n asserted and released at different times within the clock period, one-clock assertions included,
  with state to lose each time: an engine running, ERR set, a TX FIFO word."""
  for low, pa, pr in RESET_PLAN:
    load(0, [setp("pins", 1), jmp(0)])
    run_e(0)
    d.write(0x7010, [low])
    reg(0x5000, 0)
    do_reset(low=low, phases=(pa, pr))
    d.read(0x8000, 4)
    d.read(0x4000, 1)


def reset_midrun():
  """Reset asserted between clock edges with changed state: engines running, ERR set, FIFOs and a lane active."""
  load(0, [setp("pins", 1), jmp(0)])
  load(1, [asm("PULL", isa.pull()), jmp(0)])
  xbar_owners({7: (0, 0)})
  d.write(0x7010, [1, 2])
  run_e(0)
  run_e(1)
  d.idle(10)
  reg(0x5000, 0)
  d.write(0x7010, [3])
  do_reset(low=1)
  d.read(0x8000, 4)
  d.read(0x4000, 1)
  # lane active, RX FIFO non-empty, reset held several cycles
  P = 4
  d.write(0x2000, nrzi_stuff_tx_table())
  d.write(0x5000, [P, 1, isa_lctcfg(0, 1, 2, 0, 6), NRZI_TX_OUTMAP, 0, 1, 8 | (1 << 6)])
  xbar_owners({7: (0, 0), 8: (0, 1)})
  load(0, [asm("LANE", isa.lane("tx")), jmp(1)])
  d.write(0x7000, [0xFF, 0x0F])
  d.write(0x7010, [0x5, 0x6])
  run_e(0)
  d.idle(60)
  do_reset(low=3)
  d.read(0x8000, 4)
  d.read(0x5000, 2)


# ---------------------------------------------------------------- random programs
def rnd_instr(n, allow_other=True, bias=None):
  if bias == "push_other" and rng.random() < 0.55:
    return asm("PUSH", isa.push(iffull=rng.random() < 0.1, block=rng.random() < 0.3, other=True), rng.choice([0, 0, 0, 1, 2]))
  if bias == "own_push" and rng.random() < 0.5:
    return asm("PUSH", isa.push(iffull=rng.random() < 0.1, block=rng.random() < 0.4), rng.choice([0, 0, 1, 2]))
  if bias == "pull" and rng.random() < 0.5:
    return asm("PULL", isa.pull(ifempty=rng.random() < 0.1, block=rng.random() < 0.5), rng.choice([0, 0, 1]))
  r = rng.random()
  delay = rng.choice([0, 0, 0, 1, 2, 3, 31 if rng.random() < 0.05 else 0])
  side = None
  if rng.random() < 0.2:
    side = (rng.randrange(2), rng.randrange(2))
  if r < 0.03:
    return rng.randrange(11, 32) << 27 | rng.randrange(1 << 19)
  op = rng.choice(["JMP", "JMP", "WAIT", "IN", "OUT", "PUSH", "PULL", "MOV", "MOV", "SET", "SET", "ADD", "LANE", "IRQ"])
  if op == "JMP":
    cond = rng.randrange(0, 10 if rng.random() < 0.95 else 16)
    operand = (rng.randrange(8) << 12) | (cond << 8) | rng.randrange(n)
  elif op == "WAIT":
    src = rng.choice([0, 0, 1, 2, 2])
    operand = (rng.randrange(2) << 18) | (src << 16) | (rng.randrange(8 if src != 2 or rng.random() < 0.1 else 4) << 13) | (rng.randrange(2) << 12)
  elif op == "IN":
    operand = (rng.choice([0, 1, 2, 3, 0, 1, 5]) << 16) | rng.randrange(32)
  elif op == "OUT":
    operand = (rng.choice([0, 1, 2, 3, 4, 0, 1, 6]) << 16) | rng.randrange(32)
  elif op == "PUSH":
    operand = (rng.randrange(2) << 18) | (rng.randrange(2) << 17) | ((rng.randrange(2) if allow_other else 0) << 16)
  elif op == "PULL":
    operand = (rng.randrange(2) << 18) | (rng.randrange(2) << 17)
  elif op == "MOV":
    dst = rng.choice([0, 1, 2, 3, 4, 5, 6, 7, 10, 11, 8])
    src = rng.choice([0, 1, 2, 3, 4, 5, 6, 7, 9, 10, 11])
    operand = (dst << 15) | (rng.choice([0, 0, 1, 2, 3]) << 13) | (src << 9)
  elif op == "SET":
    operand = (rng.choice([0, 1, 2, 3, 4, 0, 1, 5]) << 16) | rng.randrange(1 << 16)
    if rng.random() < 0.5:
      operand = (operand & ~0xFFFF) | rng.randrange(256)
  elif op == "ADD":
    operand = (rng.randrange(2) << 18) | rng.randrange(1 << 16)
  elif op == "LANE":
    operand = (rng.choice([0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 1, 2, 3, 10]) << 15) | rng.randrange(16)
  else:
    operand = (rng.randrange(4) << 17) | rng.randrange(8)
  s = 0
  if side is not None:
    s = 0b100 | (side[1] << 1) | side[0]
  return (isa.OPCODES[op] << isa.OP_SHIFT) | (delay << isa.DELAY_SHIFT) | (s << isa.SIDE_SHIFT) | operand


def rnd_program(n, bias=None, e=0):
  words = [rnd_instr(n, bias=bias) for _ in range(n - 1)]
  if bias == "slow_push":
    k = rng.randrange(n - 1)
    words[k] = asm("PUSH", isa.push(block=False), rng.choice([0, 0, 2]))
    push_idx[e] = k
  words.append(jmp(0))
  return words


def rnd_lct_words(n):
  return [rng.randrange(1 << 10) for _ in range(n)]


def random_program_round(idx):
  rng.seed(SEED * 100003 + idx * 7919 + DEPTH * 16 + LCT)
  mode = idx % 3  # 0 generic, 1 PUSH-other pusher against a PULL consumer, 2 both engines PUSH into their own RX FIFO
  pusher = (idx // 3) % 2
  for e in range(2):
    n = rng.randrange(8, 20)
    bias = None
    if mode == 1:
      bias = "push_other" if e == pusher else "pull"
    elif mode == 2:
      bias = "slow_push"
    load(e, rnd_program(n, bias, e))
    prog_len[e] = n
    div = 1 if (mode == 1 and e == pusher) else rng.choice([1, 1, 2, 3, 5])
    reg(0x4008 + 0x100 * e, div)
    reg(0x400C + 0x100 * e, rng.randrange(1 << 15) & 0x7F7F)
    p = rng.randrange(1, 7)
    d.write(0x5000 + 0x100 * e, [p | (rng.randrange(p) << 16) if rng.random() < 0.9 else rng.randrange(1 << 20)])
    a = rng.randrange(8)
    b = (a + rng.randrange(1, 8)) % 8
    d.write(0x5004 + 0x100 * e, [rng.choice([0, 1, 2]) | (rng.randrange(3) << 2) | (rng.randrange(1, 6) << 4)])
    d.write(0x5008 + 0x100 * e, [isa_lctcfg(a, b, rng.randrange(4), rng.randrange(4), rng.randrange(1, 6))])
    d.write(0x500C + 0x100 * e, [rng.randrange(1 << 12), rng.randrange(1 << 32), rng.randrange(1, 33), rng.randrange(1 << 7)])
    d.write(0x2000 + 0x1000 * e, rnd_lct_words(16))
  lo = rng.randrange(0, 8)
  d.write(0x6000 + 4 * lo, [owner_word(rng.randrange(2), rng.randrange(8)) for _ in range(rng.randrange(4, 8))])
  d.write(0x6040, [rng.randrange(13) for _ in range(rng.randrange(8, 16))])
  noise = pad_noise(0.15, rng.randrange(256))
  d.noise = rng
  d.write(0x7000, [rng.randrange(1 << 32) for _ in range(rng.randrange(1, DEPTH + 1))])
  d.write(0x7010, [rng.randrange(1 << 32) for _ in range(rng.randrange(1, DEPTH + 1))])
  rnd["run"] = [0, 0]
  rnd["noise"] = 0
  rnd["regions"] = set()
  rnd["on"] = True
  run_e(0)
  run_e(1)
  focus = {1: ("tx", 1 - pusher), 2: ("rx", rng.randrange(2))}.get(mode)
  for _ in range(HOST_OPS):
    random_host_op(focus)
    d.idle(rng.choice([0, 0, 0, 1, 3, 8, 20]))
  for e in range(2):
    if rnd["run"][e] >= 20:
      hit("random_program_e%d" % e)
  if rnd["noise"] >= 20:
    hit("random_pad_noise")
  if len(rnd["regions"]) >= 5:
    hit("random_region_spread")
  rnd["on"] = False
  print("ROUND", idx, "mode", mode, "regions", len(rnd["regions"]), "run", rnd["run"], "noise", rnd["noise"])
  if idx % 2 == 1:
    # asynchronous reset with engines running and state non-reset, sometimes in the middle of a SPI byte
    mid = idx % 4 == 3
    if mid:
      d.begin()
      d.byte(0x03)
      for _ in range(rng.randrange(0, 40)):
        d.tick(sck=rng.randrange(2), mosi=rng.randrange(2))
    stop_noise(noise)
    d.noise = None
    do_reset(low=rng.randrange(1, 4), in_transaction=mid, rand=True)
    readback()
    d.read(0x7004, 1)
    d.read(0x7014, 1)
    return
  halt_e(0)
  halt_e(1)
  stop_noise(noise)
  d.noise = None
  d.idle(10)
  readback()
  d.read(0x7004, rng.randrange(1, DEPTH + 1))
  d.read(0x7014, rng.randrange(1, DEPTH + 1))
  clear_err()
  clear_irq()


def rnd_spi():
  """Random SPI timing inside the host bounds (pe_host_spi Timing contract: SCK phases at least 4 clocks, CS_n
  set-up and hold at least 2); gap 1 is the single-cycle CS_n high between back-to-back transactions."""
  return {"lo": rng.choice([4, 4, 4, 5, 7]), "hi": rng.choice([4, 4, 4, 6]), "pre": rng.choice([2, 3, 3, 5]),
          "post": rng.choice([2, 3, 3, 5]), "gap": rng.choice([1, 2, 3, 5])}


def rnd_word():
  return rng.choice([0, 0xFFFFFFFF, rng.randrange(1 << 32), rng.randrange(1 << 32), rng.randrange(1 << 10)])


def after_event(pred, extra):
  """Poll condition for a byte's last SCK rise: waits for a cycle in which pred() holds, then `extra` more
  cycles; gives up after 80 polls so a stopped engine cannot hang the transaction."""
  st = {"polls": 0, "left": None}

  def cond():
    st["polls"] += 1
    if st["left"] is None and pred():
      st["left"] = extra
    if st["left"] is not None:
      if st["left"] == 0:
        return True
      st["left"] -= 1
      return False
    return st["polls"] > 80
  return cond


def push_timed(e, k):
  """True while RX FIFO e is empty and engine e will execute a PUSH after k more clocks, so a peek whose
  SCK rise is issued now meets the push."""
  def pred():
    chip = d.top.chip
    eng = chip.engines[e]
    if not eng.running or chip.rxf[e].level() or eng.delay_cnt:
      return False
    if (eng.imem[eng.pc] >> isa.OP_SHIFT) != isa.OPCODES["PUSH"]:
      return False
    return eng.div() - 1 - eng.div_cnt == k
  return pred


def rnd_tx_write(e, kw):
  """TX port write burst, usually with its last SCK rise placed after an engine push into the same FIFO so the
  staging commit races the push."""
  n = rng.choice([1, 1, 2, DEPTH, DEPTH + 1])
  addr = 0x7000 + 0x10 * e + (rng.choice([1, 2, 3]) if rng.random() < 0.08 else 0)
  hooks = None
  if rng.random() < 0.6:
    hooks = {4 * n + 2: after_event(lambda: d.top.chip.txf[e].engine_pushed, rng.randrange(0, 7))}
  d.write(addr, [rnd_word() for _ in range(n)], hooks=hooks, **kw)


def rnd_rx_read(e, kw):
  """RX port read (peek at the dummy byte, pop at each offset-0 byte), usually timed after an engine push."""
  n = rng.choice([1, 1, 2, DEPTH, DEPTH + 1])
  addr = 0x7004 + 0x10 * e + (rng.choice([1, 2, 3]) if rng.random() < 0.08 else 0)
  hooks = None
  if rng.random() < 0.6:
    if rng.random() < 0.5:
      pred = lambda: bool(d.top.chip.rxf[e].pushes)
    else:
      pred = push_timed(e, rng.randrange(0, 9))
    hooks = {3: after_event(pred, 0)}
  d.read(addr, n, hooks=hooks, **kw)


def rnd_rx_race(e, kw):
  """Peek-and-pop of RX FIFO e racing a single-stepped PUSH: the engine is halted, the FIFO drained, the PC set to
  the program's PUSH and DIV chosen so that the step completes about when the read's dummy byte does; the read
  is released when the engine is k clocks from the push, k random, so the push lands before, at or after the peek."""
  e_base = 0x4000 + 0x100 * e
  d.write(e_base, [2], **kw)
  d.idle(4)
  d.write(e_base + 4, [push_idx[e]], **kw)
  for _ in range(DEPTH + 1):
    if d.top.chip.rxf[e].level():
      d.read(0x7004 + 0x10 * e, 1, **kw)
  rd = rnd_spi()
  t_poll = rd["pre"] + 31 * (rd["lo"] + rd["hi"]) + rd["lo"]
  d.write(e_base + 8, [t_poll + 25 + rng.randrange(0, 20)], **kw)
  d.write(e_base, [4], **kw)
  d.read(0x7004 + 0x10 * e, 1, hooks={3: after_event(push_timed(e, rng.randrange(0, 9)), 0)}, **rd)
  d.idle(rng.randrange(0, 4))
  d.write(e_base + 8, [rng.choice([1, 1, 2, 3])], **kw)
  d.write(e_base, [1], **kw)


def rnd_port_misc(kw):
  """TX-port reads, RX-port writes and the reserved region-0x7 offsets."""
  if rng.random() < 0.5:
    addr = 0x7000 + 0x10 * rng.randrange(2) + rng.choice([0, 4])
  else:
    addr = 0x7000 | (4 * rng.randrange(1024))
  if rng.random() < 0.5:
    d.read(addr, rng.choice([1, 1, 2]), **kw)
  else:
    d.write(addr, [rnd_word()], **kw)


def rnd_read(kw):
  region = rng.choice([0, 1, 2, 3, 4, 4, 5, 5, 6, 8, 8, 8, 9, 10, 11, 12, 13, 14, 15])
  n = rng.choice([1, 1, 1, 2, 3, 4])
  if region in (0, 1):
    cands = [i for i in sorted(loaded[region]) if all(i + k in loaded[region] for k in range(n + 1))]
    if cands:
      d.read(0x1000 * region + rng.choice([0, 0, 0x400, 0x800, 0xC00]) + 4 * rng.choice(cands), n, **kw)
      return
    region = 8
  if region in (2, 3):
    addr = 0x1000 * region + (rng.randrange(8) << 9) + 4 * rng.randrange(128)
  elif region in (4, 5):
    off = rng.choice(ENG_OFFS if region == 4 else LANE_OFFS) if rng.random() < 0.8 else 4 * rng.randrange(64)
    addr = (region << 12) | (rng.choice([0, 0, 0, 1, 1, 1, 2, 5, 15]) << 8) | off
  elif region == 6:
    addr = 0x6000 | rng.choice([4 * rng.randrange(16), 0x40 + 4 * rng.randrange(16), 0x3C, 4 * rng.randrange(1024)])
  elif region == 8:
    addr = 0x8000 | rng.choice([0, 4, 8, 0xC, 0x10, 4 * rng.randrange(1024)])
  else:
    addr = (region << 12) | (4 * rng.randrange(1024))
  d.read(addr, n, **kw)


def rnd_write(kw):
  """Write to the whole map. Values that would make an engine fetch an unloaded instruction word are avoided:
  instruction memory is written only past the program (or with its current word), and PC only inside it."""
  region = rng.choice([0, 1, 2, 3, 4, 4, 4, 5, 5, 6, 6, 8, 8, 9, 10, 11, 12, 13, 14, 15])
  chip = d.top.chip
  if region in (0, 1):
    e = region
    alias = rng.choice([0, 0, 0x400, 0x800, 0xC00])
    if rng.random() < 0.6:
      idx, val = rng.randrange(prog_len[e], 256), rnd_word()
    else:
      idx = rng.randrange(prog_len[e])
      val = chip.engines[e].imem[idx]
    d.write(0x1000 * e + alias + 4 * idx, [val], **kw)
  elif region in (2, 3):
    d.write(0x1000 * region + (rng.randrange(8) << 9) + 4 * rng.randrange(128), [rnd_word() for _ in range(rng.choice([1, 1, 2, 3]))], **kw)
  elif region == 4:
    e = rng.choice([0, 0, 0, 1, 1, 1, 2, 15])
    off = rng.choice([0x00, 0x04, 0x08, 0x0C, 0x04, 0x08] + list(ENG_OFFS)) if rng.random() < 0.9 else 4 * rng.randrange(64)
    if off == 0x00:
      val = rng.choice([1, 1, 2, 4, 4, 3, 5, 0])
    elif off == 0x04:
      val = rng.randrange(prog_len[e]) if e < 2 else rnd_word()
    elif off == 0x08:
      val = rng.choice([0, 1, 1, 2, 3, 5])
    else:
      val = rnd_word()
    d.write(0x4000 | (e << 8) | off, [val], **kw)
  elif region == 5:
    e = rng.choice([0, 0, 0, 1, 1, 1, 2, 15])
    off = rng.choice(LANE_OFFS) if rng.random() < 0.9 else 4 * rng.randrange(64)
    val = rng.randrange(1, 7) if off == 0 and rng.random() < 0.9 else rnd_word()
    d.write(0x5000 | (e << 8) | off, [val], **kw)
  elif region == 6:
    if rng.random() < 0.5:
      d.write(0x6000 + 4 * rng.randrange(16), [owner_word(rng.randrange(2), rng.randrange(8)) if rng.random() < 0.9 else rnd_word()], **kw)
    elif rng.random() < 0.8:
      d.write(0x6040 + 4 * rng.randrange(16), [rng.randrange(13) if rng.random() < 0.9 else rnd_word()], **kw)
    else:
      d.write(0x6000 | (4 * rng.randrange(1024)), [rnd_word()], **kw)
  elif region == 8:
    off = rng.choice([0x04, 0x04, 0x08, 0x08, 0x00, 0x0C, 0x10, 4 * rng.randrange(1024)])
    d.write(0x8000 | off, [rnd_word()], **kw)
  else:
    d.write((region << 12) | (4 * rng.randrange(1024)), [rnd_word()], **kw)


def rnd_raw(kw):
  """Malformed SPI traffic: unknown command, a write cut inside a word, a read cut after its first data byte."""
  k = rng.randrange(3)
  addr = rng.choice([0x7000, 0x7004, 0x7010, 0x7014, 0x8000, 0x8004, 0x9000, 0x6040])
  if k == 0:
    d.raw([rng.choice([0x99, 0x00, 0xFF, 0x04]), 0x12, 0x34], **kw)
  elif k == 1:
    d.raw([0x02, addr >> 8, addr & 0xFF] + [rng.randrange(256) for _ in range(rng.randrange(1, 4))], **kw)
  else:
    d.raw([0x03, addr >> 8, addr & 0xFF, 0] + [0] * rng.randrange(1, 4), **kw)


def random_host_op(focus=None):
  """One host transaction drawn from the whole address map; `focus` = ("tx" | "rx", e) steers half the operations
  at a FIFO port that a running engine is also pushing into."""
  kw = rnd_spi()
  k = rng.randrange(100)
  if focus is not None and focus[0] == "rx" and rng.random() < 0.3:
    rnd_rx_race(focus[1], kw)
  elif focus is not None and rng.random() < 0.5:
    (rnd_tx_write if focus[0] == "tx" else rnd_rx_read)(focus[1], kw)
  elif k < 14:
    rnd_tx_write(rng.randrange(2), kw)
  elif k < 28:
    rnd_rx_read(rng.randrange(2), kw)
  elif k < 34:
    rnd_port_misc(kw)
  elif k < 52:
    rnd_read(kw)
  elif k < 70:
    rnd_write(kw)
  elif k < 76:
    d.status(rng.randrange(1, 4), **kw)
  elif k < 84:
    d.write(0x4000 + 0x100 * rng.randrange(2), [rng.choice([1, 1, 1, 2, 4, 4, 0, 3])], **kw)
  elif k < 90:
    rnd_raw(kw)
  elif k < 95:
    d.read(0x8000 + rng.choice([0, 4, 8, 0xC, 0x10]), 1, **kw)
  else:
    d.idle(rng.randrange(1, 12))


def reset_phase_bins():
  """Bins of the rst_n edges as they appear in the vector file; also checks that every assertion lasts a clock."""
  band = lambda ph: "early" if ph <= 5 else "late" if ph >= 90 else "mid"
  prev, start, ph_a = 0, 0, None
  for i, line in enumerate(lines):
    f = line.split()
    rst, ph = int(f[0], 16), int(f[1], 16)
    if prev == 1 and rst == 0:
      start, ph_a = i, ph
      hit("rst_assert_" + band(ph))
    if prev == 0 and rst == 1:
      hit("rst_release_" + band(ph))
      if ph_a is not None and i - start == 1:
        assert ph >= ph_a, "one-clock assertion shorter than a clock at line %d" % i
        hit("rst_one_clock")
        if ph_a <= 5:
          hit("rst_one_clock_assert_early")
        if ph_a >= 90:
          hit("rst_one_clock_assert_late")
    prev = rst


# ---------------------------------------------------------------- main
def main():
  K = measure_two_word_write()
  do_reset(low=3, startup=True)
  for e in range(2):
    d.write(0x1000 * e, [0] * 256)
  sweep_regions()
  do_reset(low=2)
  gating_and_running_reads()
  do_reset()
  stepend_writes()
  do_reset()
  fifo_scenarios()
  do_reset()
  irq_scenario()
  do_reset()
  error_sources()
  do_reset()
  protocol_uart()
  do_reset()
  protocol_spi_master()
  do_reset()
  protocol_i2c()
  do_reset()
  protocol_lane(0)
  do_reset()
  protocol_lane(1)
  do_reset()
  lane_rx_overflow(0)
  do_reset()
  lane_rx_overflow(1)
  do_reset()
  pad_sweep()
  do_reset()
  reset_midrun()
  do_reset()
  reset_phase_sweep()
  do_reset()
  rx_race(0)
  do_reset()
  rx_race(1)
  do_reset()
  push256_scenario(K, 0)
  do_reset()
  push256_scenario(K, 1)
  if RANDOM:
    for i in range(NRAND):
      do_reset()
      random_program_round(i)
  d.idle(20)

  with open(OUT_PATH, "w") as f:
    f.write("VECTORS %d\n" % len(lines))
    f.write("\n".join(lines) + "\nEND\n")
  print("CYCLES", len(lines))
  reset_phase_bins()
  gaps = 0
  for n in BIN_NAMES:
    print("COVER", n, BINS[n])
    if BINS[n] < MIN_HITS.get(n, 1):
      print("GAP", n, BINS[n], "need", MIN_HITS.get(n, 1))
      gaps += 1
  print("COVER_GAPS", gaps)
  return 1 if gaps else 0


if __name__ == "__main__":
  sys.exit(main())
