#!/usr/bin/env python3
# vectors.txt, one line per cycle, hex fields:
#   inputs:  rst_n cfg_we cfg_off cfg_wdata err_set irq_set0 irq_clr0 irq_set1 irq_clr1
#            running tx_full rx_empty tx_level0 rx_level0 tx_level1 rx_level1
#   outputs: cfg_rdata irq status levels timestamp
# Outputs are sampled just before the clock edge that ends the cycle.
import os
import random
import sys
from model import Model

SEED = int(os.environ.get("SEED", "1"))
RANDOM_CYCLES = 12000
print("SEED", SEED)
rng = random.Random(SEED)
lines = []

IN_KEYS = ["rst_n", "cfg_we", "cfg_off", "cfg_wdata", "err_set", "irq_set0", "irq_clr0", "irq_set1", "irq_clr1",
           "running", "tx_full", "rx_empty", "tx_level0", "rx_level0", "tx_level1", "rx_level1"]
IN_FMT = ["%x", "%x", "%03x", "%08x", "%03x", "%02x", "%02x", "%02x", "%02x",
          "%x", "%x", "%x", "%x", "%x", "%x", "%x"]
OUT_KEYS = ["cfg_rdata", "irq", "status", "levels", "timestamp"]
OUT_FMT = ["%08x", "%02x", "%02x", "%04x", "%08x"]


def L(**kw):
  d = dict(rst_n=1, cfg_we=0, cfg_off=rng.getrandbits(12), cfg_wdata=rng.getrandbits(32),
           err_set=0, irq_set0=0, irq_clr0=0, irq_set1=0, irq_clr1=0,
           running=rng.getrandbits(2), tx_full=rng.getrandbits(2), rx_empty=rng.getrandbits(2),
           tx_level0=rng.getrandbits(3), rx_level0=rng.getrandbits(3),
           tx_level1=rng.getrandbits(3), rx_level1=rng.getrandbits(3))
  d.update(kw)
  lines.append(d)


def hi(low, mask):
  return (rng.getrandbits(32) & ~mask & 0xFFFFFFFF) | low


def wr(off, data, **kw):
  L(cfg_we=1, cfg_off=off, cfg_wdata=data, **kw)


def rd(off, **kw):
  L(cfg_off=off, **kw)


RO_OFFS = [0x00, 0x0C, 0x10, 0x14, 0xFFC, 0x800]
RES_OFFS = [0x14, 0x18, 0x1C, 0x20, 0x24, 0x40, 0x80, 0x100, 0x200, 0x400, 0x800, 0xFFC]

# ---- directed ----
L(rst_n=0)
L(rst_n=0)
for off in [0x00, 0x04, 0x08, 0x0C, 0x10] + RES_OFFS:
  rd(off)
for k in range(1, 4):
  rd(0x10)

# ERR
for i in range(11):
  L(err_set=1 << i)
  rd(0x04)
  wr(0x04, hi(1 << i, 0x7FF))
  rd(0x04)
  L(err_set=1 << i)
  L(err_set=1 << i, cfg_we=1, cfg_off=0x04, cfg_wdata=hi(1 << i, 0x7FF))
  rd(0x04)
  wr(0x04, hi(1 << i, 0x7FF), err_set=1 << i)
  rd(0x04)
  wr(0x04, 0x7FF)
  rd(0x04)
L(err_set=0x7FF)
rd(0x04)
wr(0x04, 0x155)
rd(0x04)
wr(0x04, 0x2AA, err_set=0x001)
rd(0x04)
wr(0x04, 0x7FF)
rd(0x04)
wr(0x05, hi(0x7FF, 0x7FF), err_set=0x7FF)
rd(0x07)
L(err_set=0x7FF)
wr(0x06, hi(0x0F0, 0x7FF))
rd(0x07)
wr(0x04, 0x7FF)
rd(0x04)
wr(0x04, 0xFFFFF800)
rd(0x04)
wr(0x04, 0x7FF)
rd(0x04)

# IRQ: each flag set and cleared by each engine, then by the host
for f in range(8):
  m_ = 1 << f
  for e in range(2):
    L(**{"irq_set%d" % e: m_})
    L()
    L(**{"irq_clr%d" % e: m_})
    L()
  L(irq_set0=m_)
  L()
  wr(0x08, hi(m_, 0xFF))
  L()
  L()
  L()
  # host clear landing with a same-cycle engine set, then a stale pending clear must not hit later sets
  L(irq_set1=m_)
  wr(0x08, hi(m_, 0xFF))
  L(irq_set0=m_)
  L()
  L()
  # P must not stick: set, then hold with no clears
  L(irq_set0=m_)
  wr(0x08, hi(m_, 0xFF))
  L()
  L(irq_set1=m_)
  L()
  L()
  L()
  L(irq_clr0=m_)
  L()

# set-versus-clear races between and within engines, with the flag set and clear before
for pre in (0x00, 0xFF):
  L(irq_set0=pre)
  L()
  L(irq_set0=0x0F, irq_clr1=0x0F)
  L()
  L(irq_set1=0xF0, irq_clr0=0xF0)
  L()
  L(irq_set0=0x3C, irq_clr0=0x3C)
  L()
  L(irq_set1=0xC3, irq_clr1=0xC3)
  L()
  L(irq_set0=0xFF, irq_clr0=0xFF, irq_set1=0xFF, irq_clr1=0xFF)
  L()
  L(irq_clr0=0xFF)
  L()

# both engines clearing and setting different flags in one cycle
L(irq_set0=0xF0)
L(irq_set0=0x01, irq_clr0=0x10, irq_set1=0x02, irq_clr1=0x20)
L()
L(irq_clr0=0xFF)
L()

# back-to-back host clears
L(irq_set0=0xFF)
L()
wr(0x08, hi(0x0F, 0xFF))
wr(0x08, hi(0xF0, 0xFF))
L()
L()
L()
L(irq_set0=0xFF)
L()
wr(0x08, hi(0x3C, 0xFF))
wr(0x08, hi(0x3C, 0xFF))
wr(0x08, hi(0xC3, 0xFF))
L()
L()
L()
L(irq_set0=0xFF)
L()
wr(0x0A, hi(0x81, 0xFF))
L()
L()

# STATUS: every value, with ERR and IRQ[7] in each combination
for want_err in (0, 1):
  for want_irq7 in (0, 1):
    wr(0x04, 0x7FF)
    L(irq_clr0=0xFF)
    L()
    L()
    if want_err:
      L(err_set=0x001)
    if want_irq7:
      L(irq_set1=0x80)
    L()
    for x in range(64):
      L(cfg_off=0x00, running=x & 3, tx_full=(x >> 2) & 3, rx_empty=(x >> 4) & 3)
wr(0x04, 0x7FF)
L(irq_clr0=0xFF)
L()
L()

# LEVELS: each field alone at each nonzero value, then all fields
keys = ["tx_level0", "rx_level0", "tx_level1", "rx_level1"]
for kf in keys:
  for v in range(1, 8):
    d = dict.fromkeys(keys, 0)
    d[kf] = v
    L(cfg_off=0x0C, **d)
L(cfg_off=0x0C, tx_level0=1, rx_level0=2, tx_level1=5, rx_level1=7)
L(cfg_off=0x0C, tx_level0=7, rx_level0=7, tx_level1=7, rx_level1=7)

# TIME: from reset, and writes ignored
L(rst_n=0)
for n in range(4):
  rd(0x10)
wr(0x10, 0xFFFFFFFF)
rd(0x10)
wr(0x10, 0x0)
rd(0x10)
wr(0x10, hi(0x1000, 0))
rd(0x10)

# reserved offsets and read-only writes with live state
L(err_set=0x7FF, irq_set0=0xFF)
L(running=3, tx_level0=5, rx_level0=3, tx_level1=2, rx_level1=6)
for off in RES_OFFS + [0x04 | 1, 0x08 | 2, 0x0C | 3, 0x10 | 1]:
  rd(off, running=3, tx_level0=5, rx_level0=3, tx_level1=2, rx_level1=6)
for off in RO_OFFS:
  wr(off, 0xFFFFFFFF)
  L()
  L()
  L()
  L(err_set=0x7FF, irq_set0=0xFF)
  L()
  wr(off | 1, 0xFFFFFFFF)
  L()
  L()
  L()
  L(err_set=0x7FF, irq_set0=0xFF)
  L()
for off in RES_OFFS:
  wr(off, hi(0x7FF, 0xFFFFFFFF))
  L()
  L()
  L()

# reset mid-run with nonzero ERR, IRQ, pending clear, TIME
for off in (0x04, 0x08, 0x10, 0x00):
  L(err_set=0x7FF, irq_set0=0xFF, running=3)
  L()
  wr(0x08, 0xFF)
  L(rst_n=0, cfg_off=off)
  L(cfg_off=off)
  L(cfg_off=0x08, irq_set0=0x01)
  L(cfg_off=0x08)
  L(cfg_off=0x04)

# writes during reset cycles are dropped; a host IRQ clear written in the last reset cycle
# must not clear or disturb an engine set in the first cycle after reset
for rep in range(4):
  f = 1 << rep
  L(err_set=0x7FF, irq_set0=0xFF)
  L()
  L(rst_n=0, cfg_we=1, cfg_off=0x08, cfg_wdata=hi(0xFF, 0xFF), err_set=0x7FF, irq_set1=0xFF)
  L(irq_set0=f)
  L(cfg_off=0x08)
  L(cfg_off=0x08)
  L(rst_n=0, cfg_we=1, cfg_off=0x04, cfg_wdata=hi(0x7FF, 0x7FF), err_set=0x7FF)
  rd(0x04)
  rd(0x00)
  L(rst_n=0, cfg_we=1, cfg_off=0x08 | rep, cfg_wdata=hi(0xFF, 0xFF))
  L(rst_n=0, cfg_we=1, cfg_off=0x04, cfg_wdata=hi(0x7FF, 0x7FF))
  L(irq_set0=f)
  rd(0x08)
  rd(0x08)

# ---- random ----
for c in range(RANDOM_CYCLES):
  phase = c * 3 // RANDOM_CYCLES
  p_we = (0.4, 0.1, 0.25)[phase]
  p_s = (0.05, 0.01, 0.03)[phase]
  if rng.random() < 1 / 500:
    L(rst_n=0, cfg_we=int(rng.random() < 0.7), cfg_off=rng.choice([0x04, 0x08, 0x00, 0x10]),
      err_set=rng.getrandbits(11), irq_set0=rng.getrandbits(8), irq_set1=rng.getrandbits(8))
    continue

  def sparse(width):
    v = 0
    for i in range(width):
      if rng.random() < p_s:
        v |= 1 << i
    return v

  r = rng.random()
  if r < 0.75:
    off = rng.choice([0x00, 0x04, 0x08, 0x0C, 0x10])
  elif r < 0.9:
    off = rng.choice(RES_OFFS)
  else:
    off = rng.getrandbits(12)
  if rng.random() < 0.8:
    off &= 0xFFC
  wd = rng.getrandbits(32) if rng.random() < 0.5 else (1 << rng.getrandbits(4)) | rng.getrandbits(32) & 0xFFFFF800
  L(cfg_we=int(rng.random() < p_we), cfg_off=off, cfg_wdata=wd, err_set=sparse(11),
    irq_set0=sparse(8), irq_clr0=sparse(8), irq_set1=sparse(8), irq_clr1=sparse(8))

# ---- run model ----
m = Model()
m.reset()
trace = []
for d in lines:
  pre = dict(err=m.err, irq=m.irq, pend=m.pend, time=m.time)
  o = m.step(d)
  trace.append((d, pre, o))

with open("vectors.txt", "w") as f:
  for d, _, o in trace:
    f.write(" ".join(fmt % d[k] for k, fmt in zip(IN_KEYS, IN_FMT)) + " "
            + " ".join(fmt % o[k] for k, fmt in zip(OUT_KEYS, OUT_FMT)) + "\n")

# ---- functional coverage ----
cov = {}


def bins(names):
  for n in names:
    cov[n] = 0


def hit(n):
  cov[n] += 1


bins(["reset_we_irq_pend", "reset_we_err_dropped", "cycles_ge_10000", "time_from_reset", "time_write_ignored", "reset_err", "reset_irq", "reset_time",
      "reset_status_irq7", "err_clear_selective", "race_cross", "race_same", "race_host_set", "both_engines_diff",
      "b2b_first", "b2b_second", "hostclr_nosticky", "unaligned_read", "unaligned_write", "payload_when_we0"])
bins(["err_set_b%d" % i for i in range(11)] + ["err_clear_b%d" % i for i in range(11)]
     + ["err_race_b%d" % i for i in range(11)])
bins(["irq_set_e%d_f%d" % (e, f) for e in range(2) for f in range(8)]
     + ["irq_clr_e%d_f%d" % (e, f) for e in range(2) for f in range(8)]
     + ["irq_hostclr_f%d" % f for f in range(8)])
bins(["status_only_b%d" % i for i in range(8)] + ["status_allbut_b%d" % i for i in range(8)])
bins(["levels_f%d_v%d" % (f, v) for f in range(4) for v in range(1, 8)])
bins(["rd_status_nonzero", "rd_err_nonzero", "rd_irq_nonzero", "rd_levels_nonzero", "rd_time_nonzero"])
bins(["rd_reserved_0x%03x" % x for x in RES_OFFS])
bins(["ro_write_0x%03x" % x for x in RO_OFFS])

if len(lines) >= 10000:
  hit("cycles_ge_10000")


def b(v, i):
  return (v >> i) & 1


def T(k, n=1):
  """Trace entry k+n if cycles k..k+n are all free of reset, else None."""
  if k + n >= len(trace):
    return None
  for j in range(k, k + n + 1):
    if not trace[j][0]["rst_n"]:
      return None
  return trace[k + n]


def aoff(d):
  return d["cfg_off"] & 0xFFC


for k, (d, pre, o) in enumerate(trace):
  if not d["rst_n"]:
    off_ = aoff(d)
    if aoff(d) == 0x04 and pre["err"] and o["cfg_rdata"] == 0:
      hit("reset_err")
    if aoff(d) == 0x08 and pre["irq"] and o["cfg_rdata"] == 0:
      hit("reset_irq")
    if pre["time"] and o["timestamp"] == 0:
      hit("reset_time")
    # stimulus gate: host clear written in the reset cycle, engine set in the first cycle after,
    # flag still set two cycles later (reset state holds, nothing lands from the dropped write)
    if (d["cfg_we"] and off_ == 0x08 and k + 2 < len(trace) and trace[k + 1][0]["rst_n"]
        and trace[k + 2][0]["rst_n"]):
      fl = d["cfg_wdata"] & trace[k + 1][0]["irq_set0"] & 0xFF
      if fl and trace[k + 1][2]["irq"] == 0 and (trace[k + 2][2]["irq"] & fl) == fl:
        hit("reset_we_irq_pend")
    if (d["cfg_we"] and off_ == 0x04 and d["err_set"] and d["cfg_wdata"] & 0x7FF and k + 1 < len(trace)
        and trace[k + 1][0]["rst_n"] and aoff(trace[k + 1][0]) == 0x04 and trace[k + 1][2]["cfg_rdata"] == 0):
      hit("reset_we_err_dropped")
    if b(pre["irq"], 7) and not (o["status"] & 4):
      hit("reset_status_irq7")
    # TIME restarts at 0: reset line, then 0, 1, 2 on following lines
    if k + 3 < len(trace) and all(trace[k + j][0]["rst_n"] for j in (1, 2, 3)):
      if [trace[k + j][2]["timestamp"] for j in (1, 2, 3)] == [0, 1, 2]:
        hit("time_from_reset")
    continue
  we = d["cfg_we"]
  off = aoff(d)
  if not we and d["cfg_wdata"] and d["cfg_off"] > 0x14:
    hit("payload_when_we0")
  clr_mask = d["cfg_wdata"] & 0x7FF if (we and off == 0x04) else 0
  st = o["status"]
  for i in range(8):
    if st == (1 << i):
      hit("status_only_b%d" % i)
    if st == 0xFF ^ (1 << i):
      hit("status_allbut_b%d" % i)
  for f, key in enumerate(["tx_level0", "rx_level0", "tx_level1", "rx_level1"]):
    v = d[key]
    if v and o["levels"] == (v << (4 * f)):
      hit("levels_f%d_v%d" % (f, v))
  # reads of nonzero values
  if off == 0x00 and o["cfg_rdata"]:
    hit("rd_status_nonzero")
  if off == 0x04 and o["cfg_rdata"]:
    hit("rd_err_nonzero")
  if off == 0x08 and o["cfg_rdata"]:
    hit("rd_irq_nonzero")
  if off == 0x0C and o["cfg_rdata"]:
    hit("rd_levels_nonzero")
  if off == 0x10 and o["cfg_rdata"]:
    hit("rd_time_nonzero")
  if d["cfg_off"] & 3 and off in (0x00, 0x04, 0x08, 0x0C, 0x10) and o["cfg_rdata"]:
    hit("unaligned_read")
  # reserved reads: every aliasable register is nonzero, yet the read is zero
  if (("rd_reserved_0x%03x" % off) in cov and o["cfg_rdata"] == 0 and pre["err"] and pre["irq"]
      and o["levels"] and o["status"] and pre["time"]):
    hit("rd_reserved_0x%03x" % off)
  n1 = T(k)
  # ERR bins: effect visible on a 0x04 read in the next cycle
  if n1 and aoff(n1[0]) == 0x04:
    nr = n1[2]["cfg_rdata"]
    for i in range(11):
      if not b(pre["err"], i) and b(d["err_set"], i) and not b(clr_mask, i) and b(nr, i):
        hit("err_set_b%d" % i)
      if b(pre["err"], i) and b(clr_mask, i) and not b(d["err_set"], i) and not b(nr, i):
        hit("err_clear_b%d" % i)
      if b(d["err_set"], i) and b(clr_mask, i) and not b(nr, i):
        hit("err_race_b%d" % i)
    keep = pre["err"] & ~clr_mask & 0x7FF
    if clr_mask and keep and d["err_set"] == 0 and nr == keep:
      hit("err_clear_selective")
  # IRQ bins: engine and host effects visible on the irq output in the next cycle
  if n1:
    ni = n1[2]["irq"]
    sets = (d["irq_set0"], d["irq_set1"])
    clrs = (d["irq_clr0"], d["irq_clr1"])
    for f in range(8):
      anyset = b(sets[0] | sets[1], f)
      anyclr = b(clrs[0] | clrs[1] | pre["pend"], f)
      for e in range(2):
        if b(sets[e], f) and not b(sets[1 - e], f) and not anyclr and not b(pre["irq"], f) and b(ni, f):
          hit("irq_set_e%d_f%d" % (e, f))
        if b(clrs[e], f) and not b(clrs[1 - e], f) and not b(pre["pend"], f) and not anyset \
           and b(pre["irq"], f) and not b(ni, f):
          hit("irq_clr_e%d_f%d" % (e, f))
      if anyset and b(clrs[0] | clrs[1], f) and b(ni, f):
        if b(sets[0], f) != b(clrs[0], f) or b(sets[1], f) != b(clrs[1], f):
          hit("race_cross")
        if (b(sets[0], f) and b(clrs[0], f)) or (b(sets[1], f) and b(clrs[1], f)):
          hit("race_same")
      if anyset and b(pre["pend"], f) and b(pre["irq"], f) and b(ni, f):
        hit("race_host_set")
    s_all = sets[0] | sets[1]
    c_all = clrs[0] | clrs[1]
    if sets[0] and clrs[0] and sets[1] and clrs[1] \
       and not (s_all & c_all) and ni != pre["irq"]:
      hit("both_engines_diff")
  # host clear timing: write in cycle k lands one cycle later
  if we and off == 0x08 and k + 4 < len(trace) and all(trace[k + j][0]["rst_n"] for j in range(0, 5)):
    w = d["cfg_wdata"] & 0xFF
    t = [trace[k + j] for j in range(5)]
    for f in range(8):
      quiet = all(not b(t[j][0]["irq_set0"] | t[j][0]["irq_set1"] | t[j][0]["irq_clr0"] | t[j][0]["irq_clr1"], f)
                  for j in (0, 1))
      if b(w, f) and b(pre["irq"], f) and quiet and b(t[1][2]["irq"], f) and not b(t[2][2]["irq"], f):
        hit("irq_hostclr_f%d" % f)
      # a set in the cycle after the landing cycle survives: pending must not stick
      later = [t[j][0] for j in (2, 3)]
      if (b(w, f) and b(pre["irq"], f) and quiet and not b(t[2][2]["irq"], f)
          and b(later[0]["irq_set0"] | later[0]["irq_set1"], f)
          and not b(later[1]["irq_set0"] | later[1]["irq_set1"] | later[1]["irq_clr0"] | later[1]["irq_clr1"], f)
          and not (t[1][0]["cfg_we"] and aoff(t[1][0]) == 0x08 and b(t[1][0]["cfg_wdata"], f))
          and not (t[2][0]["cfg_we"] and aoff(t[2][0]) == 0x08 and b(t[2][0]["cfg_wdata"], f))
          and b(t[3][2]["irq"], f) and b(t[4][2]["irq"], f)):
        hit("hostclr_nosticky")
    # back-to-back host writes: first lands in k+1, second in k+2
    d1 = trace[k + 1][0]
    if d1["cfg_we"] and aoff(d1) == 0x08:
      w2 = d1["cfg_wdata"] & 0xFF
      for f in range(8):
        q = all(not b(trace[k + j][0]["irq_set0"] | trace[k + j][0]["irq_set1"] | trace[k + j][0]["irq_clr0"]
                      | trace[k + j][0]["irq_clr1"], f) for j in (0, 1, 2))
        if q and b(w, f) and not b(w2, f) and b(trace[k + 1][2]["irq"], f) and not b(trace[k + 2][2]["irq"], f):
          hit("b2b_first")
        if q and not b(w, f) and b(w2, f) and b(trace[k + 2][2]["irq"], f) and not b(trace[k + 3][2]["irq"], f):
          hit("b2b_second")
  # read-only and reserved writes change nothing, with state a stray alias would disturb
  if we and ("ro_write_0x%03x" % off) in cov and k + 3 < len(trace) and all(trace[k + j][0]["rst_n"] for j in range(4)):
    wd = d["cfg_wdata"]
    t = [trace[k + j] for j in range(4)]
    quiet = all(t[j][0]["err_set"] == 0 and t[j][0]["irq_set0"] == 0 and t[j][0]["irq_set1"] == 0
                and t[j][0]["irq_clr0"] == 0 and t[j][0]["irq_clr1"] == 0 for j in range(3))
    if (quiet and pre["err"] & wd & 0x7FF and pre["irq"] & wd & 0xFF and t[1][2]["irq"] == pre["irq"]
        and t[2][2]["irq"] == pre["irq"] and not (t[1][0]["cfg_we"] or t[2][0]["cfg_we"])):
      # ERR cannot be read at an arbitrary cycle, but STATUS[3] shows ERR != 0 only
      if (t[1][2]["status"] & 8) and (off != 0x10 or wd != ((pre["time"] + 1) & 0xFFFFFFFF)):
        hit("ro_write_0x%03x" % off)
  if we and off == 0x10 and n1 and n1[2]["timestamp"] == pre["time"] + 1 \
     and d["cfg_wdata"] != (pre["time"] + 1) & 0xFFFFFFFF:
    hit("time_write_ignored")
  if we and (d["cfg_off"] & 3) and off in (0x04, 0x08) and n1 and (d["cfg_wdata"] & (0x7FF if off == 0x04 else 0xFF)):
    if off == 0x04 and pre["err"] & d["cfg_wdata"] & 0x7FF and not d["err_set"] and aoff(n1[0]) == 0x04 \
       and n1[2]["cfg_rdata"] == pre["err"] & ~d["cfg_wdata"] & 0x7FF:
      hit("unaligned_write")

bad = 0
for n, h in cov.items():
  print("COVER", n, h)
  if h == 0:
    bad += 1
if bad:
  print("COVERAGE GAPS", bad)
  sys.exit(1)
print("COVERAGE OK")
