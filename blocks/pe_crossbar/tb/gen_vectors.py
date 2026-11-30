#!/usr/bin/env python3
# vectors.txt, one line per cycle, hex fields:
#   inputs:  rst_n cfg_we cfg_off cfg_wdata pad_in val0 oe0 val1 oe1
#   outputs: cfg_rdata cfg_err_set lin0 lin1 uo uio_out uio_oe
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

IN_KEYS = ["rst_n", "cfg_we", "cfg_off", "cfg_wdata", "pad_in", "val0", "oe0", "val1", "oe1"]
IN_FMT = ["%x", "%x", "%03x", "%08x", "%04x", "%02x", "%02x", "%02x", "%02x"]
OUT_KEYS = ["cfg_rdata", "cfg_err_set", "lin0", "lin1", "uo", "uio_out", "uio_oe"]
OUT_FMT = ["%08x", "%x", "%02x", "%02x", "%02x", "%02x", "%02x"]


def L(**kw):
  d = dict(rst_n=1, cfg_we=0, cfg_off=rng.getrandbits(12), cfg_wdata=rng.getrandbits(32),
           pad_in=rng.getrandbits(13), val0=rng.getrandbits(8), oe0=rng.getrandbits(8),
           val1=rng.getrandbits(8), oe1=rng.getrandbits(8))
  d.update(kw)
  lines.append(d)


def hi(low, mask):
  return (rng.getrandbits(32) & ~mask & 0xFFFFFFFF) | low


def wr(off, data, **kw):
  L(cfg_we=1, cfg_off=off, cfg_wdata=data, **kw)


def rd(off, **kw):
  L(cfg_off=off, **kw)


def own_off(p):
  return 4 * p


def ins_off(e, l):
  return 0x40 + 4 * (8 * e + l)


def pats(l):
  b = 1 << l
  return [(b, b, 0, 0), (0, 0, b, b), (b, 0, 0, b), (0, b, b, 0), (0xFF, 0xFF, 0, 0), (0, 0, 0xFF, 0xFF)]


def pv(p):
  return dict(val0=p[0], oe0=p[1], val1=p[2], oe1=p[3])


ALL_VALID = [own_off(p) for p in range(15)] + [ins_off(e, l) for e in range(2) for l in range(8)]
RESERVED = [0x3C, 0x80, 0x84, 0x100, 0x800, 0xFFC]

# ---- directed ----
L(rst_n=0)
L(rst_n=0)
for off in ALL_VALID + RESERVED + [0x88, 0x200, 0x400, 0xFF8]:
  rd(off)

for o in range(4):
  for l in range(8):
    for p in range(15):
      wr(own_off(p), hi((l << 2) | o, 0x1F))
      rd(own_off(p))
    for pat in pats(l):
      L(**pv(pat))
    L(**pv((0, 0, 0, 0)))

for e in range(2):
  for v in range(16):
    for l in range(8):
      wr(ins_off(e, l), hi(v, 0xF))
      rd(ins_off(e, l))
    eff = v if v <= 12 else 0
    L(pad_in=1 << eff)
    L(pad_in=(~(1 << eff)) & 0x1FFF)
    L()
    L()
for k in range(16):
  for e in range(2):
    for l in range(8):
      wr(ins_off(e, l), hi((l * 3 + k + 5 * e) % 16, 0xF))
    L()
    L()
    L()

# reserved offsets: no error, no state change, read 0, no alias into valid registers
for X in RESERVED:
  A = X & 0x7C
  has_alias = X != 0x3C
  wr(X, 0xFFFFFFFF)
  rd(X)
  if has_alias:
    wr(A, 0x2)
    rd(A)
    wr(X, 0x12345615)
    rd(X)
    rd(A)
    wr(A, 0x3)
    wr(X, 0xA5A5A50A)
    rd(X)
    rd(A)
  else:
    wr(X, 0x12345615)
    rd(X)
    rd(own_off(14))
    rd(0x40)

# error cases
wr(own_off(2), 3)
wr(own_off(2), 0x1F)
wr(own_off(2), 0x1C)
wr(own_off(2), hi(0x1D, 0x1F))
wr(own_off(2), 0xFFFFFFE4)
for v in range(16):
  wr(ins_off(1, 3), hi(v, 0xF))
  rd(ins_off(1, 3))
wr(ins_off(0, 0), 0xFFFFFFF0)
wr(ins_off(0, 0), 0xFFFFFFF4)
L(cfg_we=0, cfg_off=own_off(3), cfg_wdata=0xFFFFFFFF)
L(cfg_we=0, cfg_off=ins_off(0, 2), cfg_wdata=0xFFFFFFFF)
L(cfg_we=0, cfg_off=ins_off(1, 2), cfg_wdata=0x0000000F)

# unaligned offsets
for sh in (1, 2, 3):
  wr(own_off(5) | sh, hi(0x0A + sh, 0x1F))
  rd(own_off(5) | sh)
  wr(ins_off(1, 4) | sh, hi(sh + 4, 0xF))
  rd(ins_off(1, 4))

# fan-out, then reset mid-run with live pad flops, owner and insel
for rep in range(2):
  wr(own_off(0), hi((5 << 2) | 1, 0x1F))
  wr(own_off(9), hi((5 << 2) | 1, 0x1F))
  wr(ins_off(0, 0), hi(7, 0xF))
  L(val0=0xFF, oe0=0xFF)
  L(val0=0xFF, oe0=0xFF, pad_in=0x80)
  L(rst_n=0, cfg_off=own_off(0) if rep == 0 else ins_off(0, 0), val0=0xFF, oe0=0xFF, pad_in=0x80)
  L(cfg_off=own_off(9), val0=0xFF)
  L(cfg_off=ins_off(0, 0), val0=0xFF)
  L(val0=0xFF, oe0=0xFF)

# repeated mid-run resets with live owner/INSEL/pad state and writes during reset (dropped)
for rep in range(8):
  p = (rep * 2 + 1) % 15
  e, l = rep % 2, (rep * 3) % 8
  wr(own_off(p), hi(((rep % 8) << 2) | (1 + rep % 2), 0x1F))
  wr(ins_off(e, l), hi(1 + rep, 0xF))
  L(val0=0xFF, oe0=0xFF, val1=0xFF, oe1=0xFF, pad_in=rng.getrandbits(13) | 0x1FFE)
  L(val0=0xFF, oe0=0xFF, val1=0xFF, oe1=0xFF)
  roff = own_off(p) if rep % 2 == 0 else ins_off(e, l)
  L(rst_n=0, cfg_we=1, cfg_off=roff, cfg_wdata=hi(0x0B, 0x1F), pad_in=0x1FFF)
  rd(roff)
  rd(own_off(p))
  rd(ins_off(e, l))
  L(rst_n=0, cfg_we=1, cfg_off=0x3C, cfg_wdata=0xFFFFFFFF)
  rd(0x3C)

# ---- random ----
for c in range(RANDOM_CYCLES):
  phase = c * 3 // RANDOM_CYCLES
  p_we = (0.5, 0.1, 0.3)[phase]
  r = rng.random()
  if r < 0.7:
    off = rng.choice(ALL_VALID)
  elif r < 0.85:
    off = rng.choice(RESERVED + [rng.getrandbits(12) & 0xFFC])
  else:
    off = rng.getrandbits(12)
  if rng.random() < 0.8:
    off &= 0xFFC
  wd = rng.getrandbits(32) if rng.random() < 0.5 else rng.getrandbits(5)
  if rng.random() < 1 / 300:
    L(rst_n=0, cfg_we=int(rng.random() < 0.7), cfg_off=off, cfg_wdata=wd)
    continue
  L(cfg_we=int(rng.random() < p_we), cfg_off=off, cfg_wdata=wd)

# ---- run model ----
m = Model()
m.reset()
trace = []
for d in lines:
  pre = dict(owner=list(m.owner), insel=[list(x) for x in m.insel],
             uo=m.uo, uio_out=m.uio_out, uio_oe=m.uio_oe)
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


MIN = {"reset_midrun_owner": 4, "reset_midrun_insel": 4, "reset_midrun_pads": 4, "reset_write_dropped": 4}
bins(["reset_write_dropped", "cycles_ge_10000", "reset_midrun_pads", "reset_midrun_owner", "reset_midrun_insel", "payload_when_we0",
      "uo_ignores_oe_e0", "uo_ignores_oe_e1", "fanout_uo_uio", "owner3_readback", "err_owner3", "err_insel12_none",
      "err_strobe0_owner", "err_strobe0_insel", "insel_hibits_noerr", "owner_bits_noerr", "unaligned_write"])
bins(["pad_uo_owner%d" % o for o in range(4)] + ["pad_uio_owner%d" % o for o in range(4)])
bins(["uio_oe_e%d" % e for e in range(2)])
bins(["owner_e%d_l%d" % (e, l) for e in range(2) for l in range(8)])
bins(["insel_e%d_v%d" % (e, v) for e in range(2) for v in range(16)])
bins(["lin_e%d_l%d" % (e, l) for e in range(2) for l in range(8)])
bins(["owner_readback%d" % v for v in range(4)] + ["insel_readback%d" % v for v in (13, 14, 15)])
bins(["err_insel%d" % v for v in (13, 14, 15)])
bins(["wr_rd_0x%03x" % off for off in ALL_VALID])
bins(["res_noerr_0x%03x" % x for x in RESERVED] + ["res_noalias_0x%03x" % x for x in RESERVED])

if len(lines) >= 10000:
  hit("cycles_ge_10000")


def b(v, i):
  return (v >> i) & 1


def nxt(k):
  """Next trace entry when both cycles are free of reset."""
  if k + 1 < len(trace) and trace[k][0]["rst_n"] and trace[k + 1][0]["rst_n"]:
    return trace[k + 1]
  return None


def decode(off):
  off &= 0xFFC
  if off < 0x3C:
    return ("owner", off >> 2)
  if 0x40 <= off < 0x80:
    i = (off - 0x40) >> 2
    return ("insel", i >> 3, i & 7)
  return None


for k, (d, pre, o) in enumerate(trace):
  if d["rst_n"]:
    if not d["cfg_we"] and d["cfg_wdata"] and not o["cfg_err_set"]:
      hit("payload_when_we0")
    # input side: lin lanes and INSEL values
    for e in range(2):
      for l in range(8):
        v = pre["insel"][e][l]
        pin = d["pad_in"]
        lin = o["lin%d" % e]
        eff = v if v <= 12 else 0
        # lane differs from its neighbour: a swapped-lane bug would change the output
        if b(lin, l) != b(lin, (l + 1) % 8) and b(pin, eff) == b(lin, l):
          hit("lin_e%d_l%d" % (e, l))
        if v <= 12:
          ok = b(pin, v) != b(pin, (v + 1) % 13) and b(pin, v) != b(pin, (v - 1) % 13)
        else:
          ok = b(pin, 0) == 1 and b(pin, 12) == 0
        if ok and b(lin, l) == b(pin, eff):
          hit("insel_e%d_v%d" % (e, v))
    # register reads
    dec = decode(d["cfg_off"])
    if dec and dec[0] == "owner":
      v = o["cfg_rdata"]
      hit("owner_readback%d" % (v & 3))
      if (v & 3) == 3:
        hit("owner3_readback")
    if dec and dec[0] == "insel" and o["cfg_rdata"] >= 13 and o["cfg_rdata"] == pre["insel"][dec[1]][dec[2]]:
      hit("insel_readback%d" % o["cfg_rdata"])
    # write errors
    if d["cfg_we"]:
      wd = d["cfg_wdata"]
      if dec and dec[0] == "owner":
        if (wd & 3) == 3 and o["cfg_err_set"] == 1:
          hit("err_owner3")
        if (wd & 3) != 3 and (wd >> 5) and o["cfg_err_set"] == 0:
          hit("owner_bits_noerr")
        if (wd & 3) != 3 and ((wd >> 2) & 7) == 7 and o["cfg_err_set"] == 0:
          hit("owner_bits_noerr")
      if dec and dec[0] == "insel":
        v = wd & 0xF
        if v >= 13 and o["cfg_err_set"] == 1:
          hit("err_insel%d" % v)
        if v == 12 and o["cfg_err_set"] == 0:
          hit("err_insel12_none")
        if v <= 12 and (wd >> 4) and o["cfg_err_set"] == 0:
          hit("insel_hibits_noerr")
      if dec:
        new = wd & (0x1F if dec[0] == "owner" else 0xF)
        old = pre["owner"][dec[1]] if dec[0] == "owner" else pre["insel"][dec[1]][dec[2]]
        n1 = nxt(k)
        if (d["cfg_off"] & 3) and new != old and n1 and (n1[0]["cfg_off"] & 0xFFC) == (d["cfg_off"] & 0xFFC) \
           and n1[2]["cfg_rdata"] == new:
          hit("unaligned_write")
        if new != old and n1 and (n1[0]["cfg_off"] & 0xFFC) == (d["cfg_off"] & 0xFFC) and n1[2]["cfg_rdata"] == new:
          hit("wr_rd_0x%03x" % (d["cfg_off"] & 0xFFC))
      # reserved offsets
      if not dec:
        X = d["cfg_off"] & 0xFFC
        name = "0x%03x" % X
        if ("res_noerr_" + name) in cov and (wd & 3) == 3 and (wd & 0xF) > 12 and o["cfg_err_set"] == 0:
          hit("res_noerr_" + name)
        if ("res_noalias_" + name) in cov and (wd & 0x1F):
          A = X & 0x7C
          seen_x = seen_a = False
          for j in (k + 1, k + 2, k + 3):
            if j >= len(trace) or not trace[j][0]["rst_n"]:
              break
            dj, _, oj = trace[j]
            if (dj["cfg_off"] & 0xFFC) == X and oj["cfg_rdata"] == 0:
              seen_x = True
            dA = decode(A)
            if X == 0x3C:
              seen_a = True
            elif (dj["cfg_off"] & 0xFFC) == A and dA:
              mask = 0x1F if dA[0] == "owner" else 0xF
              if oj["cfg_rdata"] != (wd & mask):
                seen_a = True
          if seen_x and seen_a:
            hit("res_noalias_" + name)
    if d["cfg_we"] == 0 and dec:
      wd = d["cfg_wdata"]
      if dec[0] == "owner" and (wd & 3) == 3 and o["cfg_err_set"] == 0:
        hit("err_strobe0_owner")
      if dec[0] == "insel" and (wd & 0xF) > 12 and o["cfg_err_set"] == 0:
        hit("err_strobe0_insel")
    # output side: needs the next cycle to show the captured flop
    n1 = nxt(k)
    if n1:
      nd, _, no = n1
      for p in range(15):
        ow = pre["owner"][p] & 3
        l = pre["owner"][p] >> 2
        v = (b(d["val0"], l), b(d["val1"], l))
        oev = (b(d["oe0"], l), b(d["oe1"], l))
        uio = p >= 7
        q = p - 7 if uio else p
        got = b(no["uio_out"], q) if uio else b(no["uo"], q)
        gote = b(no["uio_oe"], q) if uio else 0
        if ow in (0, 3):
          if (v[0] or v[1] or (uio and (oev[0] or oev[1]))) and got == 0 and gote == 0:
            hit("pad_%s_owner%d" % ("uio" if uio else "uo", ow))
        else:
          e = ow - 1
          if v[e] == 1 and v[1 - e] == 0 and got == 1:
            hit("pad_%s_owner%d" % ("uio" if uio else "uo", ow))
            hit("owner_e%d_l%d" % (e, l))
            if not uio and oev[e] == 0:
              hit("uo_ignores_oe_e%d" % e)
          if uio and oev[e] == 1 and oev[1 - e] == 0 and gote == 1:
            hit("uio_oe_e%d" % e)
      # fan-out: one logical pin on a uo pad and a uio pad, both showing the value
      for e in range(2):
        for l in range(8):
          if b(d["val%d" % e], l) == 1 and b(d["val%d" % (1 - e)], l) == 0:
            pu = [p for p in range(15) if pre["owner"][p] == (l << 2) | (e + 1)]
            if any(p < 7 and b(no["uo"], p) for p in pu) and any(p >= 7 and b(no["uio_out"], p - 7) for p in pu):
              hit("fanout_uo_uio")
  else:
    # reset cycle: register contents and pad flops must read as cleared
    if (pre["uo"] or pre["uio_out"] or pre["uio_oe"]) and o["uo"] == 0 and o["uio_out"] == 0 and o["uio_oe"] == 0:
      hit("reset_midrun_pads")
    dec = decode(d["cfg_off"])
    if dec and d["cfg_we"] and d["cfg_wdata"] & (0x1F if dec[0] == "owner" else 0xF) and k + 1 < len(trace) \
       and trace[k + 1][0]["rst_n"] and (trace[k + 1][0]["cfg_off"] & 0xFFC) == (d["cfg_off"] & 0xFFC) \
       and trace[k + 1][2]["cfg_rdata"] == 0:
      hit("reset_write_dropped")
    if dec and dec[0] == "owner" and pre["owner"][dec[1]] and o["cfg_rdata"] == 0:
      hit("reset_midrun_owner")
    if dec and dec[0] == "insel" and pre["insel"][dec[1]][dec[2]] and o["cfg_rdata"] == 0:
      hit("reset_midrun_insel")

bad = 0
for n, h in cov.items():
  print("COVER", n, h)
  if h < MIN.get(n, 1):
    bad += 1
if bad:
  print("COVERAGE GAPS", bad)
  sys.exit(1)
print("COVERAGE OK")
