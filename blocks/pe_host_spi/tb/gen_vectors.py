#!/usr/bin/env python3
"""Vector generator for pe_host_spi: host-side transaction generator + model co-simulation.

vectors.txt, one line per clock cycle, hex fields in this order (tb_pe_host_spi.sv reads the same):
  i      bit4 rdata_valid, bit3 rst_n, bit2 cs_n, bit1 sck, bit0 mosi
         (rdata_valid 0 -> the bench drives bus_rdata to X)
  rdata  bus_rdata (0 when not valid)
  status status input
  e      expected {miso, we, re, pop, err} in bits 4..0, sampled before the next clock edge
  addr   expected bus_addr (0 and unchecked unless a strobe is expected)
  wdata  expected bus_wdata (0 and unchecked unless we is expected)
  p      bit5 chk_pre: rst_n falls in this cycle; bits4..0 the expected {miso,we,re,pop,err}
         sampled mid-cycle before the asynchronous reset is applied (the line's e is then all zero)
  h      0: no host sample; 2/3: the host samples MISO at this cycle (SCK pad rising edge) and
         expects bit 0/1, decoded from the host's own knowledge of the data

Block pins are the pad waveform delayed by two cycles (the top-level synchronizers). The host
samples MISO in the cycle of the pad rising edge.
"""
import os
import random
import sys

from model import Model, advance

SEED = int(os.environ.get("SEED", "20261122"))
print("SEED", SEED)
NRAND = int(os.environ.get("NTXN", "2000"))
rng = random.Random(SEED)
srng = random.Random(SEED ^ 0x5A5A5A)

BIN_NAMES = (
  ["cmd_write", "cmd_read", "cmd_status", "cmd_unknown"]
  + ["wr_n%d" % n for n in range(13)] + ["rd_n%d" % n for n in range(13)]
  + ["wr_off%d" % k for k in range(4)] + ["rd_off%d" % k for k in range(4)]
  + ["wrap_write", "wrap_read",
     "fifo_tx_write", "fifo_rx_read", "fifo_other_write", "fifo_other_read",
     "fifo_write_off_nonzero", "cross_6fff_write", "cross_6fff_read", "fifo_read_multi_pop", "read4_at_7004",
     "partial_word_discard", "read_prefetch_unclocked", "re_and_pop_same_txn",
     "cut_mid_cmd", "cut_mid_addr", "cut_mid_dummy", "cut_mid_data", "cut_at_byte_boundary",
     "sck_exact8", "sck_slow_irregular", "sck_phase12",
     "cs_setup_min", "cs_setup_long", "cs_hold_min", "cs_hold_long",
     "back_to_back_gap1", "unknown_many_bytes", "status_many_bytes", "status_values_vary",
     "robust_commit_cs_high", "robust_rise_cycle_cs_high",
     "hs_bit1_data", "hs_bit0_data", "hs_bit0_outside_data",
     "rdata_x_cycles", "rdata_valid_cycles",
     "reset_mid_txn", "reset_at_strobe", "reset_miso_high", "reset_release_cs_low",
     "reset_idle", "reset_checked_pre", "disarmed_rise_ignored", "post_reset_txn_checked",
     "random_txns"]
)
COV = dict((n, 0) for n in BIN_NAMES)


def hit(name):
  COV[name] += 1


def mem_default(w):
  return ((w * 0x9E3779B1) ^ (w << 11) ^ 0xA5C31F27) & 0xFFFFFFFF


sim_mem = {}
host_mem = {}


def host_word(a):
  return host_mem.get(a, mem_default(a))


status_tr = []


def status_at(t):
  while len(status_tr) <= t:
    if status_tr and srng.random() < 0.3:
      status_tr.append(status_tr[-1])
    else:
      status_tr.append(srng.randrange(256))
  return status_tr[t]


pad = []
lines = []
model = Model()
hs = {}
hs_act = {}
obs = []
state = {"prev_re_addr": None, "rst_left": 3, "prev_rst": 1, "plan": None, "host_err": 0}


def plan_fires(t, pre):
  p = state["plan"]
  if t >= p["t"]:
    return True
  if p["kind"] == "strobe" and t >= p["t0"] and (pre["we"] or pre["re"] or pre["pop"] or pre["err"]):
    if p["skip"] == 0:
      return True
    p["skip"] -= 1
  return False


def sim_cycle():
  t = len(lines)
  cs, sck, mosi = pad[t - 2] if t >= 2 else (1, 0, 0)
  status = status_at(t)
  rdata = None
  if state["prev_re_addr"] is not None:
    rdata = sim_mem.get(state["prev_re_addr"], mem_default(state["prev_re_addr"]))
  if rdata is None:
    hit("rdata_x_cycles")
  else:
    hit("rdata_valid_cycles")
  rst = 1
  if state["rst_left"] > 0:
    rst = 0
    state["rst_left"] -= 1
  elif state["plan"] is not None and plan_fires(t, model.outputs()):
    rst = 0
    state["rst_left"] = state["plan"]["dur"] - 1
    state["plan"] = None
  pre = model.outputs()
  chk_pre = 0
  if rst == 0:
    if state["prev_rst"] == 1 and t > 0:
      chk_pre = 1
      hit("reset_checked_pre")
      if cs == 0 and model.in_txn:
        hit("reset_mid_txn")
      if cs == 1 and not model.in_txn:
        hit("reset_idle")
      if pre["we"] or pre["re"] or pre["pop"] or pre["err"]:
        hit("reset_at_strobe")
      if pre["miso"]:
        hit("reset_miso_high")
    if state["rst_left"] == 0 and cs == 0 and t > 2:
      hit("reset_release_cs_low")
    model.reset()
    out = model.outputs()
  else:
    if not model.armed and cs == 0 and sck and not model.sck_prev:
      hit("disarmed_rise_ignored")
    out = model.step({"cs_n": cs, "sck": sck, "mosi": mosi, "rdata": rdata, "status": status})
  state["prev_rst"] = rst
  assert out["we"] + out["re"] + out["pop"] <= 1, "two strobes in cycle %d" % t
  state["prev_re_addr"] = out["addr"] if out["re"] else None
  if out["we"]:
    sim_mem[out["addr"]] = out["wdata"]
  if out["we"] or out["re"] or out["pop"] or out["err"]:
    obs.append({"t": t, "cs": cs, "we": out["we"], "re": out["re"], "pop": out["pop"],
                "err": out["err"], "addr": out["addr"], "wdata": out["wdata"]})
  strobe = out["we"] or out["re"] or out["pop"]
  h = 0
  if t in hs:
    h = 2 + hs[t]
    hs_act[t] = out["miso"]
  ivec = ((rdata is not None) << 4) | (rst << 3) | (cs << 2) | (sck << 1) | mosi
  e = (out["miso"] << 4) | (out["we"] << 3) | (out["re"] << 2) | (out["pop"] << 1) | out["err"]
  p = 0
  if chk_pre:
    p = (1 << 5) | (pre["miso"] << 4) | (pre["we"] << 3) | (pre["re"] << 2) | (pre["pop"] << 1) | pre["err"]
  lines.append("%x %x %x %x %x %x %x %x" % (
    ivec, rdata if rdata is not None else 0, status, e,
    out["addr"] if strobe else 0, out["wdata"] if out["we"] else 0, p, h))


def sim_to(n):
  while len(lines) < n:
    sim_cycle()


def phases(mode):
  if mode == "fast":
    return 4, 4
  if mode == "slow":
    return 12, 12
  if mode == "rand":
    return rng.randint(4, 12), rng.randint(4, 12)
  return (4 if rng.random() < 0.5 else rng.randint(4, 12)), (4 if rng.random() < 0.5 else rng.randint(4, 12))


def mk(cmd, addr, n):
  if cmd == 0x02:
    return [cmd, addr >> 8, addr & 255] + [rng.randrange(256) for _ in range(n)]
  if cmd == 0x03:
    return [cmd, addr >> 8, addr & 255, rng.randrange(256)] + [rng.randrange(256) for _ in range(n)]
  return [cmd] + [rng.randrange(256) for _ in range(n)]


def idle(n):
  pad.extend([(1, 0, 0)] * n)
  sim_to(len(pad) + 2)


prev_case = {"n": 0, "reset": False}


def run_case(frame, addr=0, nbits=None, mode="fast", gap=3, pre=None, hold=None, delta=None,
             reset=None, check=True, junk=0.5, tail=0):
  cmd = frame[0]
  full_bits = len(frame) * 8
  total_bits = full_bits if nbits is None else nbits
  mbits = [(frame[k // 8] >> (7 - k % 8)) & 1 for k in range(total_bits)]
  pre = rng.randint(2, 8) if pre is None else pre
  hold = rng.randint(2, 8) if hold is None else hold
  base = len(pad)
  rise_rel, Hs, Ls = [], [], []
  t = gap + pre
  for _ in range(total_bits):
    h, l = phases(mode)
    rise_rel.append(t)
    Hs.append(h)
    Ls.append(l)
    t += h + l
  if total_bits == 0:
    cs_hi = gap + pre + hold
    length = cs_hi
  elif delta is None:
    cs_hi = rise_rel[-1] + Hs[-1] + hold
    length = cs_hi
  else:
    cs_hi = rise_rel[-1] + delta
    length = rise_rel[-1] + Hs[-1] + 2
  cs = [0 if gap <= i < cs_hi else 1 for i in range(length)]
  sck = [0] * length
  for k in range(total_bits):
    for c in range(rise_rel[k], rise_rel[k] + Hs[k]):
      sck[c] = 1
  mo = []
  cur = rng.randint(0, 1)
  for _ in range(length):
    if rng.random() < junk:
      cur = rng.randint(0, 1)
    mo.append(cur)
  for k in range(total_bits):
    for c in range(rise_rel[k] - 2, rise_rel[k] + 3):
      mo[c] = mbits[k]
  pad.extend(zip(cs, sck, mo))
  if tail:
    pad.extend([(1, 0, 0)] * tail)

  rises_ok = total_bits - (1 if (delta == 0 and total_bits > 0) else 0)
  complete = rises_ok // 8
  hdr = {0x02: 3, 0x03: 4}.get(cmd, 1)
  nd = max(0, complete - hdr) if cmd in (2, 3) else 0
  rise_abs = [base + r for r in rise_rel]

  exp_out = [0] * len(frame)
  if cmd == 0x03:
    latch = 0
    a = addr
    for j in range(len(frame) - 4):
      k = a & 3
      if k == 0:
        latch = host_word(a)
      exp_out[4 + j] = (latch >> (8 * k)) & 255
      a = advance(a)
  if cmd == 0x05:
    for i in range(1, len(frame)):
      if 8 * i - 1 >= len(rise_abs):
        break
      exp_out[i] = status_at(rise_abs[8 * i - 1] + 3)

  commits, res, pops = [], [], []
  left = 0
  wrapped = False
  if cmd == 0x02 and complete >= 3:
    a = addr
    asm = 0
    for j in range(nd):
      k = a & 3
      asm |= frame[3 + j] << (8 * k)
      left += 1
      if k == 3:
        commits.append((a & 0xFFFC, asm))
        asm = 0
        left = 0
      if a == 0xFFFF:
        wrapped = True
      a = advance(a)
  if cmd == 0x03 and complete >= 4:
    a = addr
    if a & 3 == 0:
      res.append(a)
    for j in range(nd):
      if a & 3 == 0:
        pops.append(a)
      if a == 0xFFFF:
        wrapped = True
      a = advance(a)
      if a & 3 == 0:
        res.append(a)
  if check:
    for w, v in commits:
      host_mem[w] = v

  if check:
    for k in range(total_bits):
      if delta == 0 and k == total_bits - 1:
        continue
      hs[rise_abs[k]] = (exp_out[k // 8] >> (7 - k % 8)) & 1
  start_lines = len(lines)
  if reset is not None:
    n_blk = length + tail
    state["plan"] = {"kind": reset["kind"], "dur": reset["dur"], "skip": reset.get("skip", 0),
                     "t0": start_lines + 2 + gap + pre,
                     "t": start_lines + rng.randint(3, max(4, n_blk - 4))}
  del obs[:]
  sim_to(len(pad) + 2)
  state["plan"] = None
  my_obs = list(obs)

  if check:
    err_exp = 1 if (cmd not in (2, 3, 5) and complete >= 1) else 0
    got_we = [(o["addr"], o["wdata"]) for o in my_obs if o["we"]]
    got_re = [o["addr"] for o in my_obs if o["re"]]
    got_pop = [o["addr"] for o in my_obs if o["pop"]]
    got_err = sum(o["err"] for o in my_obs)
    for name, got, exp in (("we", got_we, commits), ("re", got_re, res), ("pop", got_pop, pops),
                           ("err", got_err, err_exp)):
      if got != exp:
        state["host_err"] += 1
        print("STROBEFAIL case=%d %s got=%s exp=%s" % (prev_case["n"], name, got, exp))
    for k in range(total_bits):
      if delta == 0 and k == total_bits - 1:
        continue
      i, j = k // 8, k % 8
      act = hs_act[rise_abs[k]]
      exp = (exp_out[i] >> (7 - j)) & 1
      in_data = (cmd == 3 and i >= 4) or (cmd == 5 and i >= 1)
      if act != exp:
        state["host_err"] += 1
        print("HOSTFAIL case=%d byte=%d bit=%d got=%d exp=%d" % (prev_case["n"], i, 7 - j, act, exp))
      if in_data and exp == 1:
        hit("hs_bit1_data")
      if in_data and exp == 0:
        hit("hs_bit0_data")
      if not in_data and act == 0:
        hit("hs_bit0_outside_data")
    for i in range(complete):
      v = 0
      for j in range(8):
        v = (v << 1) | hs_act[rise_abs[8 * i + j]]
      if v != exp_out[i]:
        state["host_err"] += 1
        print("HOSTBYTEFAIL case=%d byte=%d got=%02x exp=%02x" % (prev_case["n"], i, v, exp_out[i]))
    if sim_mem != host_mem:
      for w in sorted(set(sim_mem) | set(host_mem)):
        if sim_mem.get(w) != host_mem.get(w):
          state["host_err"] += 1
          print("MEMFAIL case=%d word=%04x sim=%s host=%s" % (prev_case["n"], w, sim_mem.get(w), host_mem.get(w)))
          break
      host_mem.clear()
      host_mem.update(sim_mem)
  else:
    host_mem.clear()
    host_mem.update(sim_mem)
  for k in range(total_bits):
    hs.pop(rise_abs[k], None)
    hs_act.pop(rise_abs[k], None)

  if check:
    full = nbits is None
    if cmd == 0x02:
      if nd >= 1:
        hit("cmd_write")
      if full and nd <= 12:
        hit("wr_n%d" % nd)
      if full and nd >= 1:
        hit("wr_off%d" % (addr & 3))
      if wrapped and any(o["we"] and o["addr"] == 0 for o in my_obs):
        hit("wrap_write")
      if 0x6FFD <= addr <= 0x6FFF and nd >= 4 and any(o["we"] and o["addr"] == 0x7000 for o in my_obs):
        hit("cross_6fff_write")
      if 0x7000 <= addr <= 0x7003 and any(o["we"] and o["addr"] == 0x7000 for o in my_obs):
        hit("fifo_tx_write")
      if (addr >> 12) == 7 and not (0x7000 <= addr <= 0x7007) and any(o["we"] for o in my_obs):
        hit("fifo_other_write")
      if (addr >> 12) == 7 and (addr & 3) and any(o["we"] for o in my_obs):
        hit("fifo_write_off_nonzero")
      if left > 0 and len([o for o in my_obs if o["we"]]) == len(commits):
        hit("partial_word_discard")
    if cmd == 0x03:
      if nd >= 1:
        hit("cmd_read")
      if full and nd <= 12:
        hit("rd_n%d" % nd)
      if full and nd >= 1:
        hit("rd_off%d" % (addr & 3))
      if wrapped and any(o["re"] and o["addr"] == 0 for o in my_obs):
        hit("wrap_read")
      if (0x6FFD <= addr <= 0x6FFF and nd >= 6
          and len([o for o in my_obs if o["pop"] and o["addr"] == 0x7000]) >= 1
          and any(o["re"] and o["addr"] == 0x7000 for o in my_obs)):
        hit("cross_6fff_read")
      if 0x7004 <= addr <= 0x7007 and len([o for o in my_obs if o["pop"] and o["addr"] == 0x7004]) >= 2:
        hit("fifo_read_multi_pop")
      if 0x7004 <= addr <= 0x7007 and any(o["pop"] and o["addr"] == 0x7004 for o in my_obs):
        hit("fifo_rx_read")
      if (addr >> 12) == 7 and not (0x7000 <= addr <= 0x7007) and any(o["pop"] for o in my_obs):
        hit("fifo_other_read")
      if (addr == 0x7004 and full and nd == 4 and len([o for o in my_obs if o["re"]]) == 2
          and len([o for o in my_obs if o["pop"]]) == 1):
        hit("read4_at_7004")
      if len([o for o in my_obs if o["re"]]) > len([o for o in my_obs if o["pop"]]):
        hit("read_prefetch_unclocked")
    if cmd == 0x05:
      if complete >= 2:
        hit("cmd_status")
      if complete >= 5:
        hit("status_many_bytes")
      if len(set(exp_out[1:complete])) > 1:
        hit("status_values_vary")
    if cmd not in (2, 3, 5):
      if any(o["err"] for o in my_obs):
        hit("cmd_unknown")
      if complete >= 4 and sum(o["err"] for o in my_obs) == 1:
        hit("unknown_many_bytes")
    if any(o["re"] for o in my_obs) and any(o["pop"] for o in my_obs):
      hit("re_and_pop_same_txn")
    if nbits is not None and nbits < full_bits and nbits > 0:
      i = nbits // 8
      if nbits % 8 == 0:
        hit("cut_at_byte_boundary")
      elif i == 0:
        hit("cut_mid_cmd")
      elif cmd in (2, 3) and i in (1, 2):
        hit("cut_mid_addr")
      elif cmd == 3 and i == 3:
        hit("cut_mid_dummy")
      elif i >= hdr:
        hit("cut_mid_data")
    if total_bits >= 16 and delta is None and mode == "fast" and all(h == 4 for h in Hs) and all(l == 4 for l in Ls[:-1]):
      hit("sck_exact8")
    if total_bits >= 16 and max(Hs + Ls[:-1]) >= 8 and len(set(Hs + Ls[:-1])) >= 3:
      hit("sck_slow_irregular")
    if total_bits >= 16 and (12 in Hs or 12 in Ls[:-1]):
      hit("sck_phase12")
    if total_bits >= 8:
      if pre == 2:
        hit("cs_setup_min")
      if pre >= 6:
        hit("cs_setup_long")
      if delta is None and hold == 2:
        hit("cs_hold_min")
      if delta is None and hold >= 6:
        hit("cs_hold_long")
    if gap == 1 and prev_case["n"] > 0:
      hit("back_to_back_gap1")
    if delta == 1 and any(o["cs"] == 1 for o in my_obs):
      hit("robust_commit_cs_high")
    if delta == 0 and total_bits > 0 and complete >= 1:
      hit("robust_rise_cycle_cs_high")
    if prev_case["reset"] and complete >= 1:
      hit("post_reset_txn_checked")
  prev_case["n"] += 1
  prev_case["reset"] = reset is not None


def reset_case(cmd, addr, n, kind, dur, skip=0, mode="fast", nbits=None):
  run_case(mk(cmd, addr, n), addr=addr, mode=mode, nbits=nbits, gap=rng.randint(1, 4),
           reset={"kind": kind, "dur": dur, "skip": skip}, check=False, tail=24)


def main():
  idle(6)
  # basic round trip, then offset x length grid for write and read
  run_case(mk(2, 0x0100, 4), 0x0100)
  run_case(mk(3, 0x0100, 8), 0x0100)
  run_case(mk(5, 0, 6))
  for cmd in (0x00, 0x01, 0x04, 0x06, 0x07, 0x0A, 0x82, 0xFF, 0x9F, 0x42):
    run_case(mk(cmd, 0, rng.randint(0, 6)), mode=rng.choice(["fast", "mix"]))
  for cmd in (2, 3):
    for off in range(4):
      for n in range(13):
        a = 0x0200 + 0x40 * n + off
        run_case(mk(cmd, a, n), a, mode=rng.choice(["fast", "fast", "mix", "rand"]), gap=rng.randint(1, 5))
  for n in range(0, 13):
    run_case(mk(5, 0, n), mode=rng.choice(["fast", "mix", "rand"]))
  # wrap at 0xFFFF and FIFO region
  for a in (0xFFFC, 0xFFFD, 0xFFFE, 0xFFFF):
    for n in (4, 7, 9):
      run_case(mk(2, a, n), a)
      run_case(mk(3, a, n), a)
  for a in (0x7000, 0x7001, 0x7002, 0x7003, 0x7ABC, 0x7FFF, 0x7FFC, 0x7100):
    for n in (1, 4, 5, 8, 11):
      run_case(mk(2, a, n), a, mode=rng.choice(["fast", "mix"]))
  for a in (0x7004, 0x7005, 0x7006, 0x7007, 0x7ABC, 0x7FFF, 0x7100, 0x7000):
    for n in (0, 1, 3, 4, 5, 8, 9, 12):
      run_case(mk(3, a, n), a, mode=rng.choice(["fast", "mix"]))
  # transactions crossing 0x6FFF -> 0x7000
  for a in (0x6FFD, 0x6FFE, 0x6FFF):
    for n in (6, 9, 12):
      run_case(mk(2, a, n), a, mode=rng.choice(["fast", "mix"]))
      run_case(mk(3, a, n), a, mode=rng.choice(["fast", "mix"]))
  # write then read back
  for a, n in ((0x0300, 8), (0x7000, 8), (0x0301, 7)):
    run_case(mk(2, a, n), a)
    run_case(mk(3, a, n + 4), a)
  # CS_n rise at every bit position
  for cmd, a, n in ((2, 0x0400, 6), (3, 0x0400, 5), (3, 0x7004, 5), (5, 0, 3), (7, 0, 3)):
    f = mk(cmd, a, n)
    for nb in range(0, len(f) * 8):
      run_case(f, a, nbits=nb, mode=rng.choice(["fast", "mix"]))
  # host timing extremes
  for mode in ("fast", "slow", "rand", "mix"):
    run_case(mk(3, 0x0500, 6), 0x0500, mode=mode, pre=2, hold=2)
    run_case(mk(2, 0x0500, 6), 0x0500, mode=mode, pre=8, hold=8, junk=0.9)
    run_case(mk(5, 0, 6), mode=mode, pre=2, hold=8, junk=0.0)
  for _ in range(20):
    run_case(mk(rng.choice([2, 3, 5]), 0x0600, rng.randint(0, 6)), 0x0600, gap=1, mode="fast")
  # CS_n rise at or right after the commit-producing rise (outside host bounds)
  for delta in (0, 1, 2):
    for cmd, a, n in ((2, 0x0700, 4), (2, 0x0703, 1), (3, 0x0700, 0), (3, 0x0700, 4), (3, 0x0700, 1),
                      (3, 0x7004, 4), (7, 0, 0), (5, 0, 0), (5, 0, 2)):
      run_case(mk(cmd, a, n), a, delta=delta, gap=2, tail=4)
  for _ in range(4):
    for cmd, a, n in ((2, 0x0700, 4), (2, 0x0703, 1), (3, 0x0700, 0), (3, 0x0700, 4), (3, 0x0700, 1),
                      (3, 0x7004, 4), (7, 0, 0), (5, 0, 0), (5, 0, 2)):
      run_case(mk(cmd, a, n), a, delta=rng.choice([0, 1, 1]), gap=2, tail=4)
  for _ in range(8):
    for cmd, a, n in ((2, 0x0700, 4), (2, 0x0703, 1), (3, 0x0700, 4), (3, 0x7004, 4), (5, 0, 2)):
      run_case(mk(cmd, a, n), a, delta=0, gap=2, tail=4)
      run_case(mk(cmd, a, n), a, delta=1, gap=2, tail=4)
  for _ in range(8):
    for a in (0x6FFD, 0x6FFE, 0x6FFF):
      run_case(mk(2, a, 8), a, mode=rng.choice(["fast", "mix"]))
      run_case(mk(3, a, 10), a, mode=rng.choice(["fast", "mix"]))
  for _ in range(24):
    run_case(mk(3, 0x7004, 4), 0x7004, mode=rng.choice(["fast", "mix", "rand"]), gap=rng.randint(1, 4))
  for _ in range(60):
    reset_case(rng.choice([2, 3]), 0x0B00, 8, "strobe", rng.randint(1, 3), skip=rng.randint(0, 1))
    run_case(mk(2, 0x0B00, 4), 0x0B00, gap=2)
  for _ in range(24):
    reset_case(2, 0x0A00, 0, "at", rng.randint(1, 3), nbits=0)
    run_case(mk(3, 0x0A00, 4), 0x0A00, gap=2)
  # reset mid-transaction, at strobe cycles, with CS_n low across the release
  frames = ((2, 0x0800, 8), (3, 0x0800, 8), (5, 0, 6), (7, 0, 4), (3, 0x7004, 9), (2, 0x7001, 7))
  for rep in range(3):
    for cmd, a, n in frames:
      for kind in ("strobe", "at", "at"):
        reset_case(cmd, a, n, kind, rng.randint(1, 3), skip=rng.randint(0, 2),
                   mode=rng.choice(["fast", "mix"]))
        run_case(mk(rng.choice([2, 3, 5]), 0x0900, rng.randint(1, 5)), 0x0900, gap=rng.randint(1, 3))
  # reset while idle, then a transaction one cycle after cs_n is seen high
  for _ in range(6):
    run_case(mk(2, 0x0A00, 4), 0x0A00, gap=2, tail=0, check=True)
    reset_case(2, 0x0A00, 0, "at", rng.randint(1, 3), nbits=0)
    run_case(mk(3, 0x0A00, 4), 0x0A00, gap=1)
  # seeded random
  for _ in range(NRAND):
    r = rng.random()
    cmd = 2 if r < 0.36 else 3 if r < 0.72 else 5 if r < 0.86 else rng.choice(
      [0x00, 0x01, 0x04, 0x06, 0x07, 0x0A, 0x12, 0x42, 0x82, 0x83, 0x85, 0xFF, 0x9F])
    c = rng.random()
    if c < 0.35:
      a = rng.randrange(65536)
    elif c < 0.55:
      a = 0x7000 | rng.randrange(4096)
    elif c < 0.65:
      a = rng.choice([0x7000, 0x7001, 0x7002, 0x7003, 0x7004, 0x7005, 0x7006, 0x7007])
    elif c < 0.75:
      a = 0xFFF0 + rng.randrange(16)
    else:
      a = rng.randrange(0x40)
    n = rng.randint(0, 12)
    f = mk(cmd, a, n)
    nb = None
    if rng.random() < 0.08:
      nb = rng.randint(1, len(f) * 8 - 1)
    mode = rng.choices(["fast", "mix", "rand", "slow"], [45, 25, 25, 5])[0]
    gap = rng.choice([1, 1, 2, 3, 4, 6, 10])
    if rng.random() < 0.02:
      reset_case(cmd, a, n, rng.choice(["at", "strobe"]), rng.randint(1, 3), skip=rng.randint(0, 2), mode=mode)
    else:
      run_case(f, a, nbits=nb, mode=mode, gap=gap, junk=rng.choice([0.0, 0.5, 0.9]))
    hit("random_txns")
  idle(24)


main()

with open("vectors.txt", "w") as fh:
  fh.write("\n".join(lines))
  fh.write("\n")
print("LINES", len(lines))
print("HOSTCHECK_ERRORS", state["host_err"])
MIN_HITS = {"robust_commit_cs_high": 20, "robust_rise_cycle_cs_high": 20, "reset_at_strobe": 20,
            "reset_idle": 20, "read4_at_7004": 20, "cross_6fff_write": 20, "cross_6fff_read": 20}
bad = [n for n, c in COV.items() if c < MIN_HITS.get(n, 1)]
for n in BIN_NAMES:
  print("COVER", n, COV[n])
if COV["random_txns"] < NRAND:
  bad.append("random_txns<%d" % NRAND)
if bad:
  print("COVERAGE GAPS", " ".join(bad))
if bad or state["host_err"]:
  sys.exit(1)
