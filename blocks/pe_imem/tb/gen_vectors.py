# Columns (hex, one line per clock cycle):
#   en we addr wdata exp_valid exp_rdata
# exp_* is rdata after the cycle's rising edge. exp_valid: 0 skip, 1 compare exp_rdata, 2 expect X.
import os
import random
import sys
from model import Model

SEED = int(os.environ.get("SEED", "1"))
print("SEED", SEED)
rnd = random.Random(SEED)

m = Model()
lines = []
cover = {}
written = set()
read_back = set()
state = {"pend": None, "pend_w": False, "prev": None, "idle": 0, "last_read_addr": None}
random_cycles = 0


def hit(name, cond=True):
  cover.setdefault(name, 0)
  if cond:
    cover[name] += 1


for g in ("read_unwritten", "write_then_read_same", "read_read_diff", "idle_hold_8", "write_same_as_last_read",
          "write_holds_rdata", "we_without_en", "addr_0", "addr_255", "data_zero", "data_ones",
          "all_addrs_written", "all_addrs_read_back", "random_5000", "unwritten_then_write_then_read",
          "back_to_back_write_read_diff", "write_after_unwritten_read_x"):
  hit(g, False)


def prev_pend_ok(addr):
  return state["pend"] == addr


def cycle(en, we, addr, wdata):
  prev = state["prev"]
  old_rdata = m.rdata
  if en and not we and addr not in m.mem:
    hit("read_unwritten")
  if en and not we and prev and prev[0] and prev[1] and prev[2] == addr:
    hit("write_then_read_same")
  if en and not we and prev and prev[0] and not prev[1] and prev[2] != addr:
    hit("read_read_diff")
  if en and we and prev and prev[0] and not prev[1] and prev[2] == addr and old_rdata is not None:
    hit("write_same_as_last_read")
  if en and we and old_rdata is not None:
    hit("write_holds_rdata")
  if en and not we and prev and prev[0] and prev[1] and prev[2] != addr:
    hit("back_to_back_write_read_diff")
  if not en and we:
    hit("we_without_en")
  if en and addr == 0:
    hit("addr_0")
  if en and addr == 255:
    hit("addr_255")
  if en and we and wdata == 0:
    hit("data_zero")
  if en and we and wdata == 0xFFFFFFFF:
    hit("data_ones")
  if not en and old_rdata is not None:
    state["idle"] += 1
    if state["idle"] == 8:
      hit("idle_hold_8")
  else:
    state["idle"] = 0
  if en and we and prev_pend_ok(addr):
    state["pend_w"] = True
  if en and not we:
    if state["pend"] == addr and state["pend_w"]:
      hit("unwritten_then_write_then_read")
    state["pend"] = addr if addr not in m.mem else None
    state["pend_w"] = False
  exp = m.step(en, we, addr, wdata)
  if en and we:
    written.add(addr)
  if en and not we and addr in written:
    read_back.add(addr)
  state["prev"] = (en, we, addr)
  if exp is not None:
    valid = 1
  elif m.x_from_read and not (en and not we):
    valid = 2
    if en and we:
      hit("write_after_unwritten_read_x")
  else:
    valid = 0
  lines.append("%x %x %02x %08x %x %08x" % (en, we, addr, wdata, valid, exp or 0))


def pat(a):
  return (a * 0x01010101 ^ 0x9E3779B9 ^ (a << 13)) & 0xFFFFFFFF


# directed: unwritten read, then write it, rdata stays X until re-read
cycle(0, 0, 0, 0)
cycle(1, 0, 5, 0)
cycle(1, 1, 5, 0x11111111)
cycle(0, 0, 0, 0)
cycle(1, 0, 5, 0)
cycle(1, 0, 200, 0)                       # unwritten again
cycle(1, 0, 5, 0)
# write every address, then read all back
for a in range(256):
  cycle(1, 1, a, pat(a))
for a in range(256):
  cycle(1, 0, a, 0)
for a in (0, 255):
  cycle(1, 1, a, 0xFFFFFFFF)
  cycle(1, 0, a, 0)
  cycle(1, 1, a, 0)
  cycle(1, 0, a, 0)
# back-to-back write-read same, then different, read-read
cycle(1, 1, 10, 0xCAFEF00D)
cycle(1, 0, 10, 0)
cycle(1, 1, 11, 0x0BADF00D)
cycle(1, 0, 10, 0)
cycle(1, 0, 11, 0)
cycle(1, 0, 12, 0)
# rdata hold across writes and idles
cycle(1, 0, 10, 0)
cycle(1, 1, 10, 0x12345678)               # write to the address just read: rdata keeps old
cycle(1, 1, 20, 0x87654321)
for _ in range(12):
  cycle(0, 0, rnd.randrange(256), rnd.getrandbits(32))
cycle(0, 1, 10, 0xFFFFFFFF)               # we without en: no write
cycle(1, 0, 10, 0)
cycle(1, 0, 10, 0)

# random: small hot pool plus full range
pool = [rnd.randrange(256) for _ in range(8)]
for _ in range(6000):
  r = rnd.random()
  addr = rnd.choice(pool) if rnd.random() < 0.6 else rnd.randrange(256)
  wdata = rnd.getrandbits(32)
  if r < 0.35:
    cycle(1, 1, addr, wdata)
  elif r < 0.7:
    cycle(1, 0, addr, wdata)
  else:
    cycle(0, rnd.getrandbits(1), addr, wdata)
  random_cycles += 1

if len(written) == 256:
  hit("all_addrs_written")
if len(read_back) == 256:
  hit("all_addrs_read_back")
if random_cycles >= 5000:
  hit("random_5000")

with open("vectors.txt", "w") as f:
  f.write("\n".join(lines) + "\n")

gap = 0
for k in sorted(cover):
  print("COVER", k, cover[k])
  if cover[k] == 0:
    gap = 1
print("VECTORS", len(lines))
sys.exit(gap)
