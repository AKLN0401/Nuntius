from model import Model


def inp(**kw):
  d = dict(rst_n=1, cfg_we=0, cfg_off=0, cfg_wdata=0, pad_in=0, val0=0, oe0=0, val1=0, oe1=0)
  d.update(kw)
  return d


def wr(m, off, data, **kw):
  return m.step(inp(cfg_we=1, cfg_off=off, cfg_wdata=data, **kw))


def rd(m, off, **kw):
  return m.step(inp(cfg_off=off, **kw))


m = Model()

# reset state
o = rd(m, 0)
assert o["cfg_rdata"] == 0 and o["uo"] == 0 and o["uio_out"] == 0 and o["uio_oe"] == 0

# owner write, readback zero-extended, one-cycle pad latency, uo ignores oe
o = wr(m, 0x00, 0xFFFFFF00 | 0b00101)  # pad 0: engine 0, logical pin 1
assert o["cfg_err_set"] == 0
assert rd(m, 0x00)["cfg_rdata"] == 0b00101
o = rd(m, 0x04, val0=0x02, oe0=0x00)
assert o["uo"] == 0  # flop still holds previous capture
o = rd(m, 0x04)
assert o["uo"] == 1  # captured with oe 0

# owner 2 on a uio pad (pad 7), pin 3
wr(m, 0x1C, (3 << 2) | 2)
rd(m, 0, val1=0x08, oe1=0x08)
o = rd(m, 0, val1=0x00, oe1=0x00)
assert o["uio_out"] == 1 and o["uio_oe"] == 1
o = rd(m, 0)
assert o["uio_out"] == 0 and o["uio_oe"] == 0

# the capture uses start-of-cycle OWNER: a write in the same cycle does not affect it
wr(m, 0x20, (0 << 2) | 1, val0=1, oe0=1)  # pad 8 becomes engine 0 pin 0 at end of cycle
o = rd(m, 0)
assert o["uio_out"] >> 1 & 1 == 0
o = rd(m, 0, val0=1, oe0=1)
o = rd(m, 0)
assert o["uio_out"] >> 1 & 1 == 1 and o["uio_oe"] >> 1 & 1 == 1

# owner 3: stored, read back, outputs unowned, error set
o = wr(m, 0x24, 0x1F)
assert o["cfg_err_set"] == 1
assert rd(m, 0x24)["cfg_rdata"] == 0x1F
rd(m, 0, val0=0xFF, oe0=0xFF, val1=0xFF, oe1=0xFF)
o = rd(m, 0)
assert o["uio_out"] >> 2 & 1 == 0 and o["uio_oe"] >> 2 & 1 == 0

# fan-out: one pin owns a uo pad and a uio pad
m = Model()
wr(m, 4 * 6, 1 | (4 << 2))
wr(m, 4 * 14, 1 | (4 << 2))
rd(m, 0, val0=0x10, oe0=0x10)
o = rd(m, 0)
assert o["uo"] == 0x40 and o["uio_out"] == 0x80 and o["uio_oe"] == 0x80

# INSEL: stored, error above 12, 13-15 select pad 0, readback raw
m = Model()
for e in range(2):
  for l in range(8):
    off = 0x40 + 4 * (8 * e + l)
    o = wr(m, off, 0xABCDEF00 | l)
    assert o["cfg_err_set"] == 0
    assert rd(m, off)["cfg_rdata"] == l
o = rd(m, 0, pad_in=0b0000010000001)
assert o["lin0"] == 0x81  # lane l reads pad l
o = wr(m, 0x40 + 4 * 3, 12)
assert o["cfg_err_set"] == 0
for v in (13, 14, 15):
  o = wr(m, 0x40 + 4 * 3, v)
  assert o["cfg_err_set"] == 1
  assert rd(m, 0x40 + 4 * 3)["cfg_rdata"] == v
  assert rd(m, 0, pad_in=1)["lin0"] >> 3 & 1 == 1
  assert rd(m, 0, pad_in=0x1FFE)["lin0"] >> 3 & 1 == 0
wr(m, 0x40 + 4 * (8 + 2), 12)
assert rd(m, 0, pad_in=1 << 12)["lin1"] == 1 << 2
wr(m, 0x40 + 4 * (8 + 2), 5)
assert rd(m, 0, pad_in=1 << 5)["lin1"] >> 2 & 1 == 1

# lin is combinational with a write: old mapping applies in the write cycle
m = Model()
o = wr(m, 0x40, 3, pad_in=0b1000)
assert o["lin0"] & 1 == 0
assert rd(m, 0, pad_in=0b1000)["lin0"] & 1 == 1

# reserved offsets: no state change, no error, read 0
m = Model()
wr(m, 0x00, 0x15)
for off in (0x3C, 0x80, 0x84, 0x100, 0x800, 0xFFC):
  o = wr(m, off, 0xFFFFFFFF)
  assert o["cfg_err_set"] == 0
  assert rd(m, off)["cfg_rdata"] == 0
assert rd(m, 0x00)["cfg_rdata"] == 0x15
assert rd(m, 0x7C)["cfg_rdata"] == 0

# cfg_off[1:0] ignored
wr(m, 0x05, 0x0A)
assert rd(m, 0x04)["cfg_rdata"] == 0x0A and rd(m, 0x07)["cfg_rdata"] == 0x0A

# no write, no error and no state change
o = m.step(inp(cfg_we=0, cfg_off=0x04, cfg_wdata=0xFFFFFFFF))
assert o["cfg_err_set"] == 0 and rd(m, 0x04)["cfg_rdata"] == 0x0A

# reset mid-run clears registers and pad flops; outputs show reset state in the reset cycle
m = Model()
wr(m, 0x00, 1)
wr(m, 0x40, 7)
rd(m, 0, val0=1, oe0=1)
o = m.step(inp(rst_n=0, cfg_off=0x00, val0=1, oe0=1, pad_in=0x80))
assert o["cfg_rdata"] == 0 and o["uo"] == 0 and o["lin0"] == 0
o = rd(m, 0x40)
assert o["cfg_rdata"] == 0 and o["uo"] == 0 and o["cfg_err_set"] == 0

# owner 0 gives value 0 and enable 0
m = Model()
wr(m, 0x38, 0b11100)
rd(m, 0, val0=0xFF, oe0=0xFF, val1=0xFF, oe1=0xFF)
assert rd(m, 0)["uio_out"] >> 7 == 0

# a write during a reset cycle is dropped
m = Model()
m.step(inp(rst_n=0, cfg_we=1, cfg_off=0x00, cfg_wdata=0x0B))
assert rd(m, 0x00)["cfg_rdata"] == 0

print("test_model OK")
