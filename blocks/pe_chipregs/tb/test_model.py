from model import Model


def inp(**kw):
  d = dict(rst_n=1, cfg_we=0, cfg_off=0, cfg_wdata=0, err_set=0, irq_set0=0, irq_clr0=0, irq_set1=0,
           irq_clr1=0, running=0, tx_full=0, rx_empty=0, tx_level0=0, rx_level0=0, tx_level1=0, rx_level1=0)
  d.update(kw)
  return d


def idle(m, **kw):
  return m.step(inp(**kw))


def wr(m, off, data, **kw):
  return m.step(inp(cfg_we=1, cfg_off=off, cfg_wdata=data, **kw))


m = Model()

# reset state and TIME counting from 0 (empty, not full: STATUS 0)
for n in range(4):
  o = idle(m, rx_empty=3, tx_full=3)
  assert o["timestamp"] == n and o["cfg_rdata"] == 0 and o["irq"] == 0 and o["status"] == 0

# STATUS: each bit; empty/full inverted; read at 0x00
o = idle(m, running=0b11, rx_empty=0b11, tx_full=0b00)
assert o["status"] == 0b10100011 and o["cfg_rdata"] == o["status"]
o = idle(m, running=0b00, rx_empty=0b01, tx_full=0b10)
assert o["status"] == 0b01100000
o = idle(m, running=0b00, rx_empty=0b10, tx_full=0b01)
assert o["status"] == 0b10010000
o = idle(m, running=0b10, rx_empty=0b11, tx_full=0b11)
assert o["status"] == 0b00000010

# ERR set, STATUS[3], sticky, read at 0x04
m = Model()
idle(m, err_set=0b101)
o = idle(m, cfg_off=0x04, rx_empty=3, tx_full=3)
assert o["cfg_rdata"] == 0b101 and o["status"] == 0x08
o = idle(m, cfg_off=0x04)
assert o["cfg_rdata"] == 0b101
# host clear of one bit; set-vs-clear same bit: clear wins, ends 0
o = wr(m, 0x04, 0xFFFFF800 | 0b001, err_set=0b001)
o = idle(m, cfg_off=0x04)
assert o["cfg_rdata"] == 0b100
# clear with same-cycle set on another bit keeps the set
wr(m, 0x04, 0x100, err_set=0x002)
assert idle(m, cfg_off=0x04)["cfg_rdata"] == 0b110
# bits above 10 neither stored nor cleared
wr(m, 0x04, 0xFFFFFFFF, err_set=0x7FF)
assert idle(m, cfg_off=0x04)["cfg_rdata"] == 0
assert idle(m)["status"] & 8 == 0
idle(m, err_set=0x7FF)
assert idle(m, cfg_off=4)["cfg_rdata"] == 0x7FF
wr(m, 0x04, 0x7FF)
assert idle(m, cfg_off=4)["cfg_rdata"] == 0

# IRQ: set, clear by each engine, outputs start-of-cycle
m = Model()
o = idle(m, irq_set0=0x81)
assert o["irq"] == 0
o = idle(m, irq_set1=0x02, cfg_off=0x08)
assert o["irq"] == 0x81 and o["cfg_rdata"] == 0x81 and o["status"] & 4
o = idle(m, irq_clr0=0x80)
assert o["irq"] == 0x83
o = idle(m, irq_clr1=0x02)
assert o["irq"] == 0x03 and o["status"] & 4 == 0
assert idle(m)["irq"] == 0x01
# set wins over clear: same engine, cross engine
m = Model()
idle(m, irq_set0=0x0F)
idle(m, irq_set0=0x01, irq_clr0=0x01, irq_clr1=0x0E, irq_set1=0x02)
o = idle(m)
assert o["irq"] == 0x03
# both engines act on different flags in one cycle
m = Model()
idle(m, irq_set0=0xF0)
idle(m, irq_set0=0x01, irq_clr0=0x10, irq_set1=0x02, irq_clr1=0x20)
assert idle(m)["irq"] == 0xC3

# host IRQ clear lands one cycle after the write
m = Model()
idle(m, irq_set0=0xFF)
o = wr(m, 0x08, 0xFFFFFF0F)
assert o["irq"] == 0xFF
o = idle(m)
assert o["irq"] == 0xFF  # write cycle's end stored P; clear lands at the end of the next cycle
o = idle(m)
assert o["irq"] == 0xF0
assert idle(m)["irq"] == 0xF0
# clear and engine set of the same flag in the landing cycle: set wins
m = Model()
idle(m, irq_set0=0x03)
wr(m, 0x08, 0x03)
idle(m, irq_set1=0x01)
assert idle(m)["irq"] == 0x01
assert idle(m)["irq"] == 0x01  # P does not stick
# two consecutive host writes, each lands one cycle after its own write
m = Model()
idle(m, irq_set0=0xFF)
wr(m, 0x08, 0x0F)
wr(m, 0x08, 0xF0)
assert idle(m)["irq"] == 0xF0
assert idle(m)["irq"] == 0x00

# LEVELS
m = Model()
o = idle(m, tx_level0=1, rx_level0=2, tx_level1=5, rx_level1=7, cfg_off=0x0C)
assert o["levels"] == 0x7521 and o["cfg_rdata"] == 0x7521
assert idle(m, tx_level0=7, cfg_off=0x0C)["levels"] == 0x0007

# TIME: counter, writes ignored, wrap
m = Model()
idle(m)
wr(m, 0x10, 0xFFFFFFFF)
o = idle(m, cfg_off=0x10)
assert o["timestamp"] == 2 and o["cfg_rdata"] == 2
m.time = 0xFFFFFFFF
assert idle(m)["timestamp"] == 0xFFFFFFFF
assert idle(m)["timestamp"] == 0

# read-only and reserved offsets: writes ignored, reads 0
m = Model()
idle(m, err_set=1, irq_set0=1)
for off in (0x00, 0x0C, 0x10, 0x14, 0x800, 0xFFC):
  wr(m, off, 0xFFFFFFFF)
o = idle(m, cfg_off=0x04)
assert o["cfg_rdata"] == 1 and o["irq"] == 1
for off in (0x14, 0x18, 0x7FC, 0xFFC):
  assert idle(m, cfg_off=off)["cfg_rdata"] == 0
# cfg_off[1:0] ignored
assert idle(m, cfg_off=0x07)["cfg_rdata"] == 1

# reset mid-run clears ERR, IRQ, pending clear and TIME
m = Model()
idle(m, err_set=0x7FF, irq_set0=0xFF)
wr(m, 0x08, 0xFF)
o = idle(m, rst_n=0, cfg_off=0x04)
assert o["cfg_rdata"] == 0 and o["irq"] == 0 and o["timestamp"] == 0
o = idle(m, cfg_off=0x04)
assert o["cfg_rdata"] == 0 and o["irq"] == 0 and o["timestamp"] == 0
assert idle(m)["timestamp"] == 1

print("test_model OK")
