"""Unit tests for the chip-level model: plain asserts, no simulator. Run: python3 test_model.py"""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

from model import Top, pad_env  # noqa: E402  (puts sw/ on the path)
from driver import Driver, new_driver  # noqa: E402
import isa  # noqa: E402


def trace(d):
  rec = []
  d.hooks.append(lambda dd, r: rec.append(r))
  return rec


def load(d, e, words):
  d.write(0x1000 * e, words)


def start(d, e):
  d.write(0x4000 + 0x100 * e, [1])


# pad environment (spec Verification notes)
assert pad_env(0xFF, 0x00, (0, 0, 0, 0)) == 0xFF
assert pad_env(0x00, 0x00, (0, 0, 0, 0)) == 0xFF
assert pad_env(0x00, 0x00, (0x01, 0x00, 0, 0)) == 0xFE
assert pad_env(0x00, 0x00, (0x01, 0x01, 0x00, 0)) == 0xFF
assert pad_env(0b0000_0101, 0b0000_0100, (0, 0, 0b0000_0010, 0)) == 0b1111_1101 | 0b100
assert pad_env(0b0000_0001, 0x00, (0, 0, 0, 0b0000_0010)) == 0xFF  # loopback of out[0]=1
assert pad_env(0b0000_0000, 0x00, (0, 0, 0, 0b0000_0010)) == 0xFD  # loopback of out[0]=0
assert pad_env(0xFF, 0xFF, (0, 0, 0xFF, 0xFF)) == 0xFF  # oe wins
assert pad_env(0, 0, (0x00, 0x00, 0x04, 0x04)) == 0xFB  # low beats loopback

# reset numbering: internal reset for the low cycles and 2 more, ISS cycle 0 is the third
t = Top()
outs = []
for k in range(3):
  outs.append(t.cycle(0, 0x02))
for k in range(6):
  outs.append(t.cycle(1, 0x02))
assert [o["live"] for o in outs] == [False] * 5 + [True] * 4
assert all(o["uo_out"] == 0 and o["err"] == 0 for o in outs[:5])
assert t.cycle_no == 4
# the host model is not yet armed in the first cycles: the delayed cs_n is 0 then 1
t = Top()
t.cycle(0, 0)
for _ in range(2):
  t.cycle(1, 0)
assert t.d1 == (0, 0, 0) and t.d2 == (0, 0, 0)
t.cycle(1, 0x02)  # live cycle 0 with CS_n pad 1
assert t.d1 == (0, 1, 0) and t.d2 == (0, 0, 0)
t.cycle(1, 0x02)
t.cycle(1, 0x02)
assert t.d2 == (0, 1, 0)
# a one-cycle assertion is enough, and assertion zeros the pads at once
t = Top()
t.reset()
t.cycle(1, 0x02)
t.cycle(1, 0x02)
t.cycle(1, 0x02)
t.chip.err = 5
t.chip.uio_out = 0xAA
t.chip.uo_out = 0x55
o = t.cycle(0, 0x02)
assert not o["live"] and o["uio_out"] == 0 and o["uo_out"] == 0 and o["err"] == 0
assert t.chip.err == 0 and t.chip.uio_out == 0
assert [t.cycle(1, 0x02)["live"] for _ in range(3)] == [False, False, True]

# vector lines carry the pad rst_n phase (0.1 ns after the clock edge); a one-clock assertion may not release earlier
# in its cycle than it asserted
vl = []
d = new_driver(lines=vl)
d.reset(low=1, quiet=2, phases=(95, 95))
d.reset(low=2, quiet=1, phases=(1, 95))
assert all(len(x.split()) == 16 for x in vl)
assert [x.split()[:2] for x in vl] == [["0", "5f"], ["1", "5f"], ["1", "28"],
                                       ["0", "01"], ["0", "28"], ["1", "5f"]]
try:
  d.reset(low=1, phases=(60, 20))
  raise SystemExit("one-clock reset released before its assertion phase was accepted")
except AssertionError:
  pass

# SPI write and read of instruction memory at pin level; sampled MISO equals the ISS state
d = new_driver()
d.reset()
words = [0x12345678, 0x0, 0xFFFFFFFF, 0x80000001]
d.write(0x0000, words)
assert d.top.chip.engines[0].imem[:4] == words
assert d.read(0x0000, 4) == words
d.write(0x1000, words[:2])
assert d.top.chip.engines[1].imem[:2] == words[:2]
assert d.read(0x1004, 1) == [words[1]]
# aliasing of instruction memory and LCT; LCT is 10 bits
d.write(0x0C08, [0xCAFEBABE])
assert d.top.chip.engines[0].imem[2] == 0xCAFEBABE
assert d.read(0x0408, 1) == [0xCAFEBABE]
d.write(0x2204, [0xFFFFFFFF])
assert d.top.chip.lanes[0].table[1] == 0x3FF
assert d.read(0x2404, 1) == [0x3FF]
# partial word discarded when CS_n rises, STATUS command
d.raw([0x02, 0x00, 0x10, 0xAA, 0xBB])
assert d.top.chip.engines[0].imem[4] == 0
assert d.status(2) == [d.top.chip.status()] * 2

# STATUS byte: first status byte is the STATUS sampled at the command commit
d = new_driver()
d.reset()
rec = trace(d)
d.status(3)
assert [b for b in d.status(1)][0] == 0xA0  # both TX FIFOs not full, nothing else

# chip registers, ERR sticky and write-1-clear, bad command sets spi_err
d.raw([0x99, 0x00])
d.idle(10)
assert d.top.chip.err == 1 << 9
assert d.read(0x8004, 1) == [1 << 9]
d.write(0x8004, [1 << 9])
assert d.top.chip.err == 0
assert d.read(0x8004, 1) == [0]
assert d.read(0x8000, 1) == [0xA0]
assert d.read(0x800C, 1) == [0]
# regions with nothing behind them read 0 and ignore writes
d.write(0x9000, [0xFFFFFFFF])
assert d.read(0x9000, 1) == [0] and d.read(0xF004, 1) == [0] and d.top.chip.err == 0

# crossbar and lane registers through SPI
d.write(0x6000, [1])
assert d.top.chip.owner[0] == 1
assert d.read(0x6000, 1) == [1]
d.write(0x5000, [0x00030007])
assert d.top.chip.lanes[0].timer_reg == 0x00030007
assert d.read(0x5000, 1) == [0x00030007]
assert d.top.chip.err == 0

# TX port write: staged at the end of the strobe cycle, committed the next, level visible 2 cycles after the strobe
d = new_driver()
d.reset()
rec = trace(d)
d.write(0x7000, [0xA5A5A5A5])
d.idle(6)
w = [i for i, r in enumerate(rec) if r["we"]][0]
assert rec[w]["levels"] & 0xF == 0
assert rec[w + 1]["levels"] & 0xF == 0 and rec[w + 1]["staged_before"] == [1, 0]
assert rec[w + 2]["levels"] & 0xF == 1
assert rec[w + 1]["staged_commit"] == [1, 0]
assert d.read(0x800C, 1) == [1]
assert d.top.chip.status() == 0xA0

# TX FIFO full: the next host word is dropped at commit with tx_overflow, per depth
for depth in (2, 4):
  d = new_driver(16, depth)
  d.reset()
  rec = trace(d)
  for i in range(depth + 1):
    d.write(0x7010, [i + 1])
  d.idle(4)
  assert d.top.chip.txf[1].words == list(range(1, depth + 1))
  assert d.top.chip.err == 1 << 7
  assert any(r["staged_drop"][1] for r in rec)
  assert d.top.chip.status() & 0x80 == 0

# RX port: peek at the prefetch, pop at offset 0, both words of a burst; empty read underflows
d = new_driver()
d.reset()
d.top.chip.rxf[0].words = [0x11223344, 0x55667788]
assert d.read(0x7004, 2) == [0x11223344, 0x55667788]
assert d.top.chip.rxf[0].level() == 0 and d.top.chip.err == 0
assert d.read(0x7004, 1) == [0]
assert d.top.chip.err == 1 << 8
# TX port read gives 0, RX port write and reserved port offsets do nothing
d.write(0x8004, [0xFFFFFFFF])
d.top.chip.rxf[1].words = [0xDEADBEEF]
d.write(0x7014, [1])
assert d.read(0x7010, 1) == [0] and d.read(0x7014 + 4, 1) == [0] and d.read(0x7100, 1) == [0]
assert d.top.chip.rxf[1].words == [0xDEADBEEF] and d.top.chip.err == 0

# late-word race: peek saw empty, the word arrives before the pop, it stays and underflow is raised
d = new_driver()
d.reset()
fired = []


def late(dd, r):
  if r["re"] and not fired:
    fired.append(dd.n)
    dd.top.chip.rxf[0].words = [0x77]


d.hooks.append(late)
assert d.read(0x7004, 1) == [0]
assert d.top.chip.rxf[0].words == [0x77] and d.top.chip.err == 1 << 8

# UART TX at DIV 4 decoded from the pads of the first SPI-driven chip run
d = new_driver()
d.reset()
BIT, DIV = 8, 4
prog = [
  isa.encode("SET", isa.set_operand("pins", 1)),
  isa.encode("PULL", isa.pull()),
  isa.encode("SET", isa.set_operand("x", 7)),
  isa.encode("SET", isa.set_operand("pins", 0), delay=BIT - 1),
  isa.encode("OUT", isa.shift_operand(isa.OUT_DSTS["pins"], 1), delay=BIT - 2),
  isa.encode("JMP", isa.jmp("x--", 4)),
  isa.encode("SET", isa.set_operand("pins", 1), delay=BIT - 2),
  isa.encode("JMP", isa.jmp("always", 1)),
]
d.write(0x6000, [1])
d.write(0x4008, [DIV])
load(d, 0, prog)
d.write(0x7000, [0xA5])
rec = trace(d)
start(d, 0)
d.idle(11 * BIT * DIV + 40)
bits = [r["uo_out"] & 1 for r in rec]
cyc = BIT * DIV
t0 = bits.index(0, bits.index(1))
samp = [bits[t0 + cyc // 2 + k * cyc] for k in range(10)]
assert samp[0] == 0 and samp[9] == 1
assert sum(b << i for i, b in enumerate(samp[1:9])) == 0xA5

# open-drain pad with pull-up: oe low reads 1, oe high with value 0 pulls the line low
d = new_driver()
d.reset()
d.write(0x6000 + 4 * 9, [1 | (0 << 2)])      # pad 9 = uio[2] <- engine 0 logical pin 0
d.write(0x6040, [7])                          # engine 0 input 0 <- pad 7 = uio_in[2]
load(d, 0, [
  isa.encode("SET", isa.set_operand("pindirs", 1), delay=8),
  isa.encode("MOV", isa.mov("y", "none", "pins")),
  isa.encode("SET", isa.set_operand("pindirs", 0), delay=8),
  isa.encode("MOV", isa.mov("x", "none", "pins")),
  isa.encode("JMP", isa.jmp("always", 4)),
])
start(d, 0)
d.idle(40)
e0 = d.top.chip.engines[0]
assert e0.y & 1 == 0 and e0.x & 1 == 1

# reset mid-run: running engine, nonzero err, FIFO content; everything returns to the reset state
d = new_driver()
d.reset()
load(d, 0, [isa.encode("SET", isa.set_operand("pins", 1)), isa.encode("JMP", isa.jmp("always", 0))])
d.write(0x6000, [1])
d.write(0x7000, [1])
start(d, 0)
d.idle(5)
d.write(0x5000, [1])
d.idle(3)
assert d.top.chip.err != 0 and d.top.chip.engines[0].running
r = d.tick(rst=0)
assert r["uo_out"] == 0 and r["err"] == 0 and r["levels"] == 0 and not r["live"]
assert d.top.chip.engines[0].imem[0] == 0 and not d.top.chip.engines[0].running
d.reset(low=1, quiet=10)
assert d.read(0x4000, 1) == [0] and d.top.chip.err == 0 and d.top.chip.owner[0] == 0

# a second host write while a word is staged is dropped (chip R19), the staged word commits next to an engine push
d = new_driver()
d.reset()
d.idle(2)
chip = d.top.chip
chip.host_write(0x7000, 1)
chip.host_write(0x7000, 2)
assert chip.err == 1 << 7 and chip.txf[0].host_pending == [1]
chip.step()
assert chip.txf[0].words == [1] and chip.txf[0].host_pending == []

print("test_model: all tests passed")
