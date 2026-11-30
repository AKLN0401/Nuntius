#!/usr/bin/env python3
"""Oracle-correctness gate for model.py. Expected values are derived by hand from spec.md."""
from model import Model, M32
import programs as pg
from programs import ent, idx

DEF = dict(rst_n=1, cfg_we=0, cfg_off=0, cfg_wdata=0, tbl_we=0, tbl_idx=0, tbl_wdata=0,
           op_valid=0, op_code=0, op_arg=0, halt_dis=0, mov_we_lsr=0, mov_we_crc=0,
           mov_we_state=0, mov_wdata=0, lin=0, tx_empty=1, tx_head=0, rx_full=0)


class B:
  def __init__(self, states=16):
    self.m = Model(states)
    self.o = None

  def c(self, **kw):
    i = dict(DEF)
    i.update(kw)
    self.o = self.m.step(i)
    return self.o

  def cfg(self, off, v, **kw):
    return self.c(cfg_we=1, cfg_off=off, cfg_wdata=v, **kw)

  def tbl(self, j, e, **kw):
    return self.c(tbl_we=1, tbl_idx=j, tbl_wdata=e, **kw)

  def op(self, code, arg=0, **kw):
    return self.c(op_valid=1, op_code=code, op_arg=arg, **kw)

  def idle(self, n, **kw):
    for _ in range(n):
      self.c(**kw)

  def rd(self, off):
    return self.c(cfg_off=off)["cfg_rdata"]

  def load(self, prog, timer=None, sync=None, lsrcfg=None, crcw=None, poly=None):
    self.cfg(0x08, prog["lctcfg"])
    self.cfg(0x0C, prog["outmap"])
    for j, e in prog["table"].items():
      self.tbl(j, e)
    if timer is not None:
      self.cfg(0x00, timer)
    if sync is not None:
      self.cfg(0x04, sync)
    if lsrcfg is not None:
      self.cfg(0x18, lsrcfg)
    if crcw is not None:
      self.cfg(0x14, crcw)
    if poly is not None:
      self.cfg(0x10, poly)
    if prog["init_state"]:
      self.op(3, prog["init_state"])


def test_reset_state():
  b = B()
  o = b.c()
  assert o["flags"] == 0b0110
  assert o["lct_state"] == 0 and o["lsr"] == 0 and o["crc"] == 0
  assert o["drv_mask"] == 0 and o["drv_val"] == 0 and o["drv_oe"] == 0
  assert o["tx_owned"] == 0 and o["rx_owned"] == 0
  assert b.rd(0x00) == 1 and b.rd(0x04) == 0x10 and b.rd(0x08) == 0
  assert b.rd(0x0C) == 0 and b.rd(0x10) == 0 and b.rd(0x14) == 1 and b.rd(0x18) == 0
  assert b.rd(0x30) == 32 and b.rd(0x38) == 0 and b.rd(0x28) == 0b0110
  assert b.c(tbl_idx=77)["tbl_rdata"] == 0


def test_registers_and_errors():
  b = B()
  o = b.cfg(0x00, 0x00000000)
  assert o["lane_cfg_set"] == 1 and b.rd(0x00) == 0
  o = b.cfg(0x00, 0x00020003)  # S 2 < P 3 legal
  assert o["lane_cfg_set"] == 0
  o = b.cfg(0x00, 0x00030003)  # S 3 >= P 3
  assert o["lane_cfg_set"] == 1 and b.rd(0x00) == 0x00030003
  assert b.cfg(0x00, 0x00010000)["lane_cfg_set"] == 1  # P 0, S 1
  assert b.cfg(0x01, 0x00000005)["lane_cfg_set"] == 0 and b.rd(0x00) == 5  # offset bits ignored
  o = b.cfg(0x04, 0xFFFFFFFF)
  assert o["lane_cfg_set"] == 1 and b.rd(0x04) == 0xFFF
  assert b.cfg(0x04, 0x010)["lane_cfg_set"] == 0
  assert b.cfg(0x04, 0x003 | (1 << 4))["lane_cfg_set"] == 1  # mode 3
  assert b.cfg(0x04, 0x00C | (1 << 4))["lane_cfg_set"] == 1  # edge 3
  assert b.cfg(0x04, 0x001)["lane_cfg_set"] == 1  # SJW 0
  assert b.rd(0x04) == 0x001
  o = b.cfg(0x08, 0xFFFFFFFF)
  assert b.rd(0x08) == 0x00FF0F77 and o["cfg_err_set"] == 1 and o["lane_cfg_set"] == 0
  assert b.cfg(0x08, 0x00000000)["cfg_err_set"] == 1
  assert b.cfg(0x08, 0x00000033)["cfg_err_set"] == 1
  assert b.cfg(0x08, 0x00000010)["cfg_err_set"] == 0
  assert b.cfg(0x0C, 0xFFFFFFFF)["cfg_err_set"] == 0 and b.rd(0x0C) == 0xFFF
  b.cfg(0x10, 0xDEADBEEF)
  assert b.rd(0x10) == 0xDEADBEEF
  assert b.cfg(0x14, 0)["lane_cfg_set"] == 1 and b.rd(0x14) == 0
  assert b.cfg(0x14, 33)["lane_cfg_set"] == 1 and b.rd(0x14) == 33
  assert b.cfg(0x14, 32)["lane_cfg_set"] == 0
  assert b.cfg(0x14, 0xFFFFFFFF)["lane_cfg_set"] == 1 and b.rd(0x14) == 0x3F
  b.cfg(0x18, 0xFFFFFFFF)
  assert b.rd(0x18) == 0x7F
  # reserved and debug offsets are ignored without error
  for off in (0x1C, 0x20, 0x24, 0x28, 0x2C, 0x30, 0x34, 0x38, 0x3C, 0x40, 0xFC):
    o = b.cfg(off, 0xFFFFFFFF)
    assert o["lane_cfg_set"] == 0 and o["cfg_err_set"] == 0
  assert b.rd(0x20) == 0 and b.rd(0x30) == 32 and b.rd(0x34) == 0 and b.rd(0x1C) == 0
  assert b.rd(0x3C) == 0 and b.rd(0x44) == 0
  assert b.rd(0x00) == 5 and b.rd(0x18) == 0x7F
  # no error output without cfg_we
  assert b.c(cfg_off=0x14, cfg_wdata=0)["lane_cfg_set"] == 0


def test_table():
  b = B(16)
  b.tbl(127, 0x3FF)
  assert b.c(tbl_idx=127)["tbl_rdata"] == 0x3FF
  b.tbl(5, 0x1234)
  assert b.c(tbl_idx=5)["tbl_rdata"] == 0x234
  b8 = B(8)
  b8.tbl(63, 0x155)
  b8.tbl(64, 0x3FF)
  b8.tbl(127, 0x3FF)
  assert b8.c(tbl_idx=63)["tbl_rdata"] == 0x155
  assert b8.c(tbl_idx=64)["tbl_rdata"] == 0 and b8.c(tbl_idx=127)["tbl_rdata"] == 0


def simple_tx(b, p, e0):
  b.cfg(0x08, pg.lctcfg(0, 0, 0))
  b.cfg(0x0C, pg.OUTMAP_LINE)
  b.cfg(0x00, p)
  b.tbl(0, e0)


def run_to_tx_tick(b, p):
  while b.m.phase != p - 1:
    b.c()


def test_tx_tick_and_drive():
  b = B()
  simple_tx(b, 3, ent(1, 1, 0, 1, 1))
  b.op(1)
  o = b.c()  # phase 0
  assert o["drv_mask"] == 3 and o["drv_val"] == 0 and o["drv_oe"] == 3
  assert o["lct_state"] == 0
  o = b.c()  # phase 1
  assert o["lct_state"] == 0
  o = b.c()  # phase 2: tick
  assert o["lct_state"] == 0 and o["flags"] == 0b0110
  o = b.c()
  assert o["lct_state"] == 1 and o["drv_val"] == 1 and o["drv_oe"] == 3
  assert o["flags"] == 0b0011  # empty, event; counter 1 != K 0
  assert b.rd(0x24) == 1
  b.idle(2)
  assert b.m.phase == 1


def test_underrun():
  b = B()
  simple_tx(b, 1, ent(1, 1, 1, 0, 0))
  b.op(1)
  b.c()
  o = b.c()  # step happened in previous cycle
  assert o["flags"] == 0b1110 and o["lct_state"] == 1 and o["drv_val"] == 0
  assert b.m.count == 32 and b.m.lsr == 0
  b.op(9, 0, mov_we_state=1, mov_wdata=0)
  # op9 clears underrun but the same-cycle step (state 0 -> entry 0, underrun) sets it again
  assert b.m.underrun == 1
  b.tbl(0, ent(0, 0, 0, 0, 0))
  b.m.underrun = 1
  b.op(9)
  assert b.m.underrun == 0
  # adv=0 with empty LSR: no underrun
  b.m.state = 0
  b.tbl(0, ent(2, 3, 0, 0, 0))
  b.c()
  assert b.m.underrun == 0 and b.m.outsym == 3 and b.m.state == 2


def test_underrun_race():
  b = B()
  simple_tx(b, 1, ent(0, 1, 1, 0, 0))
  b.op(1)
  b.op(9)  # cycle with enable already applied: step underruns in this cycle and op9 races
  assert b.m.underrun == 1
  b.op(9, mov_we_state=1)
  assert b.m.underrun == 1


def test_counter_ops():
  b = B()
  simple_tx(b, 1, ent(0, 0, 0, 1, 0))
  b.op(1)
  b.idle(300)
  assert b.m.counter == 255
  assert b.m.hit() is False
  b.cfg(0x08, pg.lctcfg(0, 0, 255))
  assert b.c()["flags"] & 4
  b.idle(3)
  assert b.m.counter == 255 and b.c()["flags"] & 4
  b.tbl(0, ent(0, 0, 0, 3, 0))
  b.c()
  assert b.m.counter == 1
  b.tbl(0, ent(0, 0, 0, 2, 0))
  b.c()
  assert b.m.counter == 0
  b.tbl(0, ent(0, 0, 0, 1, 0))
  b.c()
  b.c()
  assert b.m.counter == 2
  b.tbl(0, ent(0, 0, 0, 0, 0))
  b.idle(3)
  assert b.m.counter == 3
  # clear counter and a same-cycle increment step: the op wins
  b.tbl(0, ent(0, 0, 0, 1, 0))
  b.op(4)
  assert b.m.counter == 0


def test_event_and_state_priority():
  b = B()
  simple_tx(b, 1, ent(1, 0, 0, 0, 1))
  b.op(1)
  b.c()
  assert b.m.event == 1 and b.m.state == 1
  b.tbl(0, ent(0, 0, 0, 0, 0))
  b.m.state = 0
  b.op(5)
  assert b.m.event == 0
  b.tbl(0, ent(1, 0, 0, 0, 1))
  b.op(5)  # race: step sets event, clear loses
  assert b.m.event == 1 and b.m.state == 1
  b.tbl(0, ent(5, 0, 0, 0, 0))
  b.m.state = 0
  b.op(3, 9)  # the op wins over the step's next_state
  assert b.m.state == 9
  b.m.state = 0
  b.c(op_valid=1, op_code=3, op_arg=9, mov_we_state=1, mov_wdata=0xE)
  assert b.m.state == 0xE  # MOV beats op 3 and the step
  b.m.state = 0
  b.c(mov_we_state=1, mov_wdata=0x1F)
  assert b.m.state == 0xF
  b.cfg(0x00, 100)
  b.m.state = 0xC
  b.m.phase = 0
  for code in range(10, 16):
    snap = (b.m.state, b.m.counter, b.m.event, b.m.crc, b.m.feed, b.m.mode, b.m.lsr)
    b.op(code)
    assert snap == (b.m.state, b.m.counter, b.m.event, b.m.crc, b.m.feed, b.m.mode, b.m.lsr)


def test_crc_priorities():
  b = B()
  # TX stream, feed on: every tick shifts one LSR bit and feeds it
  prog = pg.crc_stream_tx()
  b.load(prog, crcw=8, poly=0x07)
  b.op(6)
  b.c(mov_we_lsr=1, mov_wdata=0x1)
  b.op(1)
  b.c()  # step: sel0 = 1 fed. crc = 0 ^ ... fb = 1 ^ 0 -> poly 0x07
  assert b.m.crc == 0x07
  assert b.m.feed == 1
  # feed op in same cycle uses the old flag
  b.op(7)
  b.m.lsr = 1
  b.m.crc = 0
  b.m.count = 0
  b.op(8)  # clear CRC wins over feed
  assert b.m.crc == 0
  b.m.lsr = 1
  b.m.count = 0
  b.m.feed = 1
  b.c(mov_we_crc=1, mov_wdata=0x1FF)  # MOV wins, masked to W=8
  assert b.m.crc == 0xFF
  b.m.feed = 0
  b.m.lsr = 1
  b.m.count = 0
  b.op(6)  # step in the same cycle uses the old (off) flag
  assert b.m.crc == 0xFF and b.m.feed == 1
  b.m.lsr = 1
  b.m.count = 0
  b.op(7)  # feed still on for this step
  assert b.m.feed == 0 and b.m.crc != 0xFF


def test_crcw_reduce_visible():
  b = B()
  b.cfg(0x10, 0x07)
  b.cfg(0x14, 32)
  b.c(mov_we_crc=1, mov_wdata=M32)
  assert b.m.crc == M32
  b.cfg(0x14, 4)
  assert b.rd(0x34) == M32
  b.c(mov_we_crc=1, mov_wdata=M32)
  assert b.m.crc == 0xF
  b.cfg(0x14, 40)
  assert b.m.W() == 32
  b.cfg(0x14, 0)
  assert b.m.W() == 1


def test_tx_attach_and_mov():
  b = B()
  b.cfg(0x18, 0x40)
  b.op(1)  # TX enable, attach, T 32, count 32, FIFO non-empty
  o = b.c(tx_empty=0, tx_head=0xCAFE0001)
  assert o["tx_pop"] == 1 and o["tx_owned"] == 1
  o = b.c(tx_empty=1)
  assert o["lsr"] == 0xCAFE0001 and o["flags"] & 2 == 0 and o["tx_pop"] == 0
  b.m.count = 32
  o = b.c(tx_empty=0, tx_head=0x11, mov_we_lsr=1, mov_wdata=0x22)
  assert o["tx_pop"] == 1
  assert b.m.lsr == 0x22 and b.m.count == 0
  # empty FIFO: retried, no pop
  b.m.count = 32
  for _ in range(3):
    assert b.c(tx_empty=1)["tx_pop"] == 0
  assert b.c(tx_empty=0, tx_head=0x77)["tx_pop"] == 1 and b.m.lsr == 0x77
  # T below 32: stale bits stay until the next load
  b.cfg(0x18, 0x40 | 8)
  b.m.lsr = 0xABCD1234
  b.m.count = 8
  assert b.c(tx_empty=1)["tx_pop"] == 0
  assert b.m.lsr == 0xABCD1234
  # attach off: no pop even though empty
  b.cfg(0x18, 0)
  assert b.c(tx_empty=0)["tx_pop"] == 0


def rx_stream_setup(b, lsrcfg, timer=1):
  b.load(pg.crc_stream_rx(), timer=timer, lsrcfg=lsrcfg)


def test_rx_attach():
  b = B()
  rx_stream_setup(b, 0x40 | 8)
  b.op(2)
  bits = [1, 0, 1, 1, 0, 0, 1, 0]
  last = None
  for k, bit in enumerate(bits):
    o = b.c(lin=bit)
    last = o
  expect = 0
  for k, bit in enumerate(bits):
    expect |= bit << (24 + k)
  assert last["rx_push"] == 1 and last["rx_data"] == expect and last["rx_overflow"] == 0
  assert b.m.lsr == 0 and b.m.count == 0
  # overflow: dropped, LSR and count cleared
  for k, bit in enumerate(bits):
    o = b.c(lin=bit, rx_full=1)
  assert o["rx_overflow"] == 1 and o["rx_push"] == 0 and o["rx_data"] == 0
  assert b.m.lsr == 0 and b.m.count == 0
  # MOV LSR in the push cycle: push still happens, LSR takes the MOV value
  for k, bit in enumerate(bits[:-1]):
    b.c(lin=bit)
  o = b.c(lin=1, mov_we_lsr=1, mov_wdata=0x5)
  assert o["rx_push"] == 1 and b.m.lsr == 5 and b.m.count == 0
  # enable RX in a push cycle: push happens, count clear after it
  b.m.lsr = 0
  b.m.count = 0
  for k, bit in enumerate(bits[:-1]):
    b.c(lin=bit)
  o = b.c(lin=1, op_valid=1, op_code=2)
  assert o["rx_push"] == 1 and b.m.count == 0 and b.m.lsr == 0


def test_rx_stale_lsr():
  b = B()
  rx_stream_setup(b, 0x40 | 8)
  b.c(mov_we_lsr=1, mov_wdata=0xFFFF)
  b.op(2)
  assert b.m.lsr == 0xFFFF and b.m.count == 0
  for _ in range(7):
    o = b.c(lin=0)
  o = b.c(lin=0)
  assert o["rx_push"] == 1 and o["rx_data"] == 0xFF


def test_rx_count_saturation_no_attach():
  b = B()
  rx_stream_setup(b, 0)
  b.op(2)
  b.idle(40, lin=1)
  assert b.m.count == 32 and b.m.lsr == M32
  assert b.rd(0x30) == 32


def test_halt_dis():
  b = B()
  b.op(1)
  b.c()
  assert b.m.mode == 1
  b.c(halt_dis=1)
  assert b.m.mode == 0
  b.op(2, halt_dis=1)
  assert b.m.mode == 0 and b.m.count == 32 and b.m.first == 0
  o = b.c()
  assert o["drv_mask"] == 0
  b.op(0)
  assert b.m.mode == 0
  # halt does not affect other ops
  b.c(halt_dis=1, op_valid=1, op_code=6)
  assert b.m.feed == 1
  b.c(halt_dis=1, mov_we_lsr=1, mov_wdata=7)
  assert b.m.lsr == 7
  # disable cycle still steps (attach, phase) from the start-of-cycle mode
  b2 = B()
  b2.cfg(0x18, 0x40)
  b2.op(1)
  o = b2.c(tx_empty=0, tx_head=0x99, op_valid=1, op_code=0)
  assert o["tx_pop"] == 1 and b2.m.mode == 0 and b2.m.lsr == 0x99
  o = b2.c(tx_empty=0)
  assert o["tx_pop"] == 0 and o["tx_owned"] == 0


def test_enable_semantics():
  b = B()
  b.cfg(0x00, 8)
  b.op(1)
  b.idle(5)
  assert b.m.phase == 5
  b.op(1, lin=0)
  assert b.m.phase == 0 and b.m.mode == 1
  b.m.done = 1
  b.m.count = 7
  b.m.lsr = 0x1234
  b.op(1, lin=1)
  assert b.m.count == 7 and b.m.lsr == 0x1234 and b.m.done == 0 and b.m.prev == 1
  b.op(2, lin=1)
  assert b.m.mode == 2 and b.m.count == 0 and b.m.lsr == 0x1234 and b.m.first == 1
  # step in the re-enable cycle still happens (TX, phase P-1)
  b3 = B()
  simple_tx(b3, 4, ent(1, 1, 0, 0, 0))
  b3.op(1)
  b3.idle(3)
  assert b3.m.phase == 3
  b3.op(1)
  assert b3.m.state == 1 and b3.m.phase == 0
  # prev takes lin[A] with A from LCTCFG
  b4 = B()
  b4.cfg(0x08, 0x20 | 0x03)  # A = 3, B = 2
  b4.op(2, lin=0x08)
  assert b4.m.prev == 1
  b4.c(lin=0x00)
  assert b4.m.prev == 0


def test_drive_pins():
  b = B()
  b.cfg(0x00, 100)
  b.cfg(0x08, 0x00000031)  # A=1, B=3
  b.cfg(0x0C, 0b110_101_011_010)  # sym0 010 (B=1), sym1 011 (A=1,B=1,oe0), sym2 101, sym3 110
  b.op(1)
  o = b.c()
  assert o["drv_mask"] == 0b1010 and o["drv_val"] == 0b1000 and o["drv_oe"] == 0
  b.m.outsym = 2
  o = b.c()
  assert o["drv_val"] == 0b0010 and o["drv_oe"] == 0b1010
  b.m.outsym = 3
  o = b.c()
  assert o["drv_val"] == 0b1000 and o["drv_oe"] == 0b1010
  b.m.outsym = 1
  o = b.c()
  assert o["drv_val"] == 0b1010 and o["drv_oe"] == 0
  # A == B: B's value drives the pin
  b.cfg(0x08, 0x00000022)
  b.m.outsym = 3  # A value 0, B value 1, oe 1
  o = b.c()
  assert o["drv_mask"] == 4 and o["drv_val"] == 4 and o["drv_oe"] == 4
  b.m.outsym = 2  # A 1, B 0
  o = b.c()
  assert o["drv_val"] == 0 and o["drv_oe"] == 4
  # outputs vanish in RX, retained outsym
  b.op(2)
  o = b.c()
  assert o["drv_mask"] == 0 and o["drv_val"] == 0 and o["drv_oe"] == 0 and b.m.outsym == 2


def test_timer_decode_and_phase():
  b = B()
  b.cfg(0x00, 0x00000000)  # P 0 decodes as 1
  b.op(1)
  b.idle(4)
  assert b.m.phase == 0 and b.m.P() == 1
  b.cfg(0x00, 0x00020005)
  assert b.m.S() == 2
  b.cfg(0x00, 0x00050005)
  assert b.m.S() == 0
  # phase at or above P becomes 0
  b.cfg(0x00, 3)
  b.m.phase = 7
  b.c()
  assert b.m.phase == 0
  b.m.phase = 2
  b.c()
  assert b.m.phase == 0
  b.m.phase = 1
  b.c()
  assert b.m.phase == 2
  # P = 1 TX ticks every cycle; S >= P strobes at phase 0 in RX
  b2 = B()
  simple_tx(b2, 1, ent(0, 0, 0, 1, 0))
  b2.op(1)
  b2.idle(5)
  assert b2.m.counter == 5
  b3 = B()
  b3.cfg(0x08, pg.lctcfg(0, 0, 0))
  b3.tbl(0, ent(0, 0, 0, 1, 0))
  b3.cfg(0x00, 0x00090004)  # S 9 >= P 4 -> 0
  b3.op(2)
  b3.idle(8)
  assert b3.m.counter == 2


def edge_cycle(b, level):
  b.c(lin=level)


def rx_resync_setup(p, smode, edge, sjw, s=0):
  b = B()
  b.cfg(0x08, pg.lctcfg(0, 0, 0))
  b.cfg(0x00, (s << 16) | p)
  b.cfg(0x04, smode | (edge << 2) | (sjw << 4))
  b.op(2, lin=0)
  b.m.first = 0
  return b


def test_resync_bounded_and_hard():
  # below half: 4 - min(4, 3) + 1 = 2
  b = rx_resync_setup(20, 2, 2, 3)
  b.m.phase = 4
  b.c(lin=1)
  assert b.m.phase == 2 and b.m.done == 1 and b.m.first == 0
  # SJW not limiting: 2 - min(2, 3) + 1 = 1
  b = rx_resync_setup(20, 2, 2, 3)
  b.m.phase = 2
  b.c(lin=1)
  assert b.m.phase == 1
  # above half: 15 + min(5, 3) + 1 = 19
  b = rx_resync_setup(20, 2, 2, 3)
  b.m.phase = 15
  b.c(lin=1)
  assert b.m.phase == 19
  # 18 + min(2, 3) + 1 = 21 mod 20 = 1 (skips P-1)
  b = rx_resync_setup(20, 2, 2, 3)
  b.m.phase = 18
  b.c(lin=1)
  assert b.m.phase == 1 and b.m.done == 1
  # half boundary: phase 10 = P/2 is "above"
  b = rx_resync_setup(20, 2, 2, 3)
  b.m.phase = 10
  b.c(lin=1)
  assert b.m.phase == 14
  # hard: 1 mod P
  b = rx_resync_setup(20, 1, 2, 3)
  b.m.phase = 15
  b.c(lin=1)
  assert b.m.phase == 1
  # mode 3 behaves as 0: edge ignored after first
  b = rx_resync_setup(20, 3, 2, 3)
  b.m.phase = 15
  b.c(lin=1)
  assert b.m.phase == 16 and b.m.done == 0
  # mode 0 first edge: hard sync
  b = rx_resync_setup(20, 0, 2, 3)
  b.m.first = 1
  b.m.phase = 15
  b.c(lin=1)
  assert b.m.phase == 1 and b.m.first == 0 and b.m.done == 1
  # edge at phase 0 ignored, even with first flag
  b = rx_resync_setup(20, 1, 2, 3)
  b.m.first = 1
  b.m.phase = 0
  b.c(lin=1)
  assert b.m.phase == 1 and b.m.first == 1 and b.m.done == 0
  # at phase P-1: taken, done stays set
  b = rx_resync_setup(20, 1, 2, 3)
  b.m.done = 0
  b.m.phase = 19
  b.c(lin=1)
  assert b.m.phase == 1 and b.m.done == 1
  # done set blocks a second edge; phase P-1 without resync clears done
  b = rx_resync_setup(20, 1, 2, 3)
  b.m.done = 1
  b.m.phase = 5
  b.c(lin=1)
  assert b.m.phase == 6 and b.m.done == 1
  b.m.phase = 19
  b.c(lin=0)  # falling edge at P-1 with done set: not taken, flag clears
  assert b.m.phase == 0 and b.m.done == 0
  # phase >= P: lands at 1 mod P
  b = rx_resync_setup(5, 2, 2, 3)
  b.m.phase = 9
  b.c(lin=1)
  assert b.m.phase == 1
  # edge polarity
  b = rx_resync_setup(20, 1, 0, 3)  # rising only
  b.m.phase = 5
  b.c(lin=1)
  assert b.m.phase == 1
  b = rx_resync_setup(20, 1, 0, 3)
  b.m.prev = 1
  b.m.phase = 5
  b.c(lin=0)
  assert b.m.phase == 6
  b = rx_resync_setup(20, 1, 1, 3)  # falling only
  b.m.prev = 1
  b.m.phase = 5
  b.c(lin=0)
  assert b.m.phase == 1
  b = rx_resync_setup(20, 1, 1, 3)
  b.m.phase = 5
  b.c(lin=1)
  assert b.m.phase == 6
  b = rx_resync_setup(20, 1, 3, 3)  # edge 3 decodes as rising
  b.m.prev = 1
  b.m.phase = 5
  b.c(lin=0)
  assert b.m.phase == 6
  # P = 1 and P = 2
  b = rx_resync_setup(1, 1, 2, 3)
  b.c(lin=1)
  assert b.m.phase == 0 and b.m.done == 0
  b = rx_resync_setup(2, 2, 2, 3)
  b.m.phase = 1
  b.c(lin=1)
  assert b.m.phase == 1 % 2 and b.m.done == 1
  # SJW 0 decodes as 1 (below half: 4 - 1 + 1)
  b = rx_resync_setup(20, 2, 2, 0)
  b.m.phase = 4
  b.c(lin=1)
  assert b.m.phase == 4


def test_resync_sequence():
  # first edge at phase 1 -> phase stays 1, then free running; strobe uses the registered phase
  b = B()
  b.cfg(0x08, pg.lctcfg(0, 0, 0))
  b.cfg(0x00, (5 << 16) | 10)
  b.cfg(0x04, 1 | (2 << 2) | (1 << 4))
  b.tbl(0, ent(0, 0, 0, 1, 0))
  b.tbl(1, ent(0, 0, 0, 1, 0))
  b.op(2, lin=0)
  phases = []
  for k in range(30):
    o = b.c(lin=1 if k >= 1 else 0, cfg_off=0x38)
    phases.append(o["cfg_rdata"])
  assert phases[:4] == [0, 1, 1, 2], phases[:4]
  # strobes at phase 5: after the resync, phase 1 at cycle 2, phase 5 at cycle 6, then 16, 26
  assert [k for k, p in enumerate(phases) if p == 5] == [6, 16, 26]
  assert b.m.counter == 3


def test_timer_reduce_with_edge():
  b = rx_resync_setup(20, 1, 2, 1)
  b.cfg(0x00, 4)
  b.m.phase = 9
  b.c(lin=1)  # resync with phase >= P -> 1 mod P
  assert b.m.phase == 1
  b = rx_resync_setup(20, 1, 2, 1)
  b.cfg(0x00, 4)
  b.m.phase = 9
  b.c()
  assert b.m.phase == 0


def test_crc_kat():
  for case in pg.KAT:
    assert pg.kat_reference(case) == case[7], case[0]
    name, w, poly, init, refin, refout, xorout, check = case
    bits = pg.kat_bits(case)
    mask = (1 << w) - 1
    # RX path, P = 1
    b = B()
    b.load(pg.crc_stream_rx(), crcw=w, poly=poly)
    b.c(mov_we_crc=1, mov_wdata=init & mask)
    b.op(6)
    b.op(2)
    for k, bit in enumerate(bits):
      b.c(lin=bit, op_valid=int(k == len(bits) - 1), op_code=0)
    raw = b.c()["crc"]
    assert pg.kat_final(case, raw) == check, (name, hex(raw))
    assert b.m.mode == 0
    # TX path, LSR reloaded with MOV every 32 steps
    b = B()
    b.load(pg.crc_stream_tx(), crcw=w, poly=poly)
    b.c(mov_we_crc=1, mov_wdata=init & mask)
    b.op(6)
    words = []
    for k in range(0, len(bits), 32):
      words.append(sum(bit << n for n, bit in enumerate(bits[k:k + 32])))
    b.op(1, mov_we_lsr=1, mov_wdata=words[0])
    wlist = list(words[1:])
    for k in range(len(bits)):
      kw = {}
      if (k + 1) % 32 == 0 and wlist:
        kw = dict(mov_we_lsr=1, mov_wdata=wlist.pop(0))
      if k == len(bits) - 1:
        kw.update(op_valid=1, op_code=0)
      o = b.c(**kw)
      if k >= 1:
        assert o["drv_val"] & 1 == bits[k - 1], (name, k)
    raw = b.c()["crc"]
    assert pg.kat_final(case, raw) == check, (name, hex(raw))
  # W = 1 and CRCW 33..63 decode as 32
  b = B()
  b.load(pg.crc_stream_rx(), crcw=1, poly=1)
  b.op(6)
  b.op(2)
  b.c(lin=1)
  assert b.m.crc == 1 and b.m.W() == 1
  b.c(lin=0)
  assert b.m.crc == 1  # fb = 0 ^ 1 -> (1<<1)&1 = 0 ^ poly 1
  b.cfg(0x14, 63)
  assert b.m.W() == 32


def uart_loopback(states):
  # TX lane: UART frames from FIFO words, 16 cycles per bit
  p = 16
  tx = B(states)
  tx.load(pg.uart_tx(), timer=p, lsrcfg=0x40 | 8)
  words = [0x000000A5, 0x0000003C, 0x000000FF, 0x00000000, 0x00000081]
  queue = list(words)
  tx.op(1)
  line = []
  for k in range(40):
    line.append(tx.c(tx_empty=1)["drv_val"] & 1)
  guard = 0
  empty_after = 0
  while empty_after < 250:
    kw = dict(tx_empty=int(not queue), tx_head=queue[0] if queue else 0)
    o = tx.c(**kw)
    if o["tx_pop"]:
      queue.pop(0)
    line.append(o["drv_val"] & 1)
    if not queue:
      empty_after += 1
    assert o["drv_mask"] == 3
    guard += 1
    assert guard < 5000
  assert line[39] == 1
  line = line[24:]
  # RX lane receives the recorded waveform
  rx = B(states)
  rx.load(pg.uart_rx(), timer=(8 << 16) | p, sync=1 | (1 << 2) | (1 << 4), lsrcfg=0x40 | 8)
  got = []
  e = line.index(0)
  for k in range(e - 2):
    rx.c(lin=1)
  rx.op(2, lin=1)
  events = 0
  for lvl in line[e - 1:]:
    o = rx.c(lin=lvl)
    if o["rx_push"]:
      got.append(o["rx_data"] >> 24)
    events |= o["flags"] & 1
  return words, got, events


def test_uart_loopback():
  for states in (16, 8):
    words, got, events = uart_loopback(states)
    assert got[:len(words)] == [w & 0xFF for w in words], (states, [hex(g) for g in got])
    assert events == 0


def test_uart_framing_error():
  p = 16
  rx = B()
  rx.load(pg.uart_rx(), timer=(8 << 16) | p, sync=1 | (1 << 2) | (1 << 4), lsrcfg=0x40 | 8)
  rx.op(2, lin=1)
  bits = [1] * 20 + [0] + [1, 0, 1, 0, 1, 0, 1, 0] + [0] + [1] * 40
  ev = 0
  for bit in bits:
    for _ in range(p):
      ev |= rx.c(lin=bit)["flags"] & 1
  assert ev == 1


def nrzi_loopback(states, limit):
  p = 8
  tx = B(states)
  tx.load(pg.nrzi_tx(limit), timer=p, lsrcfg=0x40)
  words = [0xFFFFFFFE, 0x7F7F7F7E, 0x12345678, 0xAAAAAAAA]
  # first bit of the first word must be 0 so the receiver sees an edge
  assert words[0] & 1 == 0
  queue = list(words)
  tx.op(1)
  line = []
  for k in range(24):
    line.append(tx.c(tx_empty=1)["drv_val"] & 1)
  assert line[-1] == 1
  tail = 0
  while tail < 40 * p:
    o = tx.c(tx_empty=int(not queue), tx_head=queue[0] if queue else 0)
    if o["tx_pop"]:
      queue.pop(0)
    line.append(o["drv_val"] & 1)
    if not queue:
      tail += 1
  e = next(k for k in range(24, len(line)) if line[k] == 0)
  rx = B(states)
  rx.load(pg.nrzi_rx(limit), timer=(4 << 16) | p, sync=1 | (2 << 2) | (1 << 4), lsrcfg=0x40)
  # enable two cycles before the first edge cycle so the edge lands at phase 1
  for k in range(e - 2):
    rx.c(lin=1)
  rx.op(2, lin=1)
  got = []
  for lvl in line[e - 1:]:
    o = rx.c(lin=lvl)
    if o["rx_push"]:
      got.append(o["rx_data"])
  return words, got


def test_nrzi_loopback():
  for states, limit in ((16, 6), (8, 3)):
    words, got = nrzi_loopback(states, limit)
    assert got[:len(words)] == words, (states, [hex(g) for g in got])


def test_manchester_tx():
  b = B()
  p = 4
  b.load(pg.manchester_tx(), timer=p, lsrcfg=0x40)
  word = 0xA5A5A5A5
  b.op(1)
  line = []
  for k in range(12):
    line.append(b.c(tx_empty=1)["drv_val"] & 1)
  popped = 0
  for k in range(32 * 2 * p + 40):
    o = b.c(tx_empty=int(popped), tx_head=word)
    popped |= o["tx_pop"]
    line.append(o["drv_val"] & 1)
  e = next(k for k in range(12, len(line)) if line[k] == 0)
  halves = [line[e + p * k] for k in range(64)]
  expect = []
  for n in range(32):
    bit = (word >> n) & 1
    expect += [1 - bit, bit]
  assert halves == expect


def test_lct_states_8():
  b = B(8)
  b.cfg(0x08, pg.lctcfg(0, 0, 0))
  b.cfg(0x00, 100)
  b.tbl(0, ent(0xF, 0, 0, 0, 0))
  b.op(1)
  b.m.phase = 99
  b.c()
  assert b.m.state == 7
  b.op(3, 0xF)
  assert b.m.state == 7
  b.c(mov_we_state=1, mov_wdata=0xA)
  assert b.m.state == 2
  b.tbl(56, ent(0x9, 0, 0, 0, 1))
  b.m.state = 7
  b.m.phase = 99
  b.c()
  assert b.m.state == 1 and b.m.event == 1
  assert b.c(tbl_idx=100)["tbl_rdata"] == 0


def test_reset_midrun():
  b = B()
  prog = pg.uart_tx()
  b.load(prog, timer=3, lsrcfg=0x40)
  b.op(1)
  b.idle(10, tx_empty=0, tx_head=0x1234)
  b.c(mov_we_crc=1, mov_wdata=0xFFFF)
  assert b.m.state != 0 or b.m.lsr != 0 or b.m.crc != 0
  o = b.c(rst_n=0, cfg_off=0x00, tbl_idx=1, op_valid=0)
  assert o["flags"] == 0b0110 and o["lsr"] == 0 and o["crc"] == 0 and o["lct_state"] == 0
  assert o["drv_mask"] == 0 and o["cfg_rdata"] == 1 and o["tx_pop"] == 0
  assert b.m.tbl[prog["table"] and next(iter(prog["table"]))] == 0
  assert b.rd(0x18) == 0 and b.rd(0x30) == 32 and b.rd(0x38) == 0
  # RX reset
  b = B()
  rx_stream_setup(b, 0)
  b.op(2)
  b.idle(5, lin=1)
  b.c(mov_we_crc=1, mov_wdata=5)
  o = b.c(rst_n=0)
  assert o["flags"] == 0b0110 and o["lsr"] == 0 and o["crc"] == 0
  assert b.m.mode == 0 and b.m.first == 0 and b.m.feed == 0


def test_cfg_tbl_same_cycle():
  b = B()
  simple_tx(b, 1, ent(1, 0, 0, 0, 0))
  b.op(1)
  # tbl write to the entry used by a same-cycle step: step sees the old entry
  b.c(tbl_we=1, tbl_idx=0, tbl_wdata=ent(2, 0, 0, 0, 0), cfg_we=1, cfg_off=0x00, cfg_wdata=7)
  assert b.m.state == 1 and b.m.tbl[0] == ent(2, 0, 0, 0, 0) and b.m.timer == 7
  b.m.state = 0
  b.m.phase = 6
  o = b.c()
  assert b.m.state == 2


def test_lsr_dir_and_lsrcfg():
  b = B()
  prog = pg.crc_stream_tx()
  b.load(prog)
  b.cfg(0x18, 0x20)  # dir 1: shift left, MSB first
  b.op(1, mov_we_lsr=1, mov_wdata=0x80000001)
  o = b.c()  # sel0 = bit 31 = 1
  assert b.m.lsr == 0x00000002 and b.m.outsym == 1 and b.m.count == 1
  b.c()
  assert b.m.lsr == 0x00000004 and b.m.outsym == 0
  # RX dir 1: shift left, bit enters at 0
  b = B()
  rx_stream_setup(b, 0x20)
  b.op(2)
  b.c(lin=1)
  b.c(lin=1)
  b.c(lin=0)
  assert b.m.lsr == 0b110 and b.m.count == 3
  # TX LSR empty depends on T: count < T keeps the LSR non-empty
  b = B()
  b.load(prog, lsrcfg=8)
  b.op(1, mov_we_lsr=1, mov_wdata=0xFF)
  assert b.m.count == 0
  for _ in range(8):
    b.c()
  assert b.m.count == 8 and b.m.lsr == 0xFF >> 8 and b.c()["flags"] & 2


def test_tx_sel_sources():
  # sel1 = pin B, sel2 = LSR empty at the step
  b = B()
  b.cfg(0x08, pg.lctcfg(1, 3, 0, a=0, b=2))
  b.tbl(idx(0, 1, 1, 0), ent(3, 0, 0, 0, 0))
  b.tbl(idx(0, 0, 1, 0), ent(4, 0, 0, 0, 0))
  b.op(1)
  b.c(lin=0b100)  # pin B = lin[2] = 1; empty (count 32 >= 32) -> sel2 = 1
  assert b.m.state == 3
  b.m.state = 0
  b.m.count = 0  # LSR non-empty: sel2 = 0
  b.c(lin=0b100)
  assert b.m.state == 4
  # counter hit as a source
  b = B()
  b.cfg(0x08, pg.lctcfg(2, 0, 0))
  b.tbl(idx(0, 0, 1, 0), ent(6, 0, 0, 0, 0))
  b.op(1)
  b.c()
  assert b.m.state == 6


def test_table_read_while_enabled():
  for states in (16, 8):
    b = B(states)
    b.tbl(5, 0x2A5)
    assert b.op(1, tbl_idx=5)["tbl_rdata"] == 0x2A5
    assert b.c(tbl_idx=5)["tbl_rdata"] == 0
    assert b.op(0, tbl_idx=5)["tbl_rdata"] == 0
    assert b.c(tbl_idx=5)["tbl_rdata"] == 0x2A5
    b.op(2)
    assert b.c(tbl_idx=5)["tbl_rdata"] == 0
    b.c(halt_dis=1)
    assert b.c(tbl_idx=5)["tbl_rdata"] == 0x2A5

def run_all():
  tests = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
  for t in tests:
    t()
    print("ok", t.__name__)
  print("ALL", len(tests), "TESTS PASSED")


if __name__ == "__main__":
  run_all()
