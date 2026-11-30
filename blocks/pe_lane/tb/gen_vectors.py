#!/usr/bin/env python3
"""Builds tb/vectors.txt for tb_pe_lane.sv: directed cases, then seeded random stimulus, per LctStates.

Line format (hex, one cycle per line), see vecio.py:
  cfg16 mark | rst_n cfg_we cfg_off cfg_wdata tbl_we tbl_idx tbl_wdata op_valid op_code op_arg halt_dis
  mov_we_lsr mov_we_crc mov_we_state mov_wdata lin tx_empty tx_head rx_full |
  cfg_rdata lane_cfg_set cfg_err_set tbl_rdata flags lct_state lsr crc tx_owned rx_owned drv_mask drv_val
  drv_oe tx_pop rx_push rx_data rx_overflow
The L16 section comes first, then L8; each starts with a reset cycle. SEED env var replays a run.
Every coverage bin of cov.py must be hit in both sections, else the exit status is nonzero.
"""
import os
import random
import sys

import cov
import programs as pg
import vecio
from model import Model
from programs import ent, idx

SEED = int(os.environ.get("SEED", "20261122"))
RANDOM_CYCLES = 30000

DEF = dict(rst_n=1, cfg_we=0, cfg_off=0, cfg_wdata=0, tbl_we=0, tbl_idx=0, tbl_wdata=0,
           op_valid=0, op_code=0, op_arg=0, halt_dis=0, mov_we_lsr=0, mov_we_crc=0,
           mov_we_state=0, mov_wdata=0, lin=0, tx_empty=1, tx_head=0, rx_full=0)
JUNK = ["cfg_off", "cfg_wdata", "tbl_idx", "tbl_wdata", "op_code", "op_arg", "mov_wdata", "tx_head"]
JUNK_BITS = dict(cfg_off=8, cfg_wdata=32, tbl_idx=7, tbl_wdata=10, op_code=4, op_arg=4,
                 mov_wdata=32, tx_head=32)
CFG_OFFS = [0x00, 0x04, 0x08, 0x0C, 0x10, 0x14, 0x18]
KAT_W = [5, 15, 16, 32]


class Gen:
  def __init__(self, states, rng):
    self.states = states
    self.rng = rng
    self.m = Model(states)
    self.t = cov.Tracker(states)
    self.rows = []
    self.lin = 0

  def c(self, mark=0, **kw):
    i = dict(DEF)
    for n in JUNK:
      i[n] = self.rng.getrandbits(JUNK_BITS[n])
    i["lin"] = self.lin
    i.update(kw)
    if not i["rst_n"]:
      for n in ("cfg_we", "tbl_we", "op_valid", "halt_dis", "mov_we_lsr", "mov_we_crc",
                "mov_we_state"):
        i[n] = 0
    self.lin = i["lin"]
    snap = (self.m.phase, self.m.mode, self.m.prev, self.m.done, self.m.first)
    o = self.m.step(i)
    self.t.process(i, o, mark)
    if i["rst_n"]:
      shadow = (self.t.phase, self.t.mode, self.t.prev, self.t.done, self.t.first)
      assert shadow == snap, ("shadow timer mismatch", len(self.rows), shadow, snap)
    self.rows.append(vecio.fmt(1 if self.states == 16 else 0, mark, i, o))
    return o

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

  def reset(self, hold=1, **kw):
    for _ in range(hold):
      self.c(rst_n=0, **kw)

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

  def run_until(self, cond, limit=200, **kw):
    n = 0
    while not cond():
      self.c(**kw)
      n += 1
      assert n < limit, "run_until limit"


def prog_for(g, name):
  """Protocol programs sized to the LctStates configuration."""
  limit = 6 if g.states == 16 else 3
  return dict(uart_tx=pg.uart_tx, uart_rx=pg.uart_rx, man_tx=pg.manchester_tx,
              man_rx=pg.manchester_rx, crc_rx=pg.crc_stream_rx, crc_tx=pg.crc_stream_tx,
              nrzi_tx=lambda: pg.nrzi_tx(limit), nrzi_rx=lambda: pg.nrzi_rx(limit))[name]()


# ---------------------------------------------------------------- directed cases

def d_registers(g):
  for off in range(0, 0x100, 4):
    g.c(cfg_off=off)
  for lo in (1, 2, 3):
    g.c(cfg_off=0x08 + lo)
  for v in (0x00020003, 0x00000000, 0x00010000, 0x00030003, 0xFFFFFFFF, 0x00000001, 0x00FF0100,
            0x00000005):
    g.cfg(0x00, v)
    g.rd(0x00)
  for v in (0x010, 0x011, 0x012, 0x013, 0x01C, 0x000, 0x003, 0xFFF, 0x0F1, 0x014, 0xFFFFFFFF):
    g.cfg(0x04, v)
    g.rd(0x04)
  for v in (0, 1, 5, 15, 32, 33, 40, 63, 0x7F, 0x40, 0x20):
    g.cfg(0x14, v)
    g.rd(0x14)
  for v in (0x00000000, 0x00010023, 0x00FF0F77, 0x00000011, 0xFFFFFFFF, 0x00AB0A72, 0x00000070):
    g.cfg(0x08, v)
    g.rd(0x08)
  for off, vals in ((0x0C, (0xFFFFFFFF, 0x0A5, 0)), (0x10, (0xFFFFFFFF, 0x04C11DB7, 0)),
                    (0x18, (0xFFFFFFFF, 0x7F, 0x45, 0x20, 0))):
    for v in vals:
      g.cfg(off, v)
      g.rd(off)
  for off in (0x1C, 0x20, 0x24, 0x28, 0x2C, 0x30, 0x34, 0x38, 0x3C, 0x40, 0x44, 0x80, 0xFC):
    g.cfg(off, 0xFFFFFFFF)
    g.rd(off)
  for lo in (1, 2, 3):
    g.cfg(0x14 + lo, 0x00000007)
    g.rd(0x14)
  g.cfg(0x01, 0x00050007)
  for off in range(0, 0x100, 4):
    g.c(cfg_off=off)


def d_table(g):
  for j in range(128):
    g.tbl(j, (j * 37 + 11) & 0x3FF)
  for j in range(128):
    g.c(tbl_idx=j)
  for j in (63, 64, 100, 127):
    g.tbl(j, 0x3FF)
    g.c(tbl_idx=j)
  g.tbl(5, 0x2AA, cfg_we=1, cfg_off=0x0C, cfg_wdata=0x123)
  g.c(tbl_idx=5, cfg_off=0x0C)
  g.cfg(0x08, 0x00000012, tbl_we=1, tbl_idx=70, tbl_wdata=0x155)
  g.c(tbl_idx=70, cfg_off=0x08)
  g.reset(2, tbl_idx=70)
  for j in (5, 63, 64, 100, 127):
    g.c(tbl_idx=j)


def d_modes(g):
  g.load(prog_for(g, "crc_rx"), timer=3)
  g.op(1)
  g.idle(5)
  g.op(1)
  g.idle(4)
  g.op(2, lin=1)
  g.idle(4, lin=0)
  g.op(2, lin=1)
  g.idle(4)
  g.op(1)
  g.idle(3)
  g.op(0)
  g.idle(3)
  g.op(2)
  g.idle(3)
  g.op(0)
  g.idle(2)
  g.op(1, halt_dis=1)
  g.op(2, halt_dis=1)
  g.idle(2)
  g.op(1)
  g.idle(4)
  g.c(halt_dis=1)
  g.idle(2)
  g.op(2)
  g.idle(4)
  g.c(halt_dis=1)
  g.op(2)
  g.idle(4)
  g.op(1)
  g.run_until(lambda: g.m.phase == 2)
  g.op(1)
  g.idle(6)
  g.op(2)
  g.run_until(lambda: g.m.phase == 2)
  g.op(2)
  g.idle(6)
  g.op(0)
  for code in range(16):
    g.op(code, 5, halt_dis=1)
  for code in range(16):
    g.c(op_valid=0, op_code=code, op_arg=9)
  for code in range(16):
    g.op(code, code)
    g.idle(2)


def d_counter(g):
  # state 0 increments the counter every tick; K = 255 gives a hit at the saturated value
  g.cfg(0x08, pg.lctcfg(0, 0, 255))
  for j in range(8):
    g.tbl(j, ent(0, 0, 0, 1, 0))
  g.op(1)
  g.idle(262)
  g.op(4)
  g.idle(4)
  g.cfg(0x08, pg.lctcfg(3, 2, 2))
  g.tbl(idx(0, 0, 0, 0), ent(0, 0, 0, 3, 0))
  g.tbl(idx(0, 0, 0, 1), ent(0, 0, 0, 2, 0))
  g.idle(10)
  g.reset(1)


def d_events(g):
  g.cfg(0x08, pg.lctcfg(0, 0, 0))
  for j in range(8):
    g.tbl(j, ent(0, 0, 1, 0, 1))
  g.cfg(0x18, 0)
  g.op(1)
  g.idle(3)
  g.op(5)
  g.c()
  g.op(5)
  g.idle(2)
  g.op(9)
  g.c()
  g.op(9)
  g.idle(2)
  g.op(0)
  g.c(mov_we_lsr=1, mov_wdata=0xF)
  g.op(1)
  g.idle(3)
  g.op(5)
  g.op(9)
  g.idle(2)
  g.op(0)
  g.op(5)
  g.op(9)
  g.reset(1)


def d_priority(g):
  g.cfg(0x08, pg.lctcfg(0, 0, 0))
  for j in range(8):
    g.tbl(j, ent(5 & (g.states - 1), 1, 1, 1, 1))
  g.cfg(0x10, 0x1021)
  g.cfg(0x14, 16)
  g.cfg(0x18, 0)
  g.c(mov_we_lsr=1, mov_wdata=0xFFFFFFFF)
  g.op(6)
  g.op(1)
  g.idle(3)
  g.op(3, 2)
  g.op(4)
  g.op(8)
  g.c(mov_we_crc=1, mov_wdata=0x1234)
  g.c(mov_we_state=1, mov_wdata=0xB)
  g.op(3, 3, mov_we_state=1, mov_wdata=6)
  g.op(8, mov_we_crc=1, mov_wdata=0xABCD)
  g.op(4, mov_we_lsr=1, mov_wdata=0xFFFF)
  g.op(6)
  g.op(7)
  g.op(6, mov_we_crc=1, mov_wdata=0x77)
  g.op(7, mov_we_crc=1, mov_wdata=0x77)
  g.c(mov_we_lsr=1, mov_wdata=0xFFFFFFFF)
  g.op(6)
  g.op(7)
  g.c(mov_we_crc=1, mov_wdata=0x3C3C)
  g.c(mov_we_lsr=1, mov_wdata=0xFFFFFFFF)
  g.op(6)
  g.idle(3)
  g.reset(1)


def d_saturation(g):
  for name, en in (("crc_tx", 1), ("crc_rx", 2)):
    g.load(prog_for(g, name), timer=1)
    g.c(mov_we_lsr=1, mov_wdata=0xFFFFFFFF)
    g.op(en)
    g.idle(45, lin=1)
    g.idle(4, lin=0)
    g.op(0)
    g.reset(1)


def d_crc_kat(g):
  for n, case in enumerate(pg.KAT):
    name, w, poly, init, refin, refout, xorout, check = case
    bits = pg.kat_bits(case)
    mask = (1 << w) - 1
    g.reset(1)
    g.load(pg.crc_stream_rx(), crcw=w, poly=poly)
    g.c(mov_we_crc=1, mov_wdata=init & mask)
    g.op(6)
    g.op(2)
    for k, bit in enumerate(bits):
      g.c(lin=bit, op_valid=int(k == len(bits) - 1), op_code=0)
    g.c(mark=n + 1)
    g.reset(1)
    g.load(pg.crc_stream_tx(), crcw=w, poly=poly)
    g.c(mov_we_crc=1, mov_wdata=init & mask)
    g.op(6)
    words = []
    for k in range(0, len(bits), 32):
      words.append(sum(bit << s for s, bit in enumerate(bits[k:k + 32])))
    g.op(1, mov_we_lsr=1, mov_wdata=words[0])
    rest = list(words[1:])
    for k in range(len(bits)):
      kw = {}
      if (k + 1) % 32 == 0 and rest:
        kw = dict(mov_we_lsr=1, mov_wdata=rest.pop(0))
      if k == len(bits) - 1:
        kw.update(op_valid=1, op_code=0)
      g.c(**kw)
    g.c(mark=n + 5)
  g.reset(1)
  # W = 1 and CRCW 33..63
  g.load(pg.crc_stream_rx(), crcw=1, poly=1)
  g.op(6)
  g.op(2)
  for lv in (1, 0, 1, 1, 0, 0):
    g.c(lin=lv)
  g.cfg(0x14, 63)
  g.cfg(0x10, 0xDEADBEEF)
  for lv in (1, 0, 1, 1, 0, 0, 1, 1):
    g.c(lin=lv)
  g.cfg(0x14, 0)
  g.idle(4, lin=1)
  g.reset(1)


def d_attach(g):
  # TX: T = 32, T < 32, FIFO empty then non-empty (retry), attach off
  for lsrcfg in (0x40, 0x40 | 5, 0x40 | 8 | 0x20, 0x00, 0x40 | 31):
    g.reset(1)
    g.load(prog_for(g, "crc_tx"), timer=2, lsrcfg=lsrcfg)
    g.op(1)
    g.idle(10, tx_empty=1)
    for _ in range(50):
      g.c(tx_empty=0 if g.rng.random() < 0.4 else 1, tx_head=g.rng.getrandbits(32))
    g.c(mov_we_lsr=1, mov_wdata=0x55AA55AA, tx_empty=0, tx_head=0x13572468)
    g.idle(20, tx_empty=0, tx_head=0xCAFEF00D)
    g.op(0, tx_empty=0, tx_head=0x99)
  for lsrcfg in (0x40, 0x40 | 6, 0x40 | 17 | 0x20, 0x00, 0x40 | 31):
    g.reset(1)
    g.load(prog_for(g, "crc_rx"), timer=1, lsrcfg=lsrcfg)
    g.op(2)
    for _ in range(80):
      g.c(lin=g.rng.getrandbits(1), rx_full=int(g.rng.random() < 0.3))
    g.c(mov_we_lsr=1, mov_wdata=0xFFFF0000, rx_full=0)
    g.idle(40, lin=1, rx_full=1)
    g.idle(40, lin=0, rx_full=0)
    g.op(0, lin=1)
  # MOV LSR with same-cycle pop and push; attach with halt and op 0; stale RX LSR
  g.reset(1)
  g.load(prog_for(g, "crc_tx"), timer=1, lsrcfg=0x40 | 4)
  g.c(mov_we_lsr=1, mov_wdata=0)
  g.op(1)
  g.run_until(lambda: g.m.count >= 4, tx_empty=1)
  g.c(mov_we_lsr=1, mov_wdata=0xA5A5A5A5, tx_empty=0, tx_head=0x11111111)
  g.c()
  g.c(halt_dis=1, tx_empty=0, tx_head=0x12345678)
  g.op(1)
  g.run_until(lambda: g.m.count >= 4, tx_empty=1)
  g.op(0, tx_empty=0, tx_head=0x87654321)
  g.reset(1)
  g.load(prog_for(g, "crc_rx"), timer=1, lsrcfg=0x40 | 1)
  g.op(2, lin=1)
  for k in range(8):
    g.op(2, lin=k & 1, rx_full=int(k > 5))
  g.reset(1)
  g.load(prog_for(g, "crc_rx"), timer=1, lsrcfg=0x40 | 4)
  g.c(mov_we_lsr=1, mov_wdata=0xDEAD0000)
  g.op(2, lin=1)
  g.idle(3, lin=1)
  g.c(mov_we_lsr=1, mov_wdata=0x12340000, lin=1)
  g.idle(3, lin=1)
  g.c(halt_dis=1, lin=1)
  g.op(2, lin=1)
  g.idle(3, lin=1)
  g.op(0, lin=1)
  g.op(2, lin=1)
  g.idle(3, lin=0)
  g.c(mov_we_lsr=1, mov_wdata=0x0F0F0F0F, lin=1, rx_full=1)
  g.idle(8, lin=1, rx_full=1)
  g.reset(1)
  # RX enabled with stale LSR bits and T < 32
  g.load(prog_for(g, "crc_rx"), timer=1, lsrcfg=0x40 | 8)
  g.c(mov_we_lsr=1, mov_wdata=0xFFFFFFFF)
  g.op(2, lin=1)
  g.idle(10, lin=0)
  g.idle(10, lin=1)
  g.op(2, lin=1)
  g.idle(10, lin=1)
  g.reset(1)


def d_drive(g):
  g.reset(1)
  g.cfg(0x08, pg.lctcfg(0, 0, 0, a=2, b=5))
  g.cfg(0x0C, 0b100_011_110_001)
  for s in range(4):
    for sel in (0, 1):
      g.tbl(idx(0, 0, 0, sel), ent(0, s, 0, 0, 0))
  for j in range(8):
    g.tbl(j, ent(0, j & 3, 0, 0, 0))
  g.cfg(0x00, 2)
  g.op(1)
  g.idle(12)
  g.cfg(0x0C, 0b110_101_011_010)
  g.idle(6)
  g.cfg(0x08, pg.lctcfg(0, 0, 0, a=6, b=3))
  g.idle(6)
  g.cfg(0x08, pg.lctcfg(0, 0, 0, a=4, b=4))
  g.idle(8)
  g.cfg(0x0C, 0b010_001_100_011)
  g.idle(8)
  g.cfg(0x08, pg.lctcfg(0, 0, 0, a=1, b=0))
  g.idle(6)
  g.op(0)
  g.idle(2)
  g.op(2)
  g.idle(2)
  g.op(1)
  g.idle(3)
  g.reset(1)


def d_underrun(g):
  g.reset(1)
  g.cfg(0x08, pg.lctcfg(3, 0, 0))
  g.cfg(0x00, 2)
  g.tbl(idx(0, 0, 0, 0), ent(1, 1, 1, 1, 1))
  g.tbl(idx(0, 0, 1, 0), ent(0, 2, 0, 3, 0))
  g.tbl(idx(1, 0, 0, 0), ent(0, 3, 1, 2, 0))
  g.tbl(idx(1, 0, 1, 0), ent(2 & (g.states - 1), 3, 0, 1, 1))
  g.op(1)
  g.idle(8)
  g.op(9)
  g.idle(6)
  g.op(5)
  g.idle(3)
  g.c(mov_we_lsr=1, mov_wdata=0x1)
  g.idle(8)
  g.op(9)
  g.op(0)
  g.reset(1)


def d_reset_midrun(g):
  prog = prog_for(g, "uart_tx")
  g.reset(1)
  g.load(prog, timer=3, lsrcfg=0x40)
  g.cfg(0x10, 0x1021)
  g.cfg(0x14, 16)
  g.op(6)
  g.op(1)
  g.idle(12, tx_empty=0, tx_head=0x1234)
  g.c(mov_we_crc=1, mov_wdata=0xFFFF)
  g.c(mov_we_state=1, mov_wdata=2)
  g.c(tbl_idx=idx(2, 0, 0, 0), cfg_off=0x04)
  g.reset(1, tbl_idx=idx(2, 0, 0, 0), cfg_off=0x00, tx_empty=0)
  g.c(tbl_idx=idx(2, 0, 0, 0), cfg_off=0x08)
  for off in (0x00, 0x04, 0x14, 0x18, 0x20, 0x24, 0x28, 0x2C, 0x30, 0x34, 0x38):
    g.c(cfg_off=off)
  g.idle(6, tx_empty=0, tx_head=0xFF)
  # RX reset with nonzero state, counter, LSR, CRC, held for several cycles
  prog = prog_for(g, "uart_rx")
  g.load(prog, timer=(2 << 16) | 4, lsrcfg=0x40 | 16)
  g.cfg(0x14, 8)
  g.cfg(0x10, 0x07)
  g.op(6)
  g.op(2, lin=1)
  for k in range(30):
    g.c(lin=1 if k < 6 else int(g.rng.getrandbits(1)))
  g.c(mov_we_crc=1, mov_wdata=0x5A)
  g.c(mov_we_state=1, mov_wdata=1)
  g.c(mov_we_lsr=1, mov_wdata=0xA5A5)
  g.reset(3, lin=1, rx_full=1, cfg_off=0x34)
  g.c(lin=1, cfg_off=0x34)
  g.idle(6, lin=0)
  g.c(rst_n=0, lin=0)
  g.idle(3, lin=0)
  # reset in the very cycle after an enable and in the cycle of a pop
  g.load(prog_for(g, "crc_tx"), timer=1, lsrcfg=0x40 | 8)
  g.op(1)
  g.reset(1)
  g.load(prog_for(g, "crc_tx"), timer=1, lsrcfg=0x40 | 8)
  g.op(1)
  g.run_until(lambda: g.m.count >= 8, tx_empty=1)
  g.reset(1, tx_empty=0, tx_head=0xFFFFFFFF)
  g.idle(3, tx_empty=0, tx_head=0xFFFFFFFF)


def d_protocols(g):
  # UART TX words, then the recorded waveform back through UART RX
  p = 16
  g.reset(1)
  g.load(prog_for(g, "uart_tx"), timer=p, lsrcfg=0x40 | 8)
  queue = [0xA5, 0x3C, 0xFF, 0x00, 0x81]
  g.op(1)
  line = []
  for _ in range(40):
    line.append(g.c(tx_empty=1)["drv_val"] & 1)
  empty_after = 0
  while empty_after < 250:
    o = g.c(tx_empty=int(not queue), tx_head=queue[0] if queue else 0)
    if o["tx_pop"]:
      queue.pop(0)
    line.append(o["drv_val"] & 1)
    if not queue:
      empty_after += 1
  line = line[24:]
  g.reset(1)
  g.load(prog_for(g, "uart_rx"), timer=(8 << 16) | p, sync=1 | (1 << 2) | (1 << 4),
         lsrcfg=0x40 | 8)
  e = line.index(0)
  g.idle(e - 2, lin=1)
  g.op(2, lin=1)
  for lvl in line[e - 1:]:
    g.c(lin=lvl)
  # framing error: stop bit low
  bits = [1] * 4 + [0] + [1, 0, 1, 0, 1, 0, 1, 0] + [0] + [1] * 3
  g.op(2, lin=1)
  for bit in bits:
    g.idle(p, lin=bit)
  # NRZI with bit stuffing, then back through NRZI RX
  p = 8
  g.reset(1)
  g.load(prog_for(g, "nrzi_tx"), timer=p, lsrcfg=0x40)
  queue = [0xFFFFFFFE, 0x7F7F7F7E, 0x12345678, 0xAAAAAAAA]
  g.op(1)
  line = []
  for _ in range(24):
    line.append(g.c(tx_empty=1)["drv_val"] & 1)
  tail = 0
  while tail < 20 * p:
    o = g.c(tx_empty=int(not queue), tx_head=queue[0] if queue else 0)
    if o["tx_pop"]:
      queue.pop(0)
    line.append(o["drv_val"] & 1)
    if not queue:
      tail += 1
  e = next(k for k in range(24, len(line)) if line[k] == 0)
  g.reset(1)
  g.load(prog_for(g, "nrzi_rx"), timer=(4 << 16) | p, sync=1 | (2 << 2) | (1 << 4), lsrcfg=0x40)
  g.idle(e - 2, lin=1)
  g.op(2, lin=1)
  for lvl in line[e - 1:]:
    g.c(lin=lvl)
  # Manchester TX
  p = 4
  g.reset(1)
  g.load(prog_for(g, "man_tx"), timer=p, lsrcfg=0x40)
  g.op(1)
  g.idle(12, tx_empty=1)
  popped = 0
  for _ in range(32 * 2 * p + 20):
    o = g.c(tx_empty=popped, tx_head=0xA5A5A5A5)
    popped |= o["tx_pop"]
  g.reset(1)
  g.load(prog_for(g, "man_rx"), timer=(2 << 16) | p, sync=2 | (2 << 2) | (1 << 4), lsrcfg=0x40)
  g.op(2, lin=0)
  for k in range(100):
    g.c(lin=(k // 2) & 1)
  g.reset(1)


def edge_probe(g, P, S, smode, edge, sjw, t1, t2, wrap, retime=None):
  g.cfg(0x00, (S << 16) | P)
  g.cfg(0x04, smode | (edge << 2) | (sjw << 4))
  base = 1 if edge == 1 else 0
  g.c(lin=base)
  g.op(2, lin=base)
  g.run_until(lambda: g.m.phase == t1, lin=base)
  g.c(lin=1 - base)
  if edge != 2:
    g.c(lin=base)
  if retime is not None:
    g.cfg(0x00, retime, lin=base)
  if wrap:
    g.run_until(lambda: g.m.phase == g.m.P() - 1 and g.m.mode == 2, lin=base, limit=400)
    g.c(lin=base)
  g.run_until(lambda: g.m.phase == t2 % g.m.P() and g.m.mode == 2, lin=base, limit=400)
  g.c(lin=1 - base)
  if edge != 2:
    g.c(lin=base)
  g.idle(2, lin=base)
  g.op(0, lin=base)


def d_resync(g):
  g.reset(1)
  g.cfg(0x08, pg.lctcfg(0, 0, 0))
  for e in pg.crc_stream_rx()["table"].items():
    g.tbl(e[0], e[1])
  g.cfg(0x18, 0)
  r = g.rng
  for smode in range(4):
    for edge in range(4):
      edge_probe(g, 8, 3, smode, edge, 2, 3, 5, 0)
      edge_probe(g, 8, 3, smode, edge, 2, 7, 7, 0)
  for P in (1, 2, 3, 4, 5, 7, 8, 9, 12, 16, 20):
    for k in range(3):
      S = r.choice([0, 1, P // 2, P - 1, P, P + 2])
      edge_probe(g, P, S, r.choice([1, 2, 2]), r.randrange(4), r.choice([1, 2, 3, 255]),
                 r.randrange(P), r.randrange(P), r.random() < 0.5)
  for _ in range(250):
    P = r.choice([1, 2, 2, 3, 4, 5, 6, 7, 8, 9, 12, 16, 20])
    S = r.choice([0, 0, 1, P // 2, P - 1, P, P + 2])
    retime = None
    if r.random() < 0.15:
      retime = r.choice([1, 2, 3, 4]) | (r.choice([0, 1]) << 16)
    edge_probe(g, P, S, r.randrange(4), r.randrange(4), r.choice([1, 1, 2, 3, 255, 0]),
               r.randrange(P), r.randrange(P), r.random() < 0.5, retime)
  g.reset(1)


def d_cfg_enabled(g):
  g.reset(1)
  prog = prog_for(g, "crc_rx")
  g.load(prog, timer=20, lsrcfg=0x40 | 20)
  g.cfg(0x10, 0xFFFFFFFF)
  g.cfg(0x14, 32)
  g.op(6)
  g.op(2, lin=0)
  g.idle(30, lin=1)
  g.idle(3, lin=0)
  g.cfg(0x14, 4)
  g.idle(3, lin=1)
  g.cfg(0x14, 32)
  g.idle(3, lin=0)
  g.cfg(0x14, 12)
  g.idle(3, lin=1)
  g.cfg(0x14, 32)
  g.idle(8, lin=0)
  g.cfg(0x18, 0x40 | 4)
  g.idle(5, lin=1)
  g.cfg(0x18, 0x40 | 8 | 0x20)
  g.idle(25, lin=0)
  g.cfg(0x18, 0x40 | 32)
  g.idle(12, lin=1)
  g.cfg(0x18, 0x40 | 3)
  g.idle(12, lin=1)
  g.cfg(0x18, 0x00)
  g.idle(12, lin=1)
  g.cfg(0x18, 0x20)
  g.idle(12, lin=1)
  g.cfg(0x04, 0x25)
  g.idle(5, lin=0)
  g.cfg(0x00, 0x00040005)
  g.idle(10, lin=1)
  g.cfg(0x00, 0x00000003)
  g.idle(10, lin=0)
  g.op(0)
  g.op(1)
  g.idle(3)
  g.cfg(0x00, 25)
  g.run_until(lambda: g.m.phase >= 12)
  g.cfg(0x00, 4)
  g.idle(6)
  g.cfg(0x00, 2)
  g.idle(6)
  # TIMER reduced below the phase together with an edge, same cycle and after
  g.op(0)
  for retime_same in (0, 1, 2):
    g.cfg(0x00, 30)
    g.cfg(0x04, 0x11 | (2 << 2))
    g.op(2, lin=0)
    g.idle(2, lin=0)
    g.run_until(lambda: g.m.phase >= 14, lin=0)
    if retime_same == 2:
      g.cfg(0x00, 5, lin=0)
      g.c(lin=1)
    elif retime_same:
      g.cfg(0x00, 5, lin=1)
    else:
      g.c(lin=1)
      g.cfg(0x00, 5, lin=0)
    g.idle(8, lin=0)
    g.op(0)
  g.reset(1)


def d_table_race(g):
  g.reset(1)
  g.cfg(0x08, pg.lctcfg(0, 0, 0))
  g.cfg(0x00, 3)
  g.tbl(idx(0, 0, 0, 0), ent(1, 1, 0, 1, 1))
  g.tbl(idx(0, 0, 0, 1), ent(0, 1, 0, 0, 0))
  g.op(1)
  g.run_until(lambda: g.m.phase == 2)
  g.tbl(idx(0, 0, 0, 0), ent(0, 2, 0, 3, 0))
  g.idle(3)
  g.run_until(lambda: g.m.phase == 2)
  g.cfg(0x0C, 0x123, tbl_we=1, tbl_idx=idx(0, 0, 0, 0), tbl_wdata=ent(0, 0, 0, 0, 0))
  g.idle(4)
  g.reset(1)


def d_lct_sources(g):
  g.reset(1)
  r = g.rng
  g.cfg(0x00, 2)
  g.cfg(0x18, 0x40 | 5)
  for src1 in range(4):
    for src2 in range(4):
      g.cfg(0x08, pg.lctcfg(src1, src2, 1, a=r.randrange(8), b=r.randrange(8)))
      for j in range(8):
        for s in range(min(g.states, 4)):
          g.tbl(idx(s, 0, 0, 0) + j, ent(r.randrange(g.states), r.randrange(4), r.randrange(2),
                                      r.randrange(4), r.randrange(2)))
      g.op(r.choice([1, 2]))
      for _ in range(60):
        g.c(lin=r.getrandbits(8), tx_empty=r.getrandbits(1), rx_full=r.getrandbits(1),
            tx_head=r.getrandbits(32))
      g.op(0)
  g.reset(1)


def d_lct8_hi(g):
  g.reset(1)
  g.cfg(0x08, pg.lctcfg(0, 0, 0))
  g.cfg(0x00, 1)
  top = g.states - 1
  g.tbl(idx(0, 0, 0, 0), ent(0xF, 1, 0, 1, 0))
  g.tbl(idx(top, 0, 0, 0), ent(0x9, 1, 0, 0, 1))
  g.tbl(100, 0x3FF)
  g.tbl(127, 0x155)
  g.c(tbl_idx=100)
  g.c(tbl_idx=127)
  g.op(1)
  g.idle(4)
  g.op(3, 0xF)
  g.idle(3)
  g.c(mov_we_state=1, mov_wdata=0xA)
  g.idle(3)
  g.op(3, 0x9)
  g.idle(3)
  g.reset(1)


# ---------------------------------------------------------------- random stimulus

def rnd_timer(r):
  p = r.choice([0, 1, 1, 2, 2, 3, 4, 5, 6, 7, 8, 9, 12, 16, 20, 33])
  pd = max(p, 1)
  s = r.choice([0, 0, 1, pd // 2, pd - 1, pd, pd + 3, 0xFFFF])
  return ((s & 0xFFFF) << 16) | p


def rnd_sync(r):
  return r.randrange(4) | (r.randrange(4) << 2) | (r.choice([0, 1, 1, 2, 3, 5, 255, r.getrandbits(8)]) << 4)


def rnd_lct(r):
  return pg.lctcfg(r.randrange(4), r.randrange(4), r.choice([0, 0, 1, 2, 3, 255, r.getrandbits(8)]),
                   r.randrange(8), r.randrange(8))


def rnd_lsrcfg(r):
  t = r.choice([0, 1, 2, 3, 5, 8, 16, 31, 32 & 31])
  return t | (r.getrandbits(1) << 5) | ((1 if r.random() < 0.6 else 0) << 6)


def rnd_cfg_value(r, off):
  if off == 0x00:
    return rnd_timer(r)
  if off == 0x04:
    return rnd_sync(r)
  if off == 0x08:
    return rnd_lct(r)
  if off == 0x0C:
    return r.getrandbits(12)
  if off == 0x10:
    return r.choice([r.getrandbits(32), 0x04C11DB7, 0x1021, 1])
  if off == 0x14:
    return r.choice([0, 1, 2, 5, 8, 15, 16, 31, 32, 33, 40, 63, r.getrandbits(7)])
  return rnd_lsrcfg(r)


def rnd_entry(r, states, prof):
  ns = r.randrange(states) if r.random() < prof["ns_wide"] else r.randrange(min(3, states))
  adv = 1 if r.random() < prof["adv"] else 0
  ev = 1 if r.random() < prof["ev"] else 0
  return ent(r.randrange(16) if r.random() < 0.1 else ns, r.randrange(4), adv, r.randrange(4), ev)


def rnd_profile(r):
  return dict(ns_wide=r.choice([0.2, 0.7, 1.0]), adv=r.choice([0.2, 0.5, 0.8]),
              ev=r.choice([0.05, 0.2, 0.5]), p_op=r.choice([0.003, 0.02, 0.08]),
              p_cfg=r.choice([0.0, 0.01, 0.05]), p_lin=r.choice([0.05, 0.3, 0.7]),
              p_fifo=r.choice([0.05, 0.3]), p_halt=r.choice([0.0, 0.005, 0.03]))


def rnd_cycle(g, r, prof, st):
  kw = {}
  if r.random() < prof["p_lin"]:
    st["lin"] = r.getrandbits(8) if r.random() < 0.3 else st["lin"] ^ (1 << r.randrange(8))
  kw["lin"] = st["lin"]
  if r.random() < prof["p_fifo"]:
    st["tx_empty"] = r.getrandbits(1)
  if r.random() < prof["p_fifo"]:
    st["rx_full"] = r.getrandbits(1)
  kw["tx_empty"] = st["tx_empty"]
  kw["rx_full"] = st["rx_full"]
  if r.random() < prof["p_op"]:
    kw["op_valid"] = 1
    kw["op_code"] = r.choice([0, 1, 1, 2, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15])
  if r.random() < prof["p_halt"]:
    kw["halt_dis"] = 1
  for n in ("mov_we_lsr", "mov_we_crc", "mov_we_state"):
    if r.random() < 0.015:
      kw[n] = 1
  if r.random() < 0.3:
    kw["mov_wdata"] = r.choice([0, 0xFFFFFFFF, 1, 0x80000000, r.getrandbits(32)])
  if r.random() < prof["p_cfg"]:
    off = r.choice(CFG_OFFS)
    kw.update(cfg_we=1, cfg_off=off | r.getrandbits(2), cfg_wdata=rnd_cfg_value(r, off))
  elif r.random() < 0.002:
    kw.update(cfg_we=1, cfg_off=r.getrandbits(8), cfg_wdata=r.getrandbits(32))
  if r.random() < 0.04:
    j = (g.m.state << 3) | r.getrandbits(3) if r.random() < 0.5 else r.randrange(128)
    kw.update(tbl_we=1, tbl_idx=j, tbl_wdata=rnd_entry(r, g.states, prof))
  g.c(**kw)


def d_random(g, n_cycles):
  r = g.rng
  st = dict(lin=0, tx_empty=1, rx_full=0)
  done = 0
  while done < n_cycles:
    prof = rnd_profile(r)
    start = len(g.rows)
    if r.random() < 0.35:
      g.reset(r.choice([1, 1, 2, 3]), lin=st["lin"])
    for off in CFG_OFFS:
      if r.random() < 0.9:
        g.cfg(off, rnd_cfg_value(r, off))
    if r.random() < 0.7:
      for j in range(8 * g.states):
        kw = {}
        if r.random() < 0.08:
          off = r.choice(CFG_OFFS)
          kw = dict(cfg_we=1, cfg_off=off, cfg_wdata=rnd_cfg_value(r, off))
        g.tbl(j, rnd_entry(r, g.states, prof), **kw)
    g.op(r.choice([1, 2]), lin=st["lin"])
    for _ in range(r.choice([200, 400, 800])):
      rnd_cycle(g, r, prof, st)
    done += len(g.rows) - start


# ---------------------------------------------------------------- driver

def d_second_hits(g):
  """Repeats the rare coincidences with randomized data so each closes more than once."""
  r = g.rng
  g.reset(1)
  # resync with phase >= P after TIMER is reduced while enabled
  g.cfg(0x08, pg.lctcfg(0, 0, 0))
  for j, e in pg.crc_stream_rx()["table"].items():
    g.tbl(j, e)
  g.cfg(0x18, 0)
  for k in range(6):
    g.cfg(0x04, r.choice([1, 2]) | (r.choice([0, 2]) << 2) | (r.choice([1, 3, 255]) << 4))
    g.cfg(0x00, 30)
    g.op(2, lin=0)
    g.run_until(lambda: g.m.phase >= 12 + k, lin=0)
    g.cfg(0x00, r.randrange(2, 7), lin=0)
    g.c(lin=1)
    g.idle(4, lin=0)
    g.op(0)
  g.reset(1)
  # MOV LSR with a same-cycle RX push, MOV state with a same-cycle op 3
  g.load(prog_for(g, "crc_rx"), timer=1, lsrcfg=0x40 | 1)
  g.op(2)
  for _ in range(4):
    g.c(mov_we_lsr=1, mov_wdata=r.getrandbits(32) | 1, lin=r.getrandbits(1))
  g.op(0)
  for _ in range(5):
    g.op(3, r.randrange(16), mov_we_state=1, mov_wdata=r.randrange(1, 16))
  # MOV CRC with bits above W and a same-cycle CRC feed
  g.reset(1)
  g.load(prog_for(g, "crc_tx"), timer=1, crcw=r.choice([5, 12, 16]), poly=0x1021)
  g.c(mov_we_lsr=1, mov_wdata=r.getrandbits(32) | 0x0F0F0F0F)
  g.op(6)
  g.op(1)
  for _ in range(5):
    g.c(mov_we_crc=1, mov_wdata=r.getrandbits(32) | 0x80000000)
  g.op(0)
  # attach with a same-cycle halt_dis or op 0, in TX and RX
  for name, en in (("crc_tx", 1), ("crc_rx", 2)):
    g.reset(1)
    g.load(prog_for(g, name), timer=1, lsrcfg=0x40 | 1)
    for k in range(6):
      g.op(en, lin=1)
      g.idle(3, lin=r.getrandbits(1), tx_empty=0, tx_head=r.getrandbits(32))
      if k & 1:
        g.c(halt_dis=1, lin=1, tx_empty=0, tx_head=r.getrandbits(32))
      else:
        g.op(0, lin=1, tx_empty=0, tx_head=r.getrandbits(32))
  g.reset(1)


def build(states, rng):
  g = Gen(states, rng)
  g.reset(2)
  d_registers(g)
  g.reset(1)
  d_table(g)
  d_modes(g)
  g.reset(1)
  d_counter(g)
  d_events(g)
  d_priority(g)
  d_saturation(g)
  d_crc_kat(g)
  d_attach(g)
  d_drive(g)
  d_underrun(g)
  d_reset_midrun(g)
  d_protocols(g)
  d_resync(g)
  d_cfg_enabled(g)
  d_table_race(g)
  d_lct_sources(g)
  d_lct8_hi(g)
  d_second_hits(g)
  directed = len(g.rows)
  d_random(g, RANDOM_CYCLES)
  g.reset(1)
  return g, directed


def main():
  print("SEED %d" % SEED)
  sections = []
  gaps = 0
  for states in (16, 8):
    g, directed = build(states, random.Random(SEED + states))
    print("CYCLES L%d directed %d random %d" % (states, directed, len(g.rows) - directed))
    for n in cov.NAMES:
      print("COVER L%d.%s %d (min %d)" % (states, n, g.t.cnt[n], cov.MIN_HITS.get(n, 1)))
    gaps += len(cov.gaps(g.t.cnt))
    sections.append(g.rows)
  with open("vectors.txt", "w") as f:
    for rows in sections:
      for line in rows:
        f.write(line + "\n")
  print("COVER_GAPS %d" % gaps)
  return 1 if gaps else 0


if __name__ == "__main__":
  sys.exit(main())
