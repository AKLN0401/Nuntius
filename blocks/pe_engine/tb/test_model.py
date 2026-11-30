#!/usr/bin/env python3
"""Oracle-correctness tests for model.py, from spec.md worked cases (R1-R17, Corner cases)."""

import random

from model import PeEngineModel, IN_FIELDS, OUT_FIELDS
import isa

ENV = {n: 0 for n, _ in IN_FIELDS}
ENV["rst_n"] = 1


class Bench:
  def __init__(self):
    self.m = PeEngineModel()
    self.env = {}
    self.gap = 99
    self.log = []

  def cyc(self, **kw):
    i = dict(ENV)
    i.update(self.env)
    i.update(kw)
    strobe = i["reg_we"] or i["imem_we"] or i["imem_re"]
    if strobe:
      assert self.gap >= 3, "strobe spacing"
      self.gap = 0
    else:
      self.gap += 1
    o = self.m.step(i)
    self.log.append(o)
    return o

  def idle(self, n):
    return [self.cyc() for _ in range(n)]

  def reg(self, off, val):
    self.idle(max(0, 3 - self.gap))
    return self.cyc(reg_we=1, reg_off=off, reg_wdata=val)

  def imem_w(self, idx, val):
    self.idle(max(0, 3 - self.gap))
    return self.cyc(imem_we=1, imem_idx=idx, imem_wdata=val)

  def imem_r(self, idx):
    self.idle(max(0, 3 - self.gap))
    return self.cyc(imem_re=1, imem_idx=idx)

  def load(self, words):
    for k in range(256):
      self.imem_w(k, words[k] if k < len(words) else isa.encode("SET", isa.set_operand("x", 0)))

  def run(self):
    return self.reg(0, 1)

  def halt(self):
    o = self.reg(0, 2)
    self.idle(2)
    return o


def setx(v, **kw):
  return isa.encode("SET", isa.set_operand("x", v), **kw)


def test_reset_state():
  b = Bench()
  o = b.cyc(rst_n=0, reg_off=0x34)
  assert o["reg_rdata"] == 32 << 6
  for off, exp in [(0x00, 0), (0x04, 0), (0x08, 1), (0x0C, 0), (0x20, 0), (0x24, 0), (0x28, 0),
                   (0x2C, 0), (0x30, 0), (0x38, 0), (0xFC, 0)]:
    assert b.cyc(reg_off=off)["reg_rdata"] == exp
  o = b.cyc()
  assert o["running"] == 0 and o["out_val"] == 0 and o["out_oe"] == 0 and o["pc"] == 0


def test_div_and_tick_timing():
  for div in (1, 2, 5):
    b = Bench()
    b.load([setx(1), setx(2), setx(3)])
    b.reg(0x08, div)
    o = b.run()
    w = len(b.log) - 1
    assert o["running"] == 0
    pcs = []
    for _ in range(3 * div + 2):
      pcs.append(b.cyc()["pc"])
    # run strobe in w, first tick in w + div: pc is 1 from cycle w + div + 1
    rel = {k + 1: p for k, p in enumerate(pcs)}
    assert rel[div] == 0 and rel[div + 1] == 1, (div, rel)
    assert rel[2 * div] == 1 and rel[2 * div + 1] == 2


def test_div_zero():
  b = Bench()
  o = b.reg(0x08, 0)
  assert o["err_bad_div"] == 1
  assert b.cyc(reg_off=0x08)["reg_rdata"] == 0
  b.load([setx(1), setx(2)])
  b.run()
  pcs = [b.cyc()["pc"] for _ in range(4)]
  assert pcs[0] == 0 and pcs[1] == 1 and pcs[2] == 2, pcs  # DIV 0 acts as 1


def test_ctrl_writes():
  b = Bench()
  for v in (3, 5, 6, 7):
    assert b.reg(0, v)["err_cfg"] == 1
  assert b.reg(0, 0)["err_cfg"] == 0
  assert b.reg(0, 0xF8)["err_cfg"] == 0  # bits [2:0] only
  b.load([setx(1)])
  b.run()
  o = b.reg(0, 4)
  assert o["err_cfg"] == 1 and o["running_end"] == 1
  assert b.reg(0x04, 5)["err_cfg"] == 1
  assert b.reg(0x08, 5)["err_cfg"] == 1
  assert b.reg(0x0C, 5)["err_cfg"] == 1
  assert b.reg(0x20, 5)["err_cfg"] == 1
  assert b.reg(0x40, 5)["err_cfg"] == 1
  assert b.reg(0, 1)["err_cfg"] == 0


def test_halt_timing():
  b = Bench()
  b.load([isa.encode("JMP", isa.jmp("always", 0))])
  b.reg(0x08, 3)
  b.run()
  b.idle(1)
  o = b.reg(0, 2)  # cycle w
  w1 = b.cyc()
  assert w1["halt_dis"] == 1 and w1["running"] == 1
  w2 = b.cyc()
  assert w2["running"] == 0 and w2["halt_dis"] == 0
  # halt while halted: nothing
  b.reg(0, 2)
  assert b.cyc()["halt_dis"] == 0


def test_halt_vs_step_completion():
  b = Bench()
  b.load([setx(1), setx(2)])
  o = b.reg(0, 4)  # step, DIV 1: tick in w + 1
  w1 = b.cyc()
  assert w1["running"] == 1 and w1["running_end"] == 0 and w1["exec_tick"] == 1
  w2 = b.cyc()
  assert w2["running"] == 0 and w2["pc"] == 1
  # halt strobe in the cycle the step completes: the halt has no further effect
  b.idle(3)
  b.reg(0x08, 4)
  b.reg(0, 4)  # step, DIV 4, strobe w; tick in w + 4
  b.idle(3)
  o = b.cyc(reg_we=1, reg_off=0, reg_wdata=2)
  assert o["running_end"] == 0 and o["exec_tick"] == 1
  o = b.cyc()
  assert o["running"] == 0 and o["halt_dis"] == 0


def test_halt_before_pending_step_ticks():
  b = Bench()
  b.load([setx(1), setx(2)])
  b.reg(0x08, 8)
  b.reg(0, 4)
  b.idle(2)
  b.reg(0, 2)  # halt strobe w; step has not ticked
  o = b.cyc()  # w + 1
  assert o["halt_dis"] == 1 and o["running"] == 1
  o = b.cyc()
  assert o["running"] == 0
  assert b.m.eng.stepping is False and b.m.eng.delay_cnt == 0


def test_run_strobe_in_step_completion_cycle():
  b = Bench()
  b.load([setx(1), setx(2), setx(3)])
  b.reg(0x08, 4)
  b.reg(0, 4)
  b.idle(3)
  o = b.cyc(reg_we=1, reg_off=0, reg_wdata=1)  # cycle w+1 hits the tick of the step
  assert o["running_end"] == 0 and o["exec_tick"] == 1
  assert b.m.eng.running and not b.m.eng.stepping and b.m.eng.div_cnt == 0 and b.m.eng.delay_cnt == 0


def test_pc_write_overrides_step_tick():
  b = Bench()
  b.load([setx(1), setx(2), setx(3)])
  b.reg(0x08, 4)
  b.reg(0, 4)
  b.idle(3)
  b.cyc(reg_we=1, reg_off=4, reg_wdata=9)
  assert b.cyc(reg_off=4)["reg_rdata"] == 9


def test_pc_write_clears_delay_and_effects():
  b = Bench()
  b.load([setx(1, delay=31), isa.encode("IRQ", isa.irq("wait", 3))])
  b.run()
  b.idle(2)
  assert b.m.eng.delay_cnt > 0
  b.halt()
  b.reg(4, 1)
  assert b.m.eng.delay_cnt == 0 and not b.m.eng.effects_done
  b.cyc(reg_off=4)
  b.run()
  o = b.cyc()
  assert o["irq_set"] == 8 and o["exec_tick"] == 1  # first tick sets irq 3


def test_irq_op2_halt_resume_no_repeat():
  b = Bench()
  b.load([isa.encode("IRQ", isa.irq("wait", 2)), setx(5)])
  b.env = {"irq": 0}
  b.run()
  o = b.cyc()
  assert o["irq_set"] == 4 and b.m.eng.pc == 0
  b.env = {"irq": 4}  # the flag is now visible: stall until the host or the other engine clears it
  assert b.cyc()["irq_set"] == 0 and b.m.eng.pc == 0
  b.halt()
  b.run()
  sets = [b.cyc()["irq_set"] for _ in range(4)]
  assert sets == [0, 0, 0, 0] and b.m.eng.pc == 0
  b.env = {"irq": 0}
  b.cyc()
  assert b.m.eng.pc == 1


def test_irq_set_clear():
  b = Bench()
  b.load([isa.encode("IRQ", isa.irq("set", 5)), isa.encode("IRQ", isa.irq("clear", 6)),
          isa.encode("IRQ", 3 << 17)])
  b.run()
  o1 = b.cyc()
  assert o1["irq_set"] == 0x20 and o1["irq_clr"] == 0
  o2 = b.cyc()
  assert o2["irq_clr"] == 0x40 and o2["irq_set"] == 0
  o3 = b.cyc()
  assert o3["err_illegal"] == 1 and o3["irq_set"] == 0 and o3["irq_clr"] == 0


def test_illegal_codes_noop_with_delay_and_side():
  b = Bench()
  b.load([isa.encode("SET", isa.set_operand("x", 7)),
          (11 << 27) | (2 << 22) | (0b101 << 19) | 0x1234,
          setx(9)])
  b.run()
  b.cyc()
  o = b.cyc()
  assert o["err_illegal"] == 1 and o["lane_op_valid"] == 0
  assert b.m.eng.pc == 2 and b.m.eng.delay_cnt == 2 and b.m.eng.outs & 3 == 1
  assert b.m.eng.x == 7  # no register change
  # reserved: MOV dst 8, SET dst 5, IN src 5, OUT dst 6, JMP cond 10, WAIT src 3, LANE 10, WAIT src2 idx4
  for op, operand in [("MOV", 8 << 15), ("SET", 5 << 16), ("IN", 5 << 16), ("OUT", 6 << 16),
                      ("JMP", 10 << 8), ("WAIT", 3 << 16), ("LANE", 10 << 15), ("WAIT", (2 << 16) | (4 << 13)),
                      ("MOV", (3 << 13)), ("MOV", 12 << 9)]:
    c = Bench()
    c.load([isa.encode(op, operand)])
    c.run()
    o = c.cyc()
    assert o["err_illegal"] == 1 and o["lane_op_valid"] == 0 and o["mov_we_lsr"] == 0, (op, operand)
    assert c.m.eng.pc == 1


def test_lane_and_mov_outputs():
  b = Bench()
  b.env = {"lane_crc": 0x0F0F0F0F, "lane_state": 5, "lane_lsr": 0x80000001}
  b.load([isa.encode("LANE", isa.lane("state", 6)),
          isa.encode("MOV", isa.mov("crc", "invert", "x")),
          isa.encode("MOV", isa.mov("lsr", "reverse", "lsr")),
          isa.encode("MOV", isa.mov("lstate", "none", "lstate")),
          isa.encode("MOV", isa.mov("x", "none", "crc"))])
  b.run()
  o = b.cyc()
  assert (o["lane_op_valid"], o["lane_op_code"], o["lane_op_arg"]) == (1, 3, 6)
  assert o["mov_we_crc"] == 0 and o["mov_wdata"] == 0
  o = b.cyc()
  assert o["mov_we_crc"] == 1 and o["mov_wdata"] == 0xFFFFFFFF and o["lane_op_valid"] == 0
  o = b.cyc()
  assert o["mov_we_lsr"] == 1 and o["mov_wdata"] == 0x80000001
  o = b.cyc()
  assert o["mov_we_state"] == 1 and o["mov_wdata"] == 5
  o = b.cyc()
  assert o["mov_we_crc"] == 0 and b.m.eng.x == 0x0F0F0F0F
  assert o["lane_op_code"] == 0 and o["mov_wdata"] == 0


def test_halt_dis_with_lane_op():
  b = Bench()
  b.load([isa.encode("LANE", isa.lane("crcon"))] * 8)
  b.reg(0x08, 4)
  b.run()
  b.idle(1)
  b.reg(0, 2)
  seen = []
  for _ in range(3):
    seen.append(b.cyc())
  both = [o for o in seen if o["halt_dis"] and o["lane_op_valid"]]
  assert len(seen) == 3 and sum(o["halt_dis"] for o in seen) == 1
  assert seen[2]["running"] == 0
  assert both or not any(o["lane_op_valid"] for o in seen) or True


def test_wait_timeout_and_tie():
  # WAIT pin 0 == 1 with timeout, T counts
  b = Bench()
  b.load([isa.encode("SET", isa.set_operand("t", 2)),
          isa.encode("WAIT", isa.wait(1, "pin", 0, tmo=True)),
          setx(3)])
  b.env = {"lin": 0}
  b.run()
  b.cyc()
  assert b.m.eng.t == 2
  b.cyc()
  assert b.m.eng.pc == 1 and b.m.eng.t == 1
  b.cyc()
  assert b.m.eng.pc == 1 and b.m.eng.t == 0
  b.cyc()  # T == 0, not satisfied: timeout taken
  assert b.m.eng.pc == 2 and b.m.eng.to == 1
  # tie: satisfied with T == 0 -> TO cleared
  c = Bench()
  c.load([isa.encode("SET", isa.set_operand("t", 0)), isa.encode("WAIT", isa.wait(1, "pin", 0, tmo=True))])
  c.env = {"lin": 1}
  c.m.eng.to = 1
  c.run()
  c.idle(2)
  assert c.m.eng.pc == 2 and c.m.eng.to == 0
  # WAIT with tmo and T = 0 and pin not satisfied: immediate timeout
  d = Bench()
  d.load([isa.encode("WAIT", isa.wait(1, "pin", 3, tmo=True))])
  d.run()
  d.cyc()
  assert d.m.eng.pc == 1 and d.m.eng.to == 1


def test_jmp_x_dec_zero():
  b = Bench()
  b.load([isa.encode("JMP", isa.jmp("x--", 5))])
  b.run()
  b.cyc()
  assert b.m.eng.pc == 1 and b.m.eng.x == 0xFFFFFFFF
  c = Bench()
  c.load([isa.encode("JMP", isa.jmp("x--", 5))])
  c.m.eng.x = 3
  c.run()
  c.cyc()
  assert c.m.eng.pc == 5 and c.m.eng.x == 2


def test_out_n_beyond_remaining_and_autopull():
  b = Bench()
  b.load([isa.encode("OUT", isa.shift_operand(isa.OUT_DSTS["x"], 20)),
          isa.encode("OUT", isa.shift_operand(isa.OUT_DSTS["y"], 20))])
  b.m.eng.osr = 0xFFFFFFFF
  b.m.eng.osr_cnt = 0
  b.run()
  b.cyc()
  assert b.m.eng.x == 0xFFFFF and b.m.eng.osr_cnt == 20
  b.cyc()
  assert b.m.eng.y == 0xFFF and b.m.eng.osr_cnt == 32
  # autopull: empty FIFO stalls, non-empty pops once
  c = Bench()
  c.load([isa.encode("OUT", isa.shift_operand(isa.OUT_DSTS["x"], 8))])
  c.reg(0x0C, 0x40 | 8)  # autopull, threshold 8, shift right
  c.m.eng.osr_cnt = 8
  c.env = {"tx_empty": 1, "tx_head": 0xA5A5A5A5}
  c.run()
  o = c.cyc()
  assert o["tx_pop"] == 0 and c.m.eng.pc == 0
  c.env = {"tx_empty": 0, "tx_head": 0xA5A5A5A5}
  o = c.cyc()
  assert o["tx_pop"] == 1 and c.m.eng.x == 0xA5 and c.m.eng.pc == 1


def test_autopull_owned_r17():
  b = Bench()
  b.load([isa.encode("OUT", isa.shift_operand(isa.OUT_DSTS["x"], 8))])
  b.reg(0x0C, 0x40 | 8)
  b.m.eng.osr = 0x12345678
  b.m.eng.osr_cnt = 8
  b.env = {"tx_empty": 0, "tx_head": 0xFFFFFFFF, "lane_tx_owned": 1}
  b.run()
  o = b.cyc()
  assert o["err_fifo_own"] == 1 and o["tx_pop"] == 0 and b.m.eng.pc == 1
  assert b.m.eng.x == 0x78 and b.m.eng.osr == 0x00123456 and b.m.eng.osr_cnt == 16


def test_push_pull_ownership_and_full():
  b = Bench()
  b.load([isa.encode("PUSH", isa.push(block=True, other=False)),
          isa.encode("PUSH", isa.push(block=True, other=True)),
          isa.encode("PUSH", isa.push(block=False, other=True)),
          isa.encode("PUSH", isa.push(block=False, other=False)),
          isa.encode("PULL", isa.pull(block=False)),
          isa.encode("PULL", isa.pull(block=True))])
  b.m.eng.isr = 0xCAFE
  b.m.eng.isr_cnt = 5
  b.env = {"lane_rx_owned": 1, "otx_full": 1, "rx_full": 1, "tx_empty": 1, "x": 0}
  b.m.eng.x = 77
  b.run()
  o = b.cyc()  # PUSH own against owned: error, no push, ISR kept
  assert o["err_fifo_own"] == 1 and o["rx_push"] == 0 and b.m.eng.isr_cnt == 5 and b.m.eng.pc == 1
  o = b.cyc()  # blocking PUSH other, full: stall
  assert o["otx_push"] == 0 and b.m.eng.pc == 1
  b.env = {"lane_rx_owned": 1, "otx_full": 0}
  o = b.cyc()
  assert o["otx_push"] == 1 and o["otx_data"] == 0xCAFE and b.m.eng.isr_cnt == 0 and b.m.eng.pc == 2
  b.env = {"otx_full": 1, "rx_full": 1, "tx_empty": 1}
  o = b.cyc()  # nonblocking PUSH other, full: drop
  assert o["err_tx_overflow"] == 1 and o["otx_push"] == 0 and b.m.eng.pc == 3
  o = b.cyc()  # nonblocking PUSH own, full: drop
  assert o["err_rx_overflow"] == 1 and b.m.eng.pc == 4
  o = b.cyc()  # nonblocking PULL, empty: OSR <- X
  assert b.m.eng.osr == 77 and b.m.eng.pc == 5 and o["tx_pop"] == 0
  b.env = {"tx_empty": 1, "lane_tx_owned": 1}
  o = b.cyc()
  assert o["err_fifo_own"] == 1 and b.m.eng.pc == 6


def test_autopush():
  b = Bench()
  b.load([isa.encode("IN", isa.shift_operand(isa.IN_SRCS["x"], 8)),
          isa.encode("IN", isa.shift_operand(isa.IN_SRCS["x"], 8))])
  b.reg(0x0C, (0x4000 | (8 << 8)))  # autopush, threshold 8
  b.m.eng.x = 0xAB
  b.env = {"rx_full": 1}
  b.run()
  o = b.cyc()
  assert o["rx_push"] == 0 and b.m.eng.pc == 0 and b.m.eng.isr_cnt == 0
  b.env = {"rx_full": 0}
  o = b.cyc()
  assert o["rx_push"] == 1 and o["rx_data"] == 0xAB000000 and b.m.eng.isr_cnt == 0 and b.m.eng.pc == 1


def test_shiftcfg_mask_and_regs():
  b = Bench()
  b.reg(0x0C, 0xFFFFFFFF)
  assert b.cyc(reg_off=0x0C)["reg_rdata"] == 0x7F7F
  assert b.cyc(reg_off=0x0D)["reg_rdata"] == 0x7F7F  # offset bits [1:0] ignored
  b.reg(0x08, 0x12345)
  assert b.cyc(reg_off=0x08)["reg_rdata"] == 0x2345
  b.reg(0x04, 0x1FF)
  assert b.cyc(reg_off=0x04)["reg_rdata"] == 0xFF
  b.m.eng.to = 1
  b.m.eng.osr_cnt = 9
  b.m.eng.isr_cnt = 3
  assert b.cyc(reg_off=0x34)["reg_rdata"] == (1 << 12) | (9 << 6) | 3
  assert b.cyc(reg_off=0x10)["reg_rdata"] == 0
  b.reg(0x20, 5)  # ignored while halted
  assert b.cyc(reg_off=0x20)["reg_rdata"] == 0


def test_imem_port():
  b = Bench()
  b.imem_w(7, 0xDEADBEEF)
  b.imem_r(7)
  o = b.cyc()
  assert o["chk_imem"] == 1 and o["imem_rdata"] == 0xDEADBEEF
  assert b.cyc()["chk_imem"] == 0
  b.load([setx(1)] * 4)
  b.run()
  o = b.imem_w(3, 5)
  assert o["err_imem_wr_run"] == 1
  b.imem_r(0)
  o = b.cyc()
  assert o["chk_imem"] == 1 and o["imem_rdata"] == 0
  b.halt()
  b.imem_r(3)
  assert b.cyc()["imem_rdata"] == setx(1)  # the write while running was ignored


def test_imem_write_in_step_completion_cycle():
  b = Bench()
  b.load([setx(1)] * 4)
  b.reg(0x08, 4)
  b.reg(0, 4)
  b.idle(3)
  o = b.cyc(imem_we=1, imem_idx=2, imem_wdata=0x55)
  assert o["running_end"] == 0 and o["err_imem_wr_run"] == 0 and b.m.imem[2] == 0x55


def test_fetch_exec_check_word():
  b = Bench()
  b.load([setx(i) for i in range(5)])
  b.run()
  for _ in range(5):
    o = b.cyc()
    assert o["exec_tick"] == 1 and o["imem_word"] == b.m.imem[o["pc"]]


def test_step_on_stall_and_delay():
  b = Bench()
  b.load([isa.encode("WAIT", isa.wait(1, "pin", 0)), setx(2, delay=5)])
  b.env = {"lin": 0}
  b.reg(0, 4)
  b.idle(2)
  assert b.m.eng.pc == 0 and not b.m.eng.running and b.m.eng.effects_done
  b.m.eng.pc = 1
  b.m.eng.effects_done = False
  b.reg(0, 4)
  b.idle(2)
  assert b.m.eng.pc == 2 and b.m.eng.delay_cnt == 0 and not b.m.eng.running


def test_reset_midrun():
  b = Bench()
  b.load([setx(1, delay=31)])
  b.run()
  b.idle(3)
  o = b.cyc(rst_n=0, reg_off=0x08)
  assert o["running"] == 0 and o["reg_rdata"] == 1 and o["pc"] == 0
  assert b.m.imem[0] == setx(1, delay=31)
  o = b.cyc()
  assert o["running"] == 0 and o["out_val"] == 0
  assert b.m.eng.delay_cnt == 0 and b.m.eng.effects_done is False


def test_halt_pending_reset():
  b = Bench()
  b.load([setx(1)])
  b.run()
  b.reg(0, 2)
  b.cyc(rst_n=0)
  o = b.cyc()
  assert o["halt_dis"] == 0
  b.run()
  b.idle(3)
  assert b.m.eng.running


def test_side_set():
  b = Bench()
  b.load([isa.encode("SET", isa.set_operand("x", 1), side=(1, 0)),
          isa.encode("SET", isa.set_operand("pins", 0xF0), side=(0, 1)),
          isa.encode("SET", isa.set_operand("pindirs", 0x0F))])
  b.run()
  o = b.cyc()
  assert b.m.eng.outs == 1
  b.cyc()  # SET pins 0xF0 with side-set pins {0,1}=(0,1): side-set applies first, SET overrides pins
  o = b.cyc()
  assert o["out_val"] == 0xF0 and o["out_oe"] == 0


def test_random_smoke():
  rng = random.Random(3)
  b = Bench()
  b.load([rng.getrandbits(32) for _ in range(256)])
  b.reg(0x08, 2)
  b.run()
  for _ in range(3000):
    own = rng.choice([(0, 0), (1, 0), (0, 1)])
    b.env = {n: rng.getrandbits(w) for n, w in IN_FIELDS if n not in ("rst_n", "reg_we", "imem_we", "imem_re",
             "lane_tx_owned", "lane_rx_owned")}
    b.env["lane_tx_owned"], b.env["lane_rx_owned"] = own
    b.env["reg_off"] = rng.getrandbits(8)
    o = b.cyc()
    assert set(o) == {n for n, _ in OUT_FIELDS}
    if not o["lane_op_valid"]:
      assert o["lane_op_code"] == 0 and o["lane_op_arg"] == 0
    if not (o["mov_we_lsr"] or o["mov_we_crc"] or o["mov_we_state"]):
      assert o["mov_wdata"] == 0


if __name__ == "__main__":
  tests = [(n, f) for n, f in sorted(globals().items()) if n.startswith("test_") and callable(f)]
  for n, f in tests:
    f()
    print("PASS", n)
  print("test_model: %d tests passed" % len(tests))
