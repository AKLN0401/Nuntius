"""Golden model for pe_engine, one cycle per step().

Wraps the ISS Engine (../../../sw/iss.py, not copied) with a stub context built from the
cycle's environment inputs, stub FIFOs, the Chip.write_engine_reg/read_engine_reg host logic
(called on a one-engine Chip), and the Chip.step halt handling, plus the block-boundary
rules R10-R17 of spec.md (running_end, imem_rdata, don't-care data ports).
"""

import os
import sys
from types import SimpleNamespace

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "..", "sw"))
from iss import Chip, Engine, ERR_BITS  # noqa: E402
from isa import decode  # noqa: E402

MASK32 = 0xFFFFFFFF
LANE_NAMES = ["disable", "tx", "rx", "state", "clrcnt", "clrevent", "crcon", "crcoff", "clrcrc", "clrunder"]
ERR_NAMES = {v: k for k, v in ERR_BITS.items()}

# (name, width) in vectors.txt column order: inputs, then expected outputs.
IN_FIELDS = [
  ("rst_n", 1), ("reg_we", 1), ("reg_off", 8), ("reg_wdata", 32),
  ("imem_we", 1), ("imem_re", 1), ("imem_idx", 8), ("imem_wdata", 32),
  ("lin", 8), ("tx_empty", 1), ("tx_head", 32), ("rx_full", 1), ("otx_full", 1),
  ("levels", 16), ("lane_flags", 4), ("lane_state", 4), ("lane_lsr", 32), ("lane_crc", 32),
  ("lane_tx_owned", 1), ("lane_rx_owned", 1), ("irq", 8), ("timestamp", 32),
]
OUT_FIELDS = [
  ("reg_rdata", 32), ("imem_rdata", 32), ("chk_imem", 1),
  ("running", 1), ("running_end", 1),
  ("err_imem_wr_run", 1), ("err_cfg", 1), ("err_illegal", 1), ("err_bad_div", 1),
  ("err_fifo_own", 1), ("err_rx_overflow", 1), ("err_tx_overflow", 1),
  ("out_val", 8), ("out_oe", 8),
  ("tx_pop", 1), ("rx_push", 1), ("rx_data", 32), ("otx_push", 1), ("otx_data", 32),
  ("lane_op_valid", 1), ("lane_op_code", 4), ("lane_op_arg", 4), ("halt_dis", 1),
  ("mov_we_lsr", 1), ("mov_we_crc", 1), ("mov_we_state", 1), ("mov_wdata", 32),
  ("irq_set", 8), ("irq_clr", 8),
  ("pc", 8), ("exec_tick", 1), ("imem_word", 32),
]
ERR_PORTS = {
  "imem_wr_run": "err_imem_wr_run", "cfg_err": "err_cfg", "illegal_instr": "err_illegal",
  "bad_div": "err_bad_div", "fifo_own": "err_fifo_own", "rx_overflow": "err_rx_overflow",
  "tx_overflow": "err_tx_overflow",
}


class TracedEngine(Engine):
  """ISS Engine that remembers what execute() returned (coverage only)."""

  def execute(self, ctx, op, opd, first):
    self.result = super().execute(ctx, op, opd, first)
    return self.result


class StubFifo:
  def __init__(self, ok, head):
    self.ok = ok
    self.head = head
    self.pops = 0
    self.pushes = []
    self.engine_pushed = False

  def can_pop(self):
    return self.ok

  def pop(self):
    self.pops += 1
    return self.head

  def can_push(self):
    return self.ok

  def push(self, w):
    self.pushes.append(w & MASK32)


class StubChip:
  def __init__(self):
    self.errs = set()

  def set_err(self, name):
    self.errs.add(name)


class PeEngineModel:
  def __init__(self):
    self.imem = [0] * 256
    self.chip = Chip()
    self.last = {}
    self.reset()

  def reset(self):
    self.eng = TracedEngine(0, 0)
    self.eng.result = None
    self.eng.imem = self.imem
    self.chip.engines[0] = self.eng
    self.chip.host_halt[0] = False
    self.host_halt = False
    self.imem_rd = None

  def _host_call(self, fn, *args):
    """Run a Chip host method on the one engine; return the error names it raised."""
    chip = self.chip
    chip.err = 0
    self.eng.last_fetch_access = -10
    fn(*args)
    self.eng.last_fetch_access = -10
    errs = {ERR_NAMES[b] for b in range(11) if (chip.err >> b) & 1}
    if chip.host_halt[0]:
      chip.host_halt[0] = False
      self.host_halt = True
    return errs

  def _zero_outputs(self):
    return {n: 0 for n, _ in OUT_FIELDS}

  def step(self, i):
    if not i["rst_n"]:
      self.reset()
      o = self._zero_outputs()
      o["reg_rdata"] = self.chip.read_engine_reg(0, i["reg_off"] & 0xFC)
      self.last = {"reset": True}
      return o

    eng = self.eng
    chip = self.chip
    assert i["reg_we"] + i["imem_we"] + i["imem_re"] <= 1
    o = self._zero_outputs()

    o["reg_rdata"] = chip.read_engine_reg(0, i["reg_off"] & 0xFC)
    start_running = eng.running
    stepping = eng.stepping
    tick = eng.running and eng.div_cnt == eng.div() - 1
    exec_tick = tick and eng.delay_cnt == 0
    pre = {
      "running": eng.running, "stepping": eng.stepping, "tick": tick, "exec": exec_tick,
      "pc": eng.pc, "delay_cnt": eng.delay_cnt, "effects_done": eng.effects_done,
      "div_reg": eng.div_reg, "shiftcfg": eng.shiftcfg, "x": eng.x, "y": eng.y, "t": eng.t,
      "to": eng.to, "isr_cnt": eng.isr_cnt, "osr_cnt": eng.osr_cnt, "halt_pending": self.host_halt,
      "pc_word": self.imem[eng.pc],
    }
    o["running"] = int(eng.running)
    o["running_end"] = int(eng.running and not (stepping and tick))
    o["out_val"] = eng.outs
    o["out_oe"] = eng.oes
    o["pc"] = eng.pc
    o["exec_tick"] = int(exec_tick)
    o["imem_word"] = self.imem[eng.pc]
    if self.imem_rd is not None:
      o["chk_imem"] = 1
      o["imem_rdata"] = self.imem_rd

    ctx = SimpleNamespace(
      chip=StubChip(),
      inputs=i["lin"],
      irq=[(i["irq"] >> k) & 1 for k in range(8)],
      lane=SimpleNamespace(crc=i["lane_crc"], state=i["lane_state"], lsr=i["lane_lsr"]),
      lane_flags=i["lane_flags"],
      timestamp=i["timestamp"],
      levels=i["levels"],
      own_tx=StubFifo(not i["tx_empty"], i["tx_head"]),
      own_rx=StubFifo(not i["rx_full"], 0),
      other_tx=StubFifo(not i["otx_full"], 0),
      own_tx_owned=bool(i["lane_tx_owned"]),
      own_rx_owned=bool(i["lane_rx_owned"]),
      irq_set=set(),
      irq_clr=set(),
      lane_ops=[],
    )
    assert not (i["lane_tx_owned"] and i["lane_rx_owned"])
    eng.result = None
    eng.cycle(ctx)
    post_effects_done = eng.effects_done
    post_delay = eng.delay_cnt

    halt_dis = 0
    halt_lost = False
    if self.host_halt:
      self.host_halt = False
      if eng.running:
        eng.running = False
        eng.stepping = False
        eng.delay_cnt = 0
        halt_dis = 1
      else:
        halt_lost = True

    errs = set(ctx.chip.errs)
    assert ctx.own_tx.pops <= 1 and len(ctx.own_rx.pushes) <= 1 and len(ctx.other_tx.pushes) <= 1

    o["tx_pop"] = int(ctx.own_tx.pops > 0)
    if ctx.own_rx.pushes:
      o["rx_push"] = 1
      o["rx_data"] = ctx.own_rx.pushes[0]
    if ctx.other_tx.pushes:
      o["otx_push"] = 1
      o["otx_data"] = ctx.other_tx.pushes[0]
    for kind, val in ctx.lane_ops:
      if kind in LANE_NAMES:
        o["lane_op_valid"] = 1
        o["lane_op_code"] = LANE_NAMES.index(kind)
        o["lane_op_arg"] = val
      else:
        o["mov_we_" + kind[4:]] = 1
        o["mov_wdata"] = val & MASK32
    o["halt_dis"] = halt_dis
    for k in ctx.irq_set:
      o["irq_set"] |= 1 << k
    for k in ctx.irq_clr:
      o["irq_clr"] |= 1 << k

    # Host strobes apply after the cycle's step (R10); running now equals running_end.
    imem_rd_next = None
    if i["reg_we"]:
      errs |= self._host_call(chip.host_write, 0x4000 + (i["reg_off"] & 0xFC), i["reg_wdata"])
    if i["imem_we"]:
      errs |= self._host_call(chip.host_write, i["imem_idx"] * 4, i["imem_wdata"])
    if i["imem_re"]:
      imem_rd_next = 0 if start_running else self.imem[i["imem_idx"]]
    self.imem_rd = imem_rd_next

    for e in errs:
      o[ERR_PORTS[e]] = 1

    self.last = {
      "pre": pre, "result": eng.result, "post_effects_done": post_effects_done,
      "post_delay": post_delay, "halt_lost": halt_lost, "start_running": start_running,
      "running_end": o["running_end"], "errs": errs,
    }
    if exec_tick:
      op, delay, side, opd = decode(pre["pc_word"])
      self.last.update(op=op, delay=delay, side=side, opd=opd, first=not pre["effects_done"],
                       stalled=eng.result == "stall")
    return o
