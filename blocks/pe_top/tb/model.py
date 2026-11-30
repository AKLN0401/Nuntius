"""Chip-level lockstep model for tt_um_akln0401_nuntius, from spec.md (Timing contract, Verification notes).

Raw pads in, expected pads and internal compares out, one call per clock cycle. The behaviour is
the ISS `Chip` (sw/iss.py) co-simulated with the pe_host_spi block model for the host pins.

cycle(rst_n, ui_in, env) is one clock cycle: the pad values in the cycle (rst_n applied just after
the rising edge that starts it) and the expected outputs sampled before the next edge.
  - Reset numbering: while the pad rst_n is 0 the internal reset is asserted at once. After the pad
    rises, `rst_sync1_q` sets at the end of that cycle and `rst_sync_n` at the end of the next, so
    two more cycles are reset cycles (all-0 compares) and ISS cycle 0 is the third.
  - Host pins ui_in[2:0] = {mosi, cs_n, sck} reach the host model with the 2-cycle synchronizer
    delay and reset-to-0; the host model sees in cycle n the pad value of cycle n - 2.
  - Host actions: a `we` or `pop` in cycle w is applied to the ISS after step w, a `re` in cycle r
    is a peek before step r whose result is the host model's rdata in cycle r + 1.
env = (drive_en, drive_val, pull_low, loopback) masks for uio_in, see pad_env().
"""
import importlib.util
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
BLOCKS = os.path.normpath(os.path.join(HERE, "..", ".."))
SW = os.path.normpath(os.path.join(BLOCKS, "..", "sw"))
sys.path.insert(0, SW)

from iss import Chip, Fifo  # noqa: E402


def _load(name, path):
  spec = importlib.util.spec_from_file_location(name, path)
  mod = importlib.util.module_from_spec(spec)
  spec.loader.exec_module(mod)
  return mod


host_model = _load("pe_host_spi_model", os.path.join(BLOCKS, "pe_host_spi", "tb", "model.py"))


def pad_env(uio_out, uio_oe, env):
  """uio_in per pin n: the driven output if uio_oe[n]; else 0 if the bench pulls low; else the
  loopback of uio_out[n-1] (n >= 1); else the bench-driven value if the bench drives; else 1."""
  drv, val, low, lb = env
  v = 0
  for n in range(8):
    if (uio_oe >> n) & 1:
      b = (uio_out >> n) & 1
    elif (low >> n) & 1:
      b = 0
    elif n >= 1 and (lb >> n) & 1:
      b = (uio_out >> (n - 1)) & 1
    elif (drv >> n) & 1:
      b = (val >> n) & 1
    else:
      b = 1
    v |= b << n
  return v


class _ChipProxy:
  def __init__(self, chip, fifo):
    self.chip = chip
    self.fifo = fifo

  def set_err(self, name):
    if name == "tx_overflow":
      self.fifo.staged_drop = True
    self.chip.set_err(name)


class ProbeFifo(Fifo):
  """ISS FIFO that also records whether the staged host word committed or was dropped this cycle."""

  def begin(self):
    Fifo.begin(self)
    self.staged_before = bool(self.host_pending)
    self.staged_commit = False
    self.staged_drop = False

  def commit(self, chip):
    self.staged_commit = bool(self.host_pending and not self.engine_pushed)
    Fifo.commit(self, _ChipProxy(chip, self))


def rx_port(addr):
  """FIFO index if addr is an RX port word (0x7004, 0x7014), else None."""
  e = (addr >> 4) & 0xFF
  if addr >> 12 == 7 and e < 2 and addr & 0xF == 4:
    return e
  return None


class Top:
  def __init__(self, lct_states=8, fifo_depth=4):
    self.lct_states = lct_states
    self.fifo_depth = fifo_depth
    self.reset()

  def reset(self):
    """Pad rst_n low: internal reset asserted, synchronizer chain cleared."""
    self.s1 = 0
    self.sn = 0
    self._fresh()

  def _fresh(self):
    self.chip = Chip(self.lct_states, self.fifo_depth)
    self.chip.txf = [ProbeFifo(self.fifo_depth), ProbeFifo(self.fifo_depth)]
    self.host = host_model.Model()
    self.host.reset()
    self.d1 = (0, 0, 0)
    self.d2 = (0, 0, 0)
    self.rdata = None
    self.cycle_no = 0

  @property
  def live(self):
    return self.sn == 1

  def arch_word(self, addr):
    """Stored architectural value at addr for coverage (instruction memory regardless of running); None for FIFO ports."""
    chip = self.chip
    region = addr >> 12
    if region in (0, 1):
      return chip.engines[region].imem[(addr & 0x3FF) >> 2]
    if region == 7:
      return None
    return chip.host_peek(addr)

  def _reset_out(self, env):
    return {"live": False, "uo_out": 0, "uio_out": 0, "uio_oe": 0, "err": 0, "irq": 0, "levels": 0,
            "uio_in": pad_env(0, 0, env), "we": 0, "re": 0, "pop": 0, "host_err": 0, "addr": 0,
            "wdata": 0, "miso": 0}

  def cycle(self, rst_n, ui_in, env=(0, 0, 0, 0)):
    if not rst_n:
      self.reset()
      return self._reset_out(env)
    if not self.sn:
      out = self._reset_out(env)
      self.sn = self.s1
      self.s1 = 1
      return out
    return self._live_cycle(ui_in & 0xFF, env)

  def _live_cycle(self, ui_in, env):
    chip = self.chip
    sck, cs_n, mosi = ui_in & 1, (ui_in >> 1) & 1, (ui_in >> 2) & 1
    h_sck, h_cs, h_mosi = self.d2
    status = chip.status()
    status_sampled = int(self.host.status_pending)
    rd = self.rdata
    self.rdata = None
    h = self.host.step({"cs_n": h_cs, "sck": h_sck, "mosi": h_mosi, "rdata": rd, "status": status})

    uio_in = pad_env(chip.uio_out, chip.uio_oe, env)
    res = {
      "live": True,
      "uo_out": (chip.uo_out & 0x7F) | (h["miso"] << 7),
      "uio_out": chip.uio_out,
      "uio_oe": chip.uio_oe,
      "err": chip.err,
      "irq": sum(b << i for i, b in enumerate(chip.irq)),
      "levels": chip.levels(),
      "uio_in": uio_in,
      "we": h["we"], "re": h["re"], "pop": h["pop"], "host_err": h["err"],
      "addr": h["addr"], "wdata": h["wdata"], "miso": h["miso"],
      "status": status,
      "rdata_in": rd,
      "status_sampled": status_sampled,
    }
    res["running"] = [int(e.running) for e in chip.engines]
    res["step_end"] = [int(e.running and e.stepping and e.div_cnt == e.div() - 1) for e in chip.engines]
    res["halt_end"] = [int(e.running and chip.host_halt[i]) for i, e in enumerate(chip.engines)]
    res["staged_before"] = [int(bool(f.host_pending)) for f in chip.txf]

    if h["re"]:
      self.rdata = chip.host_peek(h["addr"])
      res["peek"] = self.rdata
    chip.set_inputs(ui_in, uio_in)
    chip.step()
    res["staged_commit"] = [int(f.staged_commit) for f in chip.txf]
    res["staged_drop"] = [int(f.staged_drop) for f in chip.txf]
    res["rx_pushed"] = [int(len(f.pushes) > 0) for f in chip.rxf]
    res["tx_engine_pushed"] = [int(f.engine_pushed) for f in chip.txf]
    if h["we"]:
      res["old"] = self.arch_word(h["addr"])
      chip.host_write(h["addr"], h["wdata"])
      res["new"] = self.arch_word(h["addr"])
    if h["pop"]:
      e = rx_port(h["addr"])
      res["pop_peek_valid"] = chip.rx_peek_valid[e] if e is not None else None
      res["pop_rx_level"] = chip.rxf[e].level() if e is not None else None
      chip.host_pop(h["addr"])
    if h["err"]:
      chip.set_err("spi_err")
    self.d2 = self.d1
    self.d1 = (sck, cs_n, mosi)
    self.cycle_no += 1
    return res
