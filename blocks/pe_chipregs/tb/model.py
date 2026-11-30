"""Golden model for pe_chipregs (spec R1-R6). Cycle-visible: step(inputs) -> outputs.

Outputs are the values seen just before the end-of-cycle clock edge: registers as
they stand at the start of the cycle, combinational views from those and the inputs.
A cycle with rst_n = 0 shows reset state and holds it.
"""

ERR_MASK = 0x7FF


class Model:
  def __init__(self):
    self.reset()

  def reset(self):
    self.err = 0
    self.irq = 0
    self.pend = 0
    self.time = 0

  def step(self, i):
    if not i["rst_n"]:
      self.reset()
    off = i["cfg_off"] & 0xFFC
    running = i["running"]
    status = ((running & 3)
              | (((self.irq >> 7) & 1) << 2)
              | (int(self.err != 0) << 3)
              | ((1 - (i["rx_empty"] & 1)) << 4)
              | ((1 - (i["tx_full"] & 1)) << 5)
              | ((1 - ((i["rx_empty"] >> 1) & 1)) << 6)
              | ((1 - ((i["tx_full"] >> 1) & 1)) << 7))
    levels = (i["tx_level0"] | (i["rx_level0"] << 4) | (i["tx_level1"] << 8) | (i["rx_level1"] << 12))
    rdata = {0x00: status, 0x04: self.err, 0x08: self.irq, 0x0C: levels, 0x10: self.time}.get(off, 0)
    out = {"cfg_rdata": rdata, "irq": self.irq, "status": status, "levels": levels, "timestamp": self.time}
    if not i["rst_n"]:
      return out
    clr = i["cfg_wdata"] & ERR_MASK if (i["cfg_we"] and off == 0x04) else 0
    new_pend = i["cfg_wdata"] & 0xFF if (i["cfg_we"] and off == 0x08) else 0
    self.err = ((self.err | (i["err_set"] & ERR_MASK)) & ~clr) & ERR_MASK
    clears = i["irq_clr0"] | i["irq_clr1"] | self.pend
    self.irq = ((self.irq & ~clears) | i["irq_set0"] | i["irq_set1"]) & 0xFF
    self.pend = new_pend
    self.time = (self.time + 1) & 0xFFFFFFFF
    return out
