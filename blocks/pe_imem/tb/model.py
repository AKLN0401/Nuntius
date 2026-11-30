# Golden model of pe_imem (spec timing contract): 256x32 single-port memory, read latency 1.
# rdata None means X (never-written read, or nothing read yet).
class Model:
  def __init__(self):
    self.reset()

  def reset(self):
    self.mem = {}
    self.rdata = None
    self.x_from_read = False

  # One rising clock edge; returns rdata visible after it (the next cycle).
  def step(self, en, we, addr, wdata):
    if en:
      if we:
        self.mem[addr] = wdata & 0xFFFFFFFF
      else:
        self.rdata = self.mem.get(addr)
        self.x_from_read = self.rdata is None
    return self.rdata
