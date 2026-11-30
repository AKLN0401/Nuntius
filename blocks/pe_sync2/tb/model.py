# Golden model of pe_sync2 (spec R1, timing contract): two-flop synchronizer, width-masked.
class Model:
  def __init__(self, width):
    self.mask = (1 << width) - 1
    self.reset()

  def reset(self):
    self.s1 = 0
    self.s2 = 0

  # One rising clock edge. rst_n low holds both stages at 0.
  def step(self, rst_n, d):
    if rst_n:
      self.s2 = self.s1
      self.s1 = d & self.mask
    else:
      self.reset()
    return self.s2

  # Asynchronous reset asserted between clock edges: clears both stages immediately.
  def async_reset(self):
    self.reset()
    return self.s2
