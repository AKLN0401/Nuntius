# Golden model of pe_fifo (spec R1-R7, timing contract). Cycle-visible.
# step() returns the start-of-cycle outputs for the cycle, then applies the cycle's inputs.
# An asserted rst_n acts asynchronously: the reset state is visible in the same cycle.


class Model:
  def __init__(self, depth=4, width=32):
    self.depth = depth
    self.mask = (1 << width) - 1
    self.reset()

  def reset(self):
    self.q = []

  def outputs(self):
    return {
      "head": self.q[0] if self.q else 0,
      "full": int(len(self.q) == self.depth),
      "empty": int(len(self.q) == 0),
      "level": len(self.q),
    }

  def step(self, inputs):
    if not inputs["rst_n"]:
      self.reset()
      return self.outputs()
    out = self.outputs()
    do_pop = inputs["pop"] and not out["empty"]
    do_push = inputs["push"] and not out["full"]
    if do_pop:
      self.q.pop(0)
    if do_push:
      self.q.append(inputs["push_data"] & self.mask)
    return out
