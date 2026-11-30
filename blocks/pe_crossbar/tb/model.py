"""Golden model for pe_crossbar (spec R1-R7). Cycle-visible: step(inputs) -> outputs.

Outputs are what a testbench sees just before the end-of-cycle clock edge: combinational
outputs from start-of-cycle registers and this cycle's inputs, flop outputs from the
state captured at the previous edge. A cycle with rst_n = 0 shows reset state and holds it.
"""

N_PAD = 15


def pad_index(sel):
  return sel if sel <= 12 else 0


class Model:
  def __init__(self):
    self.reset()

  def reset(self):
    self.owner = [0] * N_PAD
    self.insel = [[0] * 8 for _ in range(2)]
    self.uo = 0
    self.uio_out = 0
    self.uio_oe = 0

  def _lin(self, e, pad_in):
    r = 0
    for l in range(8):
      r |= ((pad_in >> pad_index(self.insel[e][l])) & 1) << l
    return r

  def _decode(self, off):
    """Return ('owner', p), ('insel', e, l) or None for a reserved offset."""
    off &= 0xFFC
    if off < 4 * N_PAD:
      return ("owner", off >> 2)
    if 0x40 <= off < 0x80:
      idx = (off - 0x40) >> 2
      return ("insel", idx >> 3, idx & 7)
    return None

  def _read(self, off):
    d = self._decode(off)
    if d is None:
      return 0
    if d[0] == "owner":
      return self.owner[d[1]]
    return self.insel[d[1]][d[2]]

  def _capture(self, val, oe):
    uo = uio_out = uio_oe = 0
    for p in range(N_PAD):
      o = self.owner[p] & 3
      l = self.owner[p] >> 2
      v = e_ = 0
      if o in (1, 2):
        v = (val[o - 1] >> l) & 1
        e_ = (oe[o - 1] >> l) & 1
      if p < 7:
        uo |= v << p
      else:
        uio_out |= v << (p - 7)
        uio_oe |= e_ << (p - 7)
    return uo, uio_out, uio_oe

  def step(self, i):
    if not i["rst_n"]:
      self.reset()
    off = i["cfg_off"]
    out = {
      "cfg_rdata": self._read(off),
      "cfg_err_set": 0,
      "lin0": self._lin(0, i["pad_in"]),
      "lin1": self._lin(1, i["pad_in"]),
      "uo": self.uo,
      "uio_out": self.uio_out,
      "uio_oe": self.uio_oe,
    }
    if not i["rst_n"]:
      return out
    cap = self._capture((i["val0"], i["val1"]), (i["oe0"], i["oe1"]))
    if i["cfg_we"]:
      d = self._decode(off)
      wd = i["cfg_wdata"]
      if d is not None and d[0] == "owner":
        self.owner[d[1]] = wd & 0x1F
        out["cfg_err_set"] = int((wd & 3) == 3)
      elif d is not None:
        self.insel[d[1]][d[2]] = wd & 0xF
        out["cfg_err_set"] = int((wd & 0xF) > 12)
    self.uo, self.uio_out, self.uio_oe = cap
    return out
