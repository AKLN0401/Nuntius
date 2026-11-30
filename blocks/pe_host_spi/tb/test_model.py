#!/usr/bin/env python3
"""Unit tests for model.py: hand-derived expectations from spec.md R1-R10 and its corner cases.

The driver works at block-pin level with 4-cycle SCK phases. A bit's rise cycle r is the
cycle with sck 1 (previous 0); the host samples MISO two cycles earlier (the pad edge).
"""
from model import Model


def word_mem(m):
  return lambda a: m.get(a, 0)


class Drv:
  def __init__(self, mem=None, status=None):
    self.m = Model()
    self.mem = mem if mem is not None else {}
    self.status = status if status is not None else (lambda t: 0)
    self.log = []
    self.last = None
    self.rises = []
    self.rst_idle()

  def rst_idle(self):
    self.m.reset()
    self.last = None
    self.cyc(1, 0, 0)
    self.cyc(1, 0, 0)

  def cyc(self, cs_n, sck, mosi):
    t = len(self.log)
    rdata = None
    if self.last is not None and self.last["re"]:
      rdata = self.mem.get(self.last["addr"], 0)
    prev = self.log[-1]["sck_in"] if self.log else 0
    out = self.m.step({"cs_n": cs_n, "sck": sck, "mosi": mosi, "rdata": rdata,
                       "status": self.status(t)})
    out = dict(out)
    out["sck_in"] = sck
    out["cs_in"] = cs_n
    out["rise"] = bool(sck and not prev and not cs_n)
    self.log.append(out)
    self.last = out
    return out

  def txn(self, data, nbits=None, cs_rise_after_last=None):
    """Clock `data` bytes MSB first; returns the log index of each bit's rise cycle."""
    nbits = len(data) * 8 if nbits is None else nbits
    self.cyc(0, 0, 0)
    self.cyc(0, 0, 0)
    rises = []
    for k in range(nbits):
      bit = (data[k // 8] >> (7 - k % 8)) & 1
      rises.append(len(self.log))
      for _ in range(4):
        self.cyc(0, 1, bit)
      for _ in range(4):
        self.cyc(0, 0, bit)
    self.cyc(0, 0, 0)
    self.cyc(1, 0, 0)
    for _ in range(4):
      self.cyc(1, 0, 0)
    self.rises = rises
    return rises

  def strobes(self, name):
    return [(t, o["addr"], o["wdata"]) for t, o in enumerate(self.log) if o[name]]

  def host_bits(self):
    """MISO sampled at each rise cycle minus 2, as a host would at the pad edge."""
    return [self.log[r - 2]["miso"] for r in self.rises]

  def host_bytes(self):
    bits = self.host_bits()
    out = []
    for i in range(len(bits) // 8):
      v = 0
      for b in bits[8 * i:8 * i + 8]:
        v = (v << 1) | b
      out.append(v)
    return out


def test_reset_state():
  m = Model()
  o = m.outputs()
  assert o["miso"] == 0 and o["we"] == 0 and o["re"] == 0 and o["pop"] == 0 and o["err"] == 0
  assert o["addr"] == 0 and o["wdata"] == 0


def test_write_one_word_timing():
  d = Drv()
  r = d.txn([0x02, 0x00, 0x10, 0x11, 0x22, 0x33, 0x44])
  ev = d.strobes("we")
  assert ev == [(r[-1] + 1, 0x0010, 0x44332211)], ev
  assert d.strobes("re") == [] and d.strobes("pop") == [] and d.strobes("err") == []
  assert all(o["miso"] == 0 for o in d.log)


def test_write_offset_fill_and_partial_discard():
  d = Drv()
  r = d.txn([0x02, 0x00, 0x11, 0x11, 0x22, 0x33, 0x44])
  ev = d.strobes("we")
  assert len(ev) == 1 and ev[0][1] == 0x0010 and ev[0][2] == 0x33221100, ev
  assert ev[0][0] == r[8 * 6 - 1] + 1
  d = Drv()
  d.txn([0x02, 0x00, 0x20, 0xAA, 0xBB, 0xCC])
  assert d.strobes("we") == []


def test_assembly_clears_after_commit():
  d = Drv()
  d.txn([0x02, 0x00, 0x30] + [0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08])
  ev = d.strobes("we")
  assert [(a, w) for _, a, w in ev] == [(0x30, 0x04030201), (0x34, 0x08070605)]


def test_fifo_write_offset1():
  d = Drv()
  d.txn([0x02, 0x70, 0x01] + [0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88])
  ev = d.strobes("we")
  assert [(a, w) for _, a, w in ev] == [(0x7000, 0x33221100), (0x7000, 0x77665544)], ev


def test_write_wrap_ffff():
  d = Drv()
  d.txn([0x02, 0xFF, 0xFE, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66])
  ev = d.strobes("we")
  assert [(a, w) for _, a, w in ev] == [(0xFFFC, 0x22110000), (0x0000, 0x66554433)], ev


def test_read_two_words():
  mem = {0x0100: 0xDDCCBBAA, 0x0104: 0x44332211}
  d = Drv(mem)
  r = d.txn([0x03, 0x01, 0x00, 0x00] + [0x5A] * 8)
  assert d.host_bytes() == [0, 0, 0, 0, 0xAA, 0xBB, 0xCC, 0xDD, 0x11, 0x22, 0x33, 0x44]
  re = d.strobes("re")
  pop = d.strobes("pop")
  assert [(t, a) for t, a, _ in re] == [(r[8 * 4 - 1] + 1, 0x0100), (r[8 * 8 - 1] + 1, 0x0104),
                                  (r[8 * 12 - 1] + 1, 0x0108)], re
  assert [(t, a) for t, a, _ in pop] == [(r[8 * 5 - 1] + 1, 0x0100), (r[8 * 9 - 1] + 1, 0x0104)]
  for o in d.log:
    assert not (o["re"] and o["pop"])


def test_read_nonzero_offset_returns_zero_until_offset0():
  mem = {0x0100: 0xDDCCBBAA, 0x0104: 0x44332211}
  d = Drv(mem)
  r = d.txn([0x03, 0x01, 0x02, 0x00] + [0] * 5)
  assert d.host_bytes() == [0, 0, 0, 0, 0, 0, 0x11, 0x22, 0x33]
  assert [a for _, a, _ in d.strobes("re")] == [0x0104]
  assert d.strobes("re")[0][0] == r[8 * 6 - 1] + 1
  assert [a for _, a, _ in d.strobes("pop")] == [0x0104]


def test_read_four_bytes_fifo_rx():
  d = Drv({0x7004: 0x04030201})
  d.txn([0x03, 0x70, 0x04, 0x00, 0, 0, 0, 0])
  assert d.host_bytes()[4:] == [1, 2, 3, 4]
  assert [a for _, a, _ in d.strobes("re")] == [0x7004, 0x7004]
  assert [a for _, a, _ in d.strobes("pop")] == [0x7004]


def test_fifo_read_repeats_word():
  d = Drv({0x7004: 0x04030201})
  d.txn([0x03, 0x70, 0x04, 0x00] + [0] * 9)
  assert d.host_bytes()[4:] == [1, 2, 3, 4, 1, 2, 3, 4, 1]
  assert [a for _, a, _ in d.strobes("pop")] == [0x7004] * 3
  assert len(d.strobes("re")) == 3


def test_read_prefetch_without_clocked_byte():
  d = Drv({0x0100: 0x1})
  d.txn([0x03, 0x01, 0x00, 0x00])
  assert [a for _, a, _ in d.strobes("re")] == [0x0100]
  assert d.strobes("pop") == []


def test_read_wrap_ffff():
  d = Drv({0xFFFC: 0x44332211, 0x0000: 0x88776655})
  d.txn([0x03, 0xFF, 0xFE, 0x00] + [0] * 4)
  assert d.host_bytes()[4:] == [0, 0, 0x55, 0x66]
  assert [a for _, a, _ in d.strobes("re")] == [0x0000]
  assert [a for _, a, _ in d.strobes("pop")] == [0x0000]


def test_status_samples_at_commit():
  def status(t):
    return (t * 7 + 3) & 0xFF

  d = Drv(status=status)
  r = d.txn([0x05, 0, 0, 0, 0])
  exp = [0] + [status(r[8 * i - 1] + 1) for i in range(1, 5)]
  assert d.host_bytes() == exp, (d.host_bytes(), exp)
  assert d.strobes("we") == [] and d.strobes("re") == [] and d.strobes("pop") == []


def test_unknown_command_once():
  d = Drv()
  r = d.txn([0x07, 0x12, 0x34, 0x56, 0x78])
  assert [t for t, _, _ in d.strobes("err")] == [r[7] + 1]
  assert d.strobes("we") == [] and all(o["miso"] == 0 for o in d.log)
  d = Drv()
  d.txn([0x82, 0x00, 0x00])
  assert len(d.strobes("err")) == 1
  d = Drv()
  d.txn([0x02, 0x00, 0x00, 0x01])
  assert d.strobes("err") == []


def test_cs_rise_mid_byte_discards():
  d = Drv()
  d.txn([0x02, 0x00, 0x00, 0xAA, 0xBB, 0xCC, 0xDD], nbits=8 * 6 + 5)
  assert d.strobes("we") == []
  d = Drv()
  d.txn([0x02, 0x00, 0x00, 0xAA, 0xBB, 0xCC, 0xDD], nbits=8 * 3 + 8 * 3 + 7)
  assert d.strobes("we") == []
  d = Drv()
  d.txn([0x07], nbits=5)
  assert d.strobes("err") == []
  d.txn([0x02, 0x00, 0x00, 1, 2, 3, 4])
  assert len(d.strobes("we")) == 1


def test_miso_zero_after_cs_high_and_hold():
  d = Drv({0x0100: 0xFFFFFFFF})
  d.txn([0x03, 0x01, 0x00, 0x00, 0, 0])
  hi = [i for i, o in enumerate(d.log) if o["miso"]]
  assert hi
  last_cs_high = max(i for i, o in enumerate(d.log) if o["cs_in"] == 0)
  assert all(d.log[i]["miso"] == 0 for i in range(last_cs_high + 3, len(d.log)))


def test_miso_changes_only_after_fall_cycle():
  d = Drv({0x0100: 0xA5A5A5A5})
  d.txn([0x03, 0x01, 0x00, 0x00, 0, 0, 0])
  for t in range(1, len(d.log)):
    if d.log[t]["miso"] != d.log[t - 1]["miso"]:
      prev = d.log[t - 1]
      assert prev["sck_in"] == 0 and d.log[t - 2]["sck_in"] == 1 or prev["cs_in"] == 1, t


def test_disarmed_after_reset_with_cs_low():
  d = Drv()
  d.cyc(0, 0, 0)
  d.cyc(0, 0, 0)
  d.m.reset()
  d.last = None
  data = [0x02, 0x00, 0x00, 1, 2, 3, 4]
  d.txn(data)
  # the txn drives cs_n low throughout and high only at its end: all bytes ignored
  assert d.strobes("we") == [] and d.strobes("err") == []
  # a following normal transaction works
  d.txn(data)
  assert len(d.strobes("we")) == 1


def test_rearm_needs_one_cs_high_cycle():
  m = Model()
  one = {"cs_n": 1, "sck": 0, "mosi": 0, "rdata": None, "status": 0}
  m.step(one)
  assert m.armed


def test_robust_cs_rise_before_commit_still_commits():
  d = Drv()
  d.cyc(1, 0, 0)
  d.cyc(0, 0, 0)
  d.cyc(0, 0, 0)
  data = [0x02, 0x00, 0x10, 0x11, 0x22, 0x33, 0x44]
  rises = []
  for k in range(8 * len(data)):
    bit = (data[k // 8] >> (7 - k % 8)) & 1
    rises.append(len(d.log))
    last = k == 8 * len(data) - 1
    for j in range(4):
      d.cyc(1 if (last and j >= 1) else 0, 1, bit)
    for j in range(4):
      d.cyc(1 if last else 0, 0, bit)
  for _ in range(5):
    d.cyc(1, 0, 0)
  ev = d.strobes("we")
  assert ev == [(rises[-1] + 1, 0x0010, 0x44332211)], ev
  assert d.log[rises[-1] + 1]["cs_in"] == 1


def test_robust_cs_in_rise_cycle_ignores_byte():
  d = Drv()
  d.cyc(1, 0, 0)
  d.cyc(0, 0, 0)
  d.cyc(0, 0, 0)
  data = [0x02, 0x00, 0x10, 0x11, 0x22, 0x33, 0x44]
  for k in range(8 * len(data)):
    bit = (data[k // 8] >> (7 - k % 8)) & 1
    last = k == 8 * len(data) - 1
    for j in range(4):
      d.cyc(1 if last else 0, 1, bit)
    for j in range(4):
      d.cyc(1 if last else 0, 0, bit)
  for _ in range(5):
    d.cyc(1, 0, 0)
  assert d.strobes("we") == []


def test_back_to_back_single_cs_high_cycle():
  d = Drv()
  data = [0x02, 0x00, 0x10, 0x11, 0x22, 0x33, 0x44]
  for rep in range(2):
    d.cyc(0, 0, 0)
    d.cyc(0, 0, 0)
    for k in range(8 * len(data)):
      bit = (data[k // 8] >> (7 - k % 8)) & 1
      for _ in range(4):
        d.cyc(0, 1, bit)
      for _ in range(4):
        d.cyc(0, 0, bit)
    d.cyc(0, 0, 0)
    d.cyc(0, 0, 0)
    d.cyc(1, 0, 0)
  assert len(d.strobes("we")) == 2


def test_rdata_must_be_driven_after_re():
  m = Model()
  m.re = 1
  m.o_addr = 0x100
  m.step({"cs_n": 1, "sck": 0, "mosi": 0, "rdata": None, "status": 0})
  try:
    m.step({"cs_n": 1, "sck": 0, "mosi": 0, "rdata": None, "status": 0})
  except AssertionError:
    return
  raise SystemExit("expected assertion for undriven bus_rdata")


def test_rdata_sampled_in_cycle_after_re_only():
  m = Model()
  m.armed = True
  m.re = 1
  m.o_addr = 0x100
  m.step({"cs_n": 1, "sck": 0, "mosi": 0, "rdata": None, "status": 0})
  m.step({"cs_n": 1, "sck": 0, "mosi": 0, "rdata": 0x12345678, "status": 0})
  assert m.rlatch == 0x12345678
  m.step({"cs_n": 1, "sck": 0, "mosi": 0, "rdata": None, "status": 0})
  assert m.rlatch == 0x12345678


def test_random_never_re_and_pop_together():
  import random
  rng = random.Random(7)
  for _ in range(60):
    mem = {a: rng.getrandbits(32) for a in range(0x7000, 0x7010, 4)}
    d = Drv(mem)
    a = rng.choice([0x7000, 0x7001, 0x7004, 0x7006, 0x7007, 0x0003])
    d.txn([0x03, a >> 8, a & 255, 0] + [0] * rng.randint(0, 12))
    for o in d.log:
      assert o["we"] + o["re"] + o["pop"] <= 1


if __name__ == "__main__":
  tests = [(n, f) for n, f in sorted(globals().items()) if n.startswith("test_")]
  for n, f in tests:
    f()
  print("test_model: %d tests passed" % len(tests))
