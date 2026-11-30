"""Standalone tests of the JTAG TAP model against IEEE 1149.1 behaviour.

Run: cd sw && python3 -m unittest -v interop.test_tap
"""

import random
import unittest

from interop import tap as T


class Driver:
  def __init__(self, chain):
    self.chain = chain
    self.tdo_log = []

  def clock(self, tms, tdi=0):
    self.chain.pins(0, tms, tdi)
    self.chain.pins(1, tms, tdi)
    tdo_before = self.chain.tdo  # value held through the high phase, set at the previous falling edge
    self.chain.pins(0, tms, tdi)
    return tdo_before

  def tms_path(self, bits):
    for b in bits:
      self.clock(b)

  def reset(self):
    self.tms_path([1] * 5 + [0])

  def shift(self, nbits, value=0):
    out = 0
    for i in range(nbits):
      last = i == nbits - 1
      out |= self.clock(int(last), (value >> i) & 1) << i
    return out


class TestController(unittest.TestCase):
  def test_table_is_complete(self):
    self.assertEqual(len(T.STATES), 16)
    for table in (T.TMS_LOW, T.TMS_HIGH):
      self.assertEqual(sorted(table), sorted(T.STATES))
      self.assertTrue(set(table.values()) <= set(T.STATES))

  def test_five_ones_reach_reset_from_every_state(self):
    for s in T.STATES:
      st = s
      for _ in range(5):
        st = T.next_state(st, 1)
      self.assertEqual(st, "TLR", s)

  def test_standard_paths(self):
    def walk(bits):
      st = "TLR"
      for b in bits:
        st = T.next_state(st, b)
      return st
    self.assertEqual(walk([0, 1, 0, 0]), "SHDR")
    self.assertEqual(walk([0, 1, 1, 0, 0]), "SHIR")
    self.assertEqual(walk([0, 1, 0, 0, 1, 0, 1]), "EX2DR")
    self.assertEqual(walk([0, 1, 1, 0, 1, 1]), "UPIR")

  def test_every_state_has_one_exit_to_reset_only_via_selir(self):
    into_tlr = [(s, b) for s in T.STATES for b in (0, 1) if T.next_state(s, b) == "TLR" and s != "TLR"]
    self.assertEqual(into_tlr, [("SELIR", 1)])


class TestChain(unittest.TestCase):
  def setUp(self):
    self.chain = T.nuntius_chain()
    self.d = Driver(self.chain)

  def idle_to_shift_ir(self):
    self.d.tms_path([1, 1, 0, 0])

  def idle_to_shift_dr(self):
    self.d.tms_path([1, 0, 0])

  def test_idcode_after_reset(self):
    self.d.reset()
    self.idle_to_shift_dr()
    bits = self.d.shift(64)
    self.assertEqual(bits & 0xFFFFFFFF, T.IDCODE_B)
    self.assertEqual(bits >> 32, T.IDCODE_A)

  def test_idcode_bit0_is_one(self):
    self.assertEqual(T.IDCODE_A & 1, 1)
    self.assertEqual(T.IDCODE_B & 1, 1)

  def test_ir_capture_ends_in_01(self):
    self.d.reset()
    self.idle_to_shift_ir()
    bits = self.d.shift(9, 0)
    self.assertEqual(bits & 0b11111, 0b00001)
    self.assertEqual(bits >> 5 & 0b1111, 0b0001)

  def test_bypass_delays_by_chain_length(self):
    self.d.reset()
    self.idle_to_shift_ir()
    self.d.shift(9, (0b1111 << 5) | 0b11111)  # the first bits sent end in B, the TDO-side tap
    self.d.tms_path([1, 0, 1, 0, 0])
    pattern = 0b10110010
    bits = self.d.shift(12, pattern)
    self.assertEqual(bits, pattern << 2)

  def test_unknown_instruction_acts_as_bypass(self):
    self.d.reset()
    self.idle_to_shift_ir()
    self.d.shift(9, (0b0101 << 5) | 0b01010)
    self.d.tms_path([1, 0, 1, 0, 0])
    self.assertEqual(self.d.shift(6, 0b101101), (0b101101 << 2) & 0b111111)

  def test_select_idcode_on_one_tap(self):
    self.d.reset()
    self.idle_to_shift_ir()
    self.d.shift(9, (T.IDCODE_IR_A << 5) | 0b11111)  # A: IDCODE, B: BYPASS
    self.d.tms_path([1, 0, 1, 0, 0])
    bits = self.d.shift(33)
    self.assertEqual(bits >> 1, T.IDCODE_A)  # one bypass bit (B) precedes it

  def test_tdo_changes_only_on_falling_edge(self):
    self.d.reset()
    self.idle_to_shift_dr()
    c = self.chain
    c.pins(0, 0, 0)
    seen = c.tdo
    c.pins(1, 0, 1)
    self.assertEqual(c.tdo, seen)

  def test_ir_instruction_takes_effect_at_update_only(self):
    self.d.reset()
    self.idle_to_shift_ir()
    self.d.shift(9, (0b1111 << 5) | 0b11111)
    self.assertEqual(self.chain.taps[0].ir, T.IDCODE_IR_A)
    self.d.tms_path([1])
    self.assertEqual(self.chain.taps[0].ir, 0b1111)

  def test_power_up_is_not_reset_state(self):
    self.assertNotEqual(self.chain.taps[0].state, "TLR")
    self.assertEqual(self.chain.taps[0].ir, 0b1111)

  def test_random_tms_always_recovers_with_reset(self):
    rng = random.Random(1)
    for _ in range(20):
      for _ in range(rng.randrange(1, 60)):
        self.d.clock(rng.randrange(2), rng.randrange(2))
      self.d.reset()
      self.idle_to_shift_dr()
      self.assertEqual(self.d.shift(64) & 0xFFFFFFFF, T.IDCODE_B)


if __name__ == "__main__":
  unittest.main()
