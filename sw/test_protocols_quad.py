"""Scenarios of protocols_quad.py on the ISS: incremental quadrature decoder (lane table plus engine counting) and
move generator. The same scenarios run on the RTL in test/test_protocols_quad.py.

Run: cd sw && python3 -m unittest -v test_protocols_quad
"""

import asyncio
import os
import random
import unittest

import asm
import disasm
import lct
import protocols_quad as pq
from rig import IssRig

EXAMPLES = os.path.join(os.path.dirname(os.path.abspath(__file__)), "examples")


def run(scn, **kw):
  return asyncio.run(scn(IssRig(), **kw))


class TestOracles(unittest.TestCase):
  def test_forward_a_leads_b(self):
    # Forward: A rises first, then B, then A falls, then B falls.
    self.assertEqual(pq.GRAY, [(0, 0), (1, 0), (1, 1), (0, 1)])
    ref = pq.quad_reference([pq.quad_state(i) for i in range(5)])
    self.assertEqual((ref["pos"], ref["dirchg"], ref["illegal"]), (2, 0, 0))  # Z latched at count 2, then 2 more

  def test_backward_and_reversal(self):
    states = [pq.quad_state(i) for i in (0, 3, 2, 3, 0, 1)]
    ref = pq.quad_reference(states)
    self.assertEqual(ref["latched"], [-2])
    self.assertEqual((ref["pos"], ref["dirchg"]), (3, 1))

  def test_double_step_is_illegal(self):
    ref = pq.quad_reference([pq.quad_state(i) for i in (0, 3, 1)])
    self.assertEqual((ref["pos"], ref["illegal"], ref["index"]), (-1, 1, 0))

  def test_index_is_gated(self):
    self.assertEqual([pq.quad_state(i)[2] for i in range(4)], [0, 0, 1, 0])

  def test_encoder_levels_hold_and_glitch(self):
    levels, ideal = pq.encoder_levels([("f", 2), ("x", 1)], tau=5, lead=3, glitches=[(4, 2, "B")])
    self.assertEqual(len(levels), 3 + 15)
    self.assertEqual(ideal, [pq.quad_state(i) for i in (0, 1, 2, 0)])
    self.assertEqual(levels[3:8], [(1, 0, 0)] * 1 + [(1, 1, 0)] * 2 + [(1, 0, 0)] * 2)

  def test_table_follows_the_definition(self):
    table = pq.quad_table()
    for s in range(4):
      prev = (s & 1, s >> 1)
      for empty in (0, 1):
        for b in (0, 1):
          for a in (0, 1):
            nxt, sym, adv, cnt, event = lct.unpack(table[lct.index(s, empty, b, a)])
            self.assertEqual(nxt, a | (b << 1))
            d = (pq.GRAY.index((a, b)) - pq.GRAY.index(prev)) % 4
            if d == 0:
              self.assertEqual((adv, cnt, event), (0, 0, 0))
            elif d == 2:
              self.assertEqual((adv, cnt, event), (0, lct.CNT_INC, 0))
            elif empty:
              self.assertEqual((adv, sym & 1, cnt, event), (1, int(d == 1), 0, 0))
            else:
              self.assertEqual((adv, cnt, event), (0, 0, 1))

  def test_programs_fit_instruction_memory(self):
    self.assertLessEqual(len(pq.quad_rx_prog()), 256)
    self.assertLessEqual(len(pq.quad_gen_prog(33)), 256)

  def test_examples_assemble_to_the_firmware(self):
    for name, words in {"quad_decoder.asm": pq.quad_rx_prog(), "quad_generator.asm": pq.quad_gen_prog(4)}.items():
      with self.subTest(name=name):
        with open(os.path.join(EXAMPLES, name)) as f:
          self.assertEqual(asm.assemble(f.read()), words)
        self.assertEqual(asm.assemble(disasm.render(words)), words)


class TestDecoder(unittest.TestCase):
  def test_reversal_in_mid_cycle(self):
    r = run(pq.scn_decode, moves=pq.MOVES_REVERSAL)["report"]
    self.assertEqual((r["pos"], r["dirchg"], r["illegal"], r["overrun"]), (-2, 3, 0, 0))

  def test_index_in_both_directions(self):
    r = run(pq.scn_decode, moves=pq.MOVES_INDEX)["report"]
    self.assertEqual(r["latched"], [2, 4, 0, -4])  # the fifth, -4, found the FIFO full
    self.assertEqual((r["index"], r["pos"], r["err"]), (5, 0, 0x40))

  def test_illegal_transitions_are_counted_and_do_not_move_the_position(self):
    r = run(pq.scn_decode, moves=pq.MOVES_ILLEGAL)["report"]
    self.assertEqual((r["illegal"], r["pos"], r["overrun"]), (3, -2, 0))

  def test_contact_bounce_shorter_than_a_sample(self):
    r = run(pq.scn_glitch)["report"]
    self.assertEqual((r["pos"], r["dirchg"]), (3, 22))
    r = run(pq.scn_glitch, widths=(2, 5))["report"]
    self.assertEqual(r["dirchg"], 14)

  def test_contact_bounce_at_every_sampling_phase(self):
    for skew in range(8):
      with self.subTest(skew=skew):
        self.assertEqual(run(pq.scn_glitch, skew=skew)["report"]["dirchg"], 22)

  def test_zero_net_move_leaves_the_position_zero(self):
    r = run(pq.scn_decode, moves=[("f", 1), ("b", 1)])["report"]
    self.assertEqual((r["pos"], r["dirchg"]), (0, 1))


class TestRate(unittest.TestCase):
  def test_exact_at_and_above_the_limit(self):
    for tau in (pq.TAU_EXACT, pq.TAU_EXACT + 1, 40):
      with self.subTest(tau=tau):
        r = run(pq.scn_rate, tau=tau)
        self.assertTrue(r["exact"] and not r["flagged"], r)

  def test_one_clock_faster_is_flagged(self):
    r = run(pq.scn_rate, tau=pq.TAU_EXACT - 1)
    self.assertFalse(r["exact"])
    self.assertTrue(r["flagged"])

  def test_constant_direction_limit(self):
    for tau, exact in ((pq.TAU_RUN, True), (pq.TAU_RUN - 1, False)):
      with self.subTest(tau=tau):
        r = run(pq.scn_rate, tau=tau, moves=[("f", 200)])
        self.assertEqual((r["exact"], r["flagged"]), (exact, not exact))

  def test_random_sequences_at_the_limit(self):
    rng = random.Random(3)
    for _ in range(25):
      moves = [(rng.choice("fb"), rng.randint(1, 4)) for _ in range(rng.randint(6, 20))]
      with self.subTest(moves=moves):
        r = run(pq.scn_rate, tau=pq.TAU_EXACT, moves=moves)
        self.assertTrue(r["exact"] and not r["flagged"])

  def test_beyond_the_limit_is_never_silent(self):
    rng = random.Random(5)
    for tau in range(1, pq.TAU_EXACT):
      for _ in range(6):
        moves = [(rng.choice("fb"), rng.randint(1, 5)) for _ in range(rng.randint(4, 14))]
        with self.subTest(tau=tau, moves=moves):
          r = run(pq.scn_rate, tau=tau, moves=moves)
          self.assertTrue(r["exact"] or r["flagged"])


class TestGenerator(unittest.TestCase):
  def test_forward_then_back(self):
    r = run(pq.scn_generate, n=10, m=7, period=4)
    self.assertEqual((r["changes"], r["final"], r["gap"]), (17, (0, 1, 0), 4))

  def test_fastest_rate_is_two_clocks_per_count(self):
    r = run(pq.scn_generate, n=9, m=9, period=2)
    self.assertEqual((r["changes"], r["final"], r["gap"]), (18, (0, 0, 0), 2))

  def test_slow_rate_with_divider(self):
    r = run(pq.scn_generate, n=3, m=1, period=33, div=2)
    self.assertEqual((r["final"], r["gap"]), ((1, 1, 1), 66))

  def test_single_counts(self):
    r = run(pq.scn_generate, n=1, m=1, period=3)
    self.assertEqual(r["final"], (0, 0, 0))

  def test_decoded_through_a_cable(self):
    r = run(pq.scn_generate, n=10, m=7, period=14, decode=True)["decoded"]
    self.assertEqual((r["pos"], r["index"], r["latched"]), (-3, 4, [2, 4, 4, -4]))
    self.assertEqual((r["dirchg"], r["illegal"], r["overrun"]), (1, 0, 0))

  def test_generator_faster_than_the_decoder_is_flagged(self):
    r = run(pq.scn_generate, n=20, m=20, period=5, decode=True, check_decode=False)
    self.assertEqual(r["changes"], 40)
    self.assertEqual(r["decoded"]["overrun"], 1)
    self.assertNotEqual(r["decoded"]["pos"], 0)


if __name__ == "__main__":
  unittest.main()
