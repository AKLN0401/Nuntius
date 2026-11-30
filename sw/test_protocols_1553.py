"""MIL-STD-1553B scenarios of protocols_1553.py on the ISS: the standard-model encoder and decoder, bus controller
transmit, and the remote terminal against a bus controller model. The same scenarios run on the RTL in
test/test_protocols_1553.py.

Run: cd sw && python3 -m unittest -v test_protocols_1553
"""

import asyncio
import os
import random
import unittest

import asm
import protocols_1553 as pm
from protocols_1553 import W, command_word as C
from rig import IssRig

EXAMPLES = os.path.join(os.path.dirname(os.path.abspath(__file__)), "examples")

EXAMPLE_FIRMWARE = {
  "m1553_bc.asm": pm.bc_prog,
  "m1553_rt_rx.asm": pm.rx_prog,
  "m1553_rt.asm": pm.rt_prog,
}


def run(scn, *a, **kw):
  return asyncio.run(scn(IssRig(), *a, **kw))


def levels_of(halves, lead=10, tail=10, scale=1):
  out = [0] * lead
  for h in halves:
    out += [h] * (pm.HALF * scale)
  return out + [0] * tail


def D(*values):
  return [W(v) for v in values]


class TestStandardModel(unittest.TestCase):
  def test_odd_parity(self):
    self.assertEqual([pm.odd_parity_bit(v) for v in (0x0000, 0x0001, 0x0003, 0x8000, 0xFFFF, 0x7FFF)],
                     [1, 0, 1, 0, 1, 0])

  def test_word_is_twenty_bit_times(self):
    self.assertEqual(len(pm.word_halves(0x1234, "C")), 40)
    self.assertEqual(pm.WORD_CLOCKS, 20 * pm.CLK_PER_BIT)

  def test_sync_shapes(self):
    self.assertEqual(pm.word_halves(0, "C")[:6], [1, 1, 1, -1, -1, -1])  # 4.3.3.5.1.1: positive then negative
    self.assertEqual(pm.word_halves(0, "D")[:6], [-1, -1, -1, 1, 1, 1])  # 4.3.3.5.2.1: negative then positive

  def test_manchester_polarity(self):
    h = pm.word_halves(0x8000, "D")[6:]
    self.assertEqual(h[:2], [1, -1])  # logic 1: positive then negative (4.3.3.2), MSB first (4.3.2)
    self.assertEqual(h[2:4], [-1, 1])  # logic 0: negative then positive

  def test_round_trip(self):
    rnd = random.Random(1553)
    for v in [0, 1, 0x8000, 0xFFFF, 0x5555, 0xAAAA] + [rnd.randrange(65536) for _ in range(50)]:
      for kind in "CD":
        w = pm.decode_word(levels_of(pm.word_halves(v, kind)), 10)
        self.assertTrue(w["valid"], (hex(v), w))
        self.assertEqual((w["kind"], w["value"]), (kind, v))
        self.assertEqual(w["mid"], 10 + 90)

  def test_command_and_status_fields(self):
    c = C(7, 1, 0b00101, 0b00011)
    self.assertEqual((c >> 11, (c >> 10) & 1, (c >> 5) & 31, c & 31), (7, 1, 5, 3))
    self.assertEqual(C(1, 0, 0, 32) & 31, 0)  # 32 words is the code 00000 (4.3.3.5.1.5)
    s = pm.status_word(7, message_error=1, broadcast=1)
    self.assertEqual(s >> 11, 7)
    self.assertEqual((s >> 10) & 1, 1)  # message error at bit time 9: the first bit after the address is bit time 9
    self.assertEqual((s >> 4) & 1, 1)  # broadcast command received at bit time 15

  def test_status_flag_positions(self):
    allflags = {name: 1 for name in pm.STATUS_BIT_TIMES}
    for name, bit_time in pm.STATUS_BIT_TIMES.items():
      self.assertEqual(pm.status_word(7, **{name: 1}), (7 << 11) | (1 << (19 - bit_time)), name)
    self.assertEqual(pm.status_word(7, **allflags), 0x3800 | 0x71F)  # bit times 12 to 14 are reserved, 0
    self.assertEqual(sorted(pm.STATUS_BIT_TIMES.values()), [9, 10, 11, 15, 16, 17, 18, 19])

  def test_decoder_rejects_corrupted_words(self):
    cases = {
      "parity": dict(bad_parity=True),
      "manchester": dict(manchester_fault=7),
      "sync": dict(bad_sync=[1, -1, 1, -1, 1, -1]),  # a data bit pattern where the sync should be: missing sync
    }
    for fault, kw in cases.items():
      with self.subTest(fault=fault):
        w = pm.decode_word(levels_of(pm.word_halves(0xBEEF, "C", **kw)), 10)
        self.assertFalse(w["valid"])
        self.assertIn(fault, w["faults"])

  def test_decoder_rejects_bad_syncs(self):
    for sync in ([1, 1, -1, -1, 1, 1], [1, 1, 1, 1, -1, -1], [1, 1, 1, -1, -1, 1], [-1, 1, 1, 1, -1, -1],
                 [1, 1, 1, 1, 1, 1]):
      w = pm.decode_word(levels_of(pm.word_halves(0x1234, "C", bad_sync=sync)), 10)
      self.assertFalse(w["valid"], sync)
      self.assertIn("sync", w["faults"])

  def test_decoder_rejects_zero_inside_word(self):
    lv = levels_of(pm.word_halves(0x1234, "D"))
    lv[10 + 700:10 + 730] = [0] * 30
    w = pm.decode_word(lv, 10)
    self.assertFalse(w["valid"])

  def test_decoder_rejects_edges_off_the_grid(self):
    lv = levels_of(pm.word_halves(0x0000, "C"))
    i = next(k for k in range(10 + 400, len(lv)) if lv[k] != lv[k - 1])
    lv[i - 5:i] = [lv[i]] * 5  # a zero crossing 5 clocks early (83 ns), beyond the 25 ns of 4.5.2.1.1.2
    w = pm.decode_word(lv, 10)
    self.assertIn("crossing off grid", w["faults"])
    self.assertFalse(w["valid"])

  def test_decoder_accepts_the_transmitter_tolerance(self):
    lv = levels_of(pm.word_halves(0x0F0F, "D"))
    i = next(k for k in range(10 + 400, len(lv)) if lv[k] != lv[k - 1])
    lv[i - 1:i] = [lv[i]]  # 1 clock = 16.7 ns early, inside 25 ns
    self.assertTrue(pm.decode_word(lv, 10)["valid"])

  def test_decoder_rejects_truncated_word(self):
    lv = levels_of(pm.word_halves(0x1234, "C"))[:600]
    self.assertEqual(pm.decode_word(lv, 10)["faults"], ["truncated"])

  def test_stream_contiguous_words_and_gap(self):
    halves = pm.word_halves(1, "C") + pm.word_halves(2, "D") + [0] * 0
    lv = levels_of(halves, lead=50, tail=0) + [0] * 300 + levels_of(pm.word_halves(3, "C"), lead=0, tail=20)
    ws = pm.decode_stream(lv)
    self.assertEqual([(w["kind"], w["value"]) for w in ws], [("C", 1), ("D", 2), ("C", 3)])
    self.assertEqual(ws[1]["ts"], ws[0]["ts"] + pm.WORD_CLOCKS)
    self.assertTrue(all(w["valid"] for w in ws))

  def test_response_time_measurement(self):
    lv = levels_of(pm.word_halves(C(7, 0, 1, 1), "C"), lead=0, tail=0) + [0] * 300
    lv += levels_of(pm.word_halves(0x3800, "C"), lead=0, tail=10)
    cmd, status = pm.decode_stream(lv)
    # command ends at 1200; status starts at 1500, its sync mid crossing at 1590; parity mid crossing at 1170
    self.assertEqual(pm.response_time(cmd, status), 1590 - 1170)

  def test_limits_in_clocks(self):
    self.assertEqual((pm.RESPONSE_MIN, pm.RESPONSE_MAX, pm.GAP_MIN, pm.NO_RESPONSE_TIMEOUT), (240, 720, 240, 840))


class TestFirmware(unittest.TestCase):
  def test_examples_assemble_to_firmware(self):
    for name, make in EXAMPLE_FIRMWARE.items():
      with self.subTest(name=name):
        with open(os.path.join(EXAMPLES, name)) as f:
          self.assertEqual(asm.assemble(f.read()), make())

  def test_fits_instruction_memory(self):
    for name, make in EXAMPLE_FIRMWARE.items():
      self.assertLessEqual(len(make()), 256, name)

  def test_tables_fit_eight_states(self):
    for table in (pm.tx_table(), pm.rx_table()):
      self.assertTrue(all(table[i] == 0 for i in range(64, 128)))


class TestBusController(unittest.TestCase):
  def test_command_and_two_data_words(self):
    r = run(pm.scn_m1553_bc, [[(C(5, 0, 1, 2), "C"), (0x1234, "D"), (0xFFFF, "D")]])
    self.assertEqual(r["words"], [("C", C(5, 0, 1, 2)), ("D", 0x1234), ("D", 0xFFFF)])

  def test_parity_over_data_patterns(self):
    values = [0x0000, 0x0001, 0x8000, 0xFFFF, 0x5555, 0xAAAA, 0x7FFF, 0x00FF, 0xFF00, 0x0F0F]
    run(pm.scn_m1553_bc, [[(C(3, 0, 2, len(values)), "C")] + [(v, "D") for v in values]])

  def test_messages_with_gaps(self):
    run(pm.scn_m1553_bc, [[(C(5, 1, 1, 1), "C")], [(C(6, 0, 1, 1), "C"), (0xA5A5, "D")], [(C(31, 0, 1, 1), "C"),
                                                                                         (0x5A5A, "D")]])

  def test_default_gap_is_six_microseconds(self):
    r = run(pm.scn_m1553_bc, [[(C(5, 1, 1, 1), "C")], [(C(6, 0, 1, 1), "C"), (0xA5A5, "D")], [(C(5, 1, 1, 1), "C")]])
    self.assertEqual(r["gaps"], [360] * 2)  # 4.3.3.7 asks for at least 240 clocks

  def test_no_response_timeout(self):
    msgs = [[(C(7, 0, 1, 1), "C"), (5, "D")], [(C(7, 1, 1, 1), "C")], [(C(31, 0, 1, 1), "C"), (9, "D")],
            [(C(7, 1, 1, 1), "C")], [(C(8, 0, 1, 1), "C"), (1, "D")]]
    r = run(pm.scn_m1553_bc_status, msgs, [False, True, None, False, True])
    self.assertEqual(r["records"], [0, 1, 0, 1])
    silent = [r["gaps"][0], r["gaps"][3]]
    self.assertTrue(all(pm.NO_RESPONSE_TIMEOUT <= g <= pm.NO_RESPONSE_TIMEOUT + 60 for g in silent), silent)

  def test_status_at_the_response_time_limits_is_not_a_timeout(self):
    for response in (pm.RESPONSE_MIN, pm.RESPONSE_MAX):
      msgs = [[(C(7, 0, 1, 1), "C"), (5, "D")], [(C(7, 1, 1, 1), "C")]]
      r = run(pm.scn_m1553_bc_status, msgs, [True, True], response=response)
      self.assertEqual(r["records"], [1, 1], response)

  def test_thirty_two_data_words(self):
    run(pm.scn_m1553_bc, [[(C(9, 0, 4, 0), "C")] + [((i * 0x1111 + i) & 0xFFFF, "D") for i in range(32)]])

  def test_random_messages(self):
    rnd = random.Random(7)
    msgs = []
    for _ in range(4):
      n = rnd.randrange(1, 6)
      msgs.append([(C(rnd.randrange(31), 0, rnd.randrange(32), n), "C")] + [(rnd.randrange(65536), "D")
                                                                           for _ in range(n)])
    run(pm.scn_m1553_bc, msgs)


class TestRemoteTerminal(unittest.TestCase):
  def rt(self, name, messages, **kw):
    with self.subTest(case=name):
      return run(pm.scn_m1553_rt, messages, **kw)

  def test_receive_commands_get_a_status_word(self):
    r = self.rt("one word", [dict(words=[W(C(7, 0, 1, 1), "C")] + D(0x5555))])
    self.assertEqual(r["responses"], [[("C", pm.status_word(7))]])
    self.rt("thirty-two words", [dict(words=[W(C(7, 0, 1, 0), "C")] + D(*range(32)))])
    self.rt("other subaddress", [dict(words=[W(C(7, 0, 31, 3), "C")] + D(1, 2, 3))])

  def test_transmit_commands_get_status_and_data(self):
    r = self.rt("one", [dict(words=[W(C(7, 1, 3, 1), "C")])], tx_values=[0xFFFF])
    self.assertEqual(r["responses"], [[("C", pm.status_word(7)), ("D", 0xFFFF)]])
    self.rt("five", [dict(words=[W(C(7, 1, 3, 5), "C")])], tx_values=[0, 1, 2, 0x8000, 0xFFFF])

  def test_thirty_two_word_transmit(self):
    vals = [(i * 0x0101) & 0xFFFF for i in range(32)]
    r = run(pm.scn_m1553_rt, [dict(words=[W(C(7, 1, 2, 0), "C")], gap=40500)], tx_values=vals)
    self.assertEqual(len(r["responses"][0]), 33)

  def test_other_addresses_and_broadcast_are_not_answered(self):
    r = self.rt("other address", [dict(words=[W(C(8, 0, 1, 2), "C")] + D(1, 2))])
    self.assertEqual(r["responses"], [[]])
    self.rt("broadcast", [dict(words=[W(C(31, 0, 1, 2), "C")] + D(1, 2))])
    self.rt("broadcast transmit is not valid", [dict(words=[W(C(31, 1, 1, 1), "C")])])
    self.rt("other address transmit", [dict(words=[W(C(9, 1, 1, 2), "C")])], tx_values=[])

  def test_invalid_words_suppress_the_status_word(self):
    cases = {
      "bad parity in data": [W(C(7, 0, 1, 2), "C"), W(1), W(2, bad_parity=True)],
      "bad parity in command": [W(C(7, 0, 1, 1), "C", bad_parity=True), W(1)],
      "manchester error": [W(C(7, 0, 1, 2), "C"), W(1, manchester_fault=5), W(2)],
      "manchester error in command": [W(C(7, 0, 1, 1), "C", manchester_fault=12), W(2)],
      "bad data sync": [W(C(7, 0, 1, 2), "C"), W(1, bad_sync=[1, 1, -1, -1, 1, 1]), W(2)],
      "bad command sync": [W(C(7, 0, 1, 2), "C", bad_sync=[1, -1, 1, -1, 1, -1]), W(2), W(3)],
      "data sync on the command": [W(C(7, 0, 1, 1), "D"), W(2)],
      "command sync on a data word": [W(C(7, 0, 1, 1), "C"), W(2, "C")],
      "too few words": [W(C(7, 0, 1, 3), "C")] + D(1, 2),
      "too many words": [W(C(7, 0, 1, 1), "C")] + D(1, 2),
      "words after a transmit command": [W(C(7, 1, 3, 1), "C")] + D(1),
    }
    for name, words in cases.items():
      r = self.rt(name, [dict(words=words)], tx_values=[5])
      self.assertEqual(r["responses"], [[]], name)

  def test_summary_reports_the_message_class(self):
    r = self.rt("count", [dict(words=[W(C(7, 0, 1, 3), "C")] + D(1, 2))])
    self.assertEqual(r["records"][-1], (1 << 31) | (pm.MODE_COUNT << 8) | 1)
    r = self.rt("error", [dict(words=[W(C(7, 0, 1, 2), "C"), W(1), W(2, bad_parity=True)])])
    self.assertEqual(r["records"][-1], (1 << 31) | (pm.MODE_ERROR << 8) | 1)
    self.assertEqual(pm.token_fields(r["records"][-3])[0], 0x10 | 3 << 1)  # data word, lane OK, parity 0

  def test_clock_offsets_and_comparator_dead_band(self):
    words = [W(C(7, 0, 1, 4), "C")] + D(0xA5A5, 0x5A5A, 0x0000, 0xFFFF)
    for ppm in (-1000, 0, 1000):
      for dead in (0.0, 2.0, 4.0):
        self.rt("ppm %d dead %g" % (ppm, dead), [dict(words=words)], ppm=ppm, dead=dead)

  def test_bus_phase(self):
    for lead in range(300, 330, 3):
      self.rt("lead %d" % lead, [dict(words=[W(C(7, 0, 1, 2), "C")] + D(0x1234, 0x4321))], lead=lead)

  def test_minimum_intermessage_gap(self):
    msgs = [dict(words=[W(C(9, 0, 1, 2), "C")] + D(1, 2), gap=120),
            dict(words=[W(C(31, 0, 1, 1), "C")] + D(3), gap=120),
            dict(words=[W(C(9, 1, 1, 1), "C")], gap=120),
            dict(words=[W(C(7, 0, 1, 1), "C")] + D(5))]
    r = self.rt("gap 4 us", msgs)
    self.assertEqual(r["responses"], [[], [], [], [("C", pm.status_word(7))]])

  def test_back_to_back_with_responses(self):
    msgs = [dict(words=[W(C(7, 0, 1, 2), "C")] + D(1, 2), gap=2000),
            dict(words=[W(C(7, 1, 1, 2), "C")], gap=4400),
            dict(words=[W(C(7, 0, 1, 1), "C")] + D(3))]
    r = self.rt("three messages", msgs, tx_values=[9, 8])
    self.assertEqual([len(x) for x in r["responses"]], [1, 3, 1])

  def test_after_an_error_the_next_message_is_received(self):
    msgs = [dict(words=[W(C(7, 0, 1, 2), "C"), W(1, manchester_fault=3), W(2)], gap=2000),
            dict(words=[W(C(7, 0, 1, 1), "C", bad_sync=[-1, -1, -1, -1, 1, 1]), W(2)], gap=2000),
            dict(words=[W(C(7, 0, 1, 1), "C")] + D(3))]
    r = self.rt("recovery", msgs)
    self.assertEqual(r["responses"], [[], [], [("C", pm.status_word(7))]])

  def test_response_time_window(self):
    self.rt("window", [dict(words=[W(C(7, 0, 1, 1), "C")] + D(1))])
    lo, hi = pm.RESPONSE_MIN, pm.RESPONSE_MAX
    self.assertEqual(len(pm.MEASURED["response_clocks"]), 1)
    self.assertTrue(all(lo < t < hi for t in pm.MEASURED["response_clocks"]))

  def test_status_flags_at_standard_bit_positions(self):
    names = sorted(pm.STATUS_BIT_TIMES, key=pm.STATUS_BIT_TIMES.get)
    msgs = [dict(words=[W(C(7, 0, 1, 1), "C")] + D(0x5555), gap=2500), dict(words=[W(C(7, 1, 1, 1), "C")])]
    for run_bit in range(4):
      flags = {n: 1 for i, n in enumerate(names) if (i + 1) >> run_bit & 1}
      word = (7 << 11) | sum(1 << (19 - pm.STATUS_BIT_TIMES[n]) for n in flags)
      r = run(pm.scn_m1553_rt, msgs, tx_values=[0x1234], flags=flags)
      self.assertEqual(r["responses"], [[("C", word)], [("C", word), ("D", 0x1234)]], flags)

  def test_other_terminal_address(self):
    r = self.rt("rt 21", [dict(words=[W(C(21, 0, 1, 1), "C")] + D(1))], rt=21)
    self.assertEqual(r["responses"], [[("C", pm.status_word(21))]])

  def test_random_traffic(self):
    rnd = random.Random(1978)
    for k in range(6):
      msgs = []
      for _ in range(3):
        n = rnd.randrange(1, 5)
        addr = rnd.choice([7, 7, 8, 31])
        words = [W(C(addr, 0, rnd.randrange(32), n), "C")] + D(*[rnd.randrange(65536) for _ in range(n)])
        fault = rnd.choice([None, None, "parity", "manchester", "short"])
        if fault == "parity":
          words[rnd.randrange(1, len(words))]["bad_parity"] = True
        elif fault == "manchester":
          words[rnd.randrange(len(words))]["manchester_fault"] = rnd.randrange(17)
        elif fault == "short":
          words.pop()
        msgs.append(dict(words=words, gap=2500))
      self.rt("random %d" % k, msgs)


if __name__ == "__main__":
  unittest.main()
