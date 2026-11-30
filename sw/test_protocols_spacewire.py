"""Scenarios of protocols_spacewire.py on the ISS: SpaceWire data-strobe characters, transmit and receive. The
same scenarios run on the RTL in test/test_protocols_spacewire.py. Each example assembles to the firmware the
scenarios run.

Run: cd sw && python3 -m unittest -v test_protocols_spacewire
"""

import asyncio
import os
import unittest

import asm
import protocols_spacewire as sw
from rig import IssRig

EXAMPLES = os.path.join(os.path.dirname(os.path.abspath(__file__)), "examples")
LONG = [("NULL",), ("FCT",)] + [("N", (17 * i) & 255) for i in range(16)] + [("EOP",)]


def run(scn, **kw):
  return asyncio.run(scn(IssRig(), **kw))


def ds_edges(bits):
  """Edges of D and S for a bit list, one bit per 10 clocks, written without the SpwSource model."""
  d = s = 0
  ed, es = [], []
  for k, b in enumerate(bits):
    if b == d:
      s ^= 1
      es.append((10 * k, s))
    else:
      d = b
      ed.append((10 * k, d))
  return ed, es


class TestOracles(unittest.TestCase):
  def test_null_is_esc_then_fct(self):
    self.assertEqual(sw.sw_bits([("NULL",)]), [0, 1, 1, 1, 0, 1, 0, 0])
    self.assertEqual(sw.sw_bits([("NULL",)] * 2), [0, 1, 1, 1, 0, 1, 0, 0] * 2)

  def test_data_character(self):
    # first character: the previous bits count as zero, so P = 1; data 0x01 least significant bit first
    self.assertEqual(sw.sw_bits([("N", 0x01)]), [1, 0, 1, 0, 0, 0, 0, 0, 0, 0])

  def test_parity_covers_the_previous_character(self):
    # after N 0x01 (one 1) a control character has P = 1 ^ 1 ^ 1 = 1; after EOP (bits 0 1) a data char has P = 1 ^ 1 ^ 0 = 0
    self.assertEqual(sw.sw_bits([("N", 1), ("EOP",)])[10:14], [1, 1, 0, 1])
    self.assertEqual(sw.sw_bits([("EOP",), ("N", 0)])[4:6], [0, 0])

  def test_control_codes(self):
    self.assertEqual({k: v for k, v in sw.CTRL.items()}, {"FCT": (0, 0), "EOP": (0, 1), "EEP": (1, 0), "ESC": (1, 1)})

  def test_every_character_round_trips(self):
    chars = [("N", v) for v in range(256)] + [("FCT",), ("EOP",), ("EEP",), ("NULL",)] * 3
    self.assertEqual(sw.sw_parse(sw.sw_bits(chars)), chars)

  def test_parse_rejects(self):
    bits = sw.sw_bits([("NULL",), ("N", 5), ("EOP",)])
    bad = list(bits)
    bad[8] ^= 1  # the parity bit of N 5
    self.assertEqual(sw.sw_parse(bad), [("NULL",), ("ERR", "parity")])
    self.assertEqual(sw.sw_parse(sw.sw_bits([("ESC",), ("N", 5)])), [("ERR", "escape")])
    self.assertEqual(sw.sw_parse(sw.sw_bits([("ESC",), ("EOP",)])), [("ERR", "escape")])
    self.assertEqual(sw.sw_parse(sw.sw_bits([("ESC",), ("ESC",)])), [("ERR", "escape")])

  def test_a_truncated_character_is_not_reported(self):
    self.assertEqual(sw.sw_parse(sw.sw_bits([("N", 9)])[:7]), [])

  def test_strobe_model(self):
    bits = sw.sw_bits(sw.PACKET)
    ed, es = ds_edges(bits)
    got, gaps = sw.ds_decode(ed, es)
    self.assertEqual(got, bits)
    # the clock D xor S changes in every bit period
    self.assertTrue(all(g >= 10 for g in gaps))

  def test_simultaneous_change_is_rejected(self):
    with self.assertRaises(AssertionError):
      sw.ds_decode([(10, 1)], [(10, 1)])

  def test_tx_words(self):
    self.assertEqual([sw.tx_word(c) for c in (("N", 7), ("FCT",), ("EOP",), ("EEP",), ("ESC",))],
                     [7, 0x100, 0x102, 0x101, 0x103])


class TestExamples(unittest.TestCase):
  def test_examples_assemble_to_firmware(self):
    for name, words in (("spacewire_tx.asm", sw.sw_tx_prog().words()), ("spacewire_rx.asm", sw.sw_rx_prog().words())):
      with self.subTest(name=name), open(os.path.join(EXAMPLES, name)) as f:
        self.assertEqual(asm.assemble(f.read()), words)


class TestTransmit(unittest.TestCase):
  def test_packet_with_fct_eop_eep(self):
    r = run(sw.scn_spw_tx)
    self.assertEqual(r["chars"], sw.PACKET)
    self.assertEqual(r["min_interval"], 6)

  def test_12_mbit(self):
    r = run(sw.scn_spw_tx, n=5)
    self.assertEqual((r["chars"], r["min_interval"]), (sw.PACKET, 5))

  def test_2_5_mbit(self):
    r = run(sw.scn_spw_tx, chars=[("N", 0x55), ("EOP",)], n=24)
    self.assertEqual((r["chars"], r["min_interval"]), ([("N", 0x55), ("EOP",)], 24))

  def test_every_data_value(self):
    chars = [("N", v) for v in range(0, 256, 5)] + [("EOP",)]
    self.assertEqual(run(sw.scn_spw_tx, chars=chars)["chars"], chars)


class TestReceive(unittest.TestCase):
  def test_burst_with_null_fct_data_eop(self):
    r = run(sw.scn_spw_rx)
    self.assertEqual(r["chars"], sw.BURST)

  def test_parity_error_ends_the_stream(self):
    r = run(sw.scn_spw_rx, bad_parity=(3,))
    self.assertEqual(r["chars"], sw.BURST[:3] + [("ERR", "parity")])

  def test_escape_errors(self):
    r = run(sw.scn_spw_rx, chars=[("NULL",), ("ESC",), ("N", 5), ("EOP",)])
    self.assertEqual(r["chars"], [("NULL",), ("ERR", "escape")])
    r = run(sw.scn_spw_rx, chars=[("NULL",), ("ESC",), ("EOP",), ("NULL",)])
    self.assertEqual(r["chars"], [("NULL",), ("ERR", "escape")])

  def test_eep(self):
    chars = [("NULL",), ("N", 0x3C), ("EEP",), ("NULL",)]
    self.assertEqual(run(sw.scn_spw_rx, chars=chars)["chars"], chars)

  def test_fast_and_slow_sources(self):
    for bt in (3, 4, 12):
      with self.subTest(bt=bt):
        self.assertEqual(run(sw.scn_spw_rx, bt=bt)["chars"], sw.BURST)

  def test_continuous_stream_below_1_mbit(self):
    r = run(sw.scn_spw_rx, chars=LONG, bt=80, burst=False)
    self.assertEqual(r["chars"][:len(LONG)], LONG)
    self.assertEqual(r["words"], 6)


if __name__ == "__main__":
  unittest.main()
