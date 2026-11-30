"""Scenarios of protocols_dcc.py on the ISS: NMRA DCC command station transmit (engine 0) and decoder receive
(engine 1). The checks come from NMRA S-9.1 (table 2.1), S-9.2 and S-9.2.1. The same scenarios run on the RTL in
test/test_protocols_dcc.py.

Run: cd sw && python3 -m unittest -v test_protocols_dcc
"""

import asyncio
import os
import unittest

import asm
import disasm
import protocols_dcc as pd
from rig import IssRig

EXAMPLES = os.path.join(os.path.dirname(os.path.abspath(__file__)), "examples")

EXAMPLE_FIRMWARE = {
  "dcc_tx.asm": pd.dcc_tx_prog,
  "dcc_rx.asm": pd.dcc_rx_prog,
}


def run(scn, *a, **kw):
  return asyncio.run(scn(IssRig(), *a, **kw))


def item(data, **kw):
  return dict(data=pd.with_edc(data), **kw)


def rx(items, address=3, long_address=False):
  return run(pd.scn_rx_packets, items, address, long_address)["words"]


MATCH3 = (pd.RX_STATUS_MATCH << 28) | 3
LONG1234 = 0xC4D2
SPEED3 = pd.speed_baseline(3, True, 1, 0b0101)


class TestStandardModel(unittest.TestCase):
  def test_edc_is_xor(self):
    self.assertEqual(pd.edc([0xFF, 0x00]), 0xFF)
    self.assertEqual(pd.edc([0x03, 0x65]), 0x66)

  def test_idle_packet_bits(self):
    bits = pd.packet_bits(pd.IDLE + [0xFF], preamble=14)
    self.assertEqual(bits[:14], [1] * 14)
    self.assertEqual(bits[14:], [0] + [1] * 8 + [0] + [0] * 8 + [0] + [1] * 8 + [1])

  def test_address_bytes(self):
    self.assertEqual(pd.addr_bytes(3), [3])
    self.assertEqual(pd.addr_bytes(127), [127])
    self.assertEqual(pd.addr_bytes(192), [0xC0, 0xC0])
    self.assertEqual(pd.addr_bytes(10239), [0xE7, 0xFF])

  def test_packet_formats(self):
    self.assertEqual(pd.speed_baseline(3, True, 1, 5), [3, 0b01110101])
    self.assertEqual(pd.speed_baseline(3, False, 0, 2), [3, 0b01000010])
    self.assertEqual(pd.speed_128(3, True, 0x55), [3, 0x3F, 0xD5])
    self.assertEqual(pd.function_group_1(4, 1, 0b1010), [4, 0b10011010])
    self.assertEqual(pd.function_group_2(5, True, 6), [5, 0b10110110])
    self.assertEqual(pd.function_group_2(5, False, 6), [5, 0b10100110])

  def test_parse_packet(self):
    p = pd.parse_packet(pd.with_edc(pd.speed_128(1234, False, 0x7F)))
    self.assertEqual((p["address"], p["kind"], p["forward"], p["step"], p["edc_ok"]), (1234, "speed128", False, 127, True))
    self.assertEqual(pd.parse_packet(pd.with_edc(pd.RESET))["kind"], "reset")
    self.assertEqual(pd.parse_packet([0xFF, 0x00, 0xFF])["kind"], "idle")
    self.assertFalse(pd.parse_packet([3, 0x75, 0x00])["edc_ok"])

  def test_ref_decoder_limits(self):
    h = pd.rx_stream([item(SPEED3)])
    self.assertEqual(pd.ref_decoder(h, 3), [(3 << 16) | (0x75 << 8) | 0x76, MATCH3])
    self.assertEqual(pd.ref_decoder(h, 4), [])


class TestTransmit(unittest.TestCase):
  def check(self, slots):
    r = run(pd.scn_tx, slots)
    self.assertEqual(r["one_half_clocks"], [58 * 60])
    self.assertEqual(r["zero_half_clocks"], [100 * 60])
    return r

  def test_speed_baseline(self):
    r = self.check(pd.TX_BASELINE)
    kinds = [(p[3]["kind"], p[3]["address"]) for p in r["packets"]]
    self.assertEqual(kinds, [("reset", "broadcast"), ("speed", 3), ("speed", 127)])
    self.assertEqual(r["packets"][1][1], (3, 0x75, 3 ^ 0x75))
    self.assertTrue(all(p[2] >= 14 for p in r["packets"]))

  def test_idle_between_slots(self):
    self.assertEqual(self.check(pd.TX_BASELINE)["count"], 5)

  def test_extended(self):
    r = self.check(pd.TX_EXTENDED)
    parsed = [p[3] for p in r["packets"]]
    self.assertEqual([p["kind"] for p in parsed], ["speed128", "f1", "f5_8", "speed128"])
    self.assertEqual([p["address"] for p in parsed], [3, 4, 5, 1234])
    self.assertEqual(parsed[0]["step"], 0x55)
    self.assertEqual(parsed[3]["step"], 0x7F)
    self.assertEqual(len(r["packets"][3][1]), 5)  # two address bytes, two data bytes, error byte

  def test_short_and_long_address(self):
    r = self.check((("short", pd.speed_baseline(127, True, 0, 1), False), ("long", pd.speed_baseline(10239, True, 0, 1), False)))
    self.assertEqual([p[3]["address"] for p in r["packets"]], [127, 10239])

  def test_bad_error_byte_and_spacing(self):
    r = self.check(pd.TX_STREAM)
    self.assertEqual([p[3]["edc_ok"] for p in r["packets"]], [True, True, False])
    self.assertEqual(r["count"], 5)  # three packets, the empty slot's idle packet, idle fill after the last slot

  def test_idle_only(self):
    r = self.check((None, None))
    self.assertEqual(r["packets"], [])


class TestReceive(unittest.TestCase):
  def test_packet_set(self):
    w = rx(pd.RX_ITEMS)
    self.assertEqual([x >> 28 for x in w], [0, 1, 0, 2, 0, 1, 0, 1])
    self.assertEqual(w, [(3 << 16) | (0x75 << 8) | 0x76, MATCH3, 0, (2 << 28) | 3, 0x033F5569, (1 << 28) | 4,
                         0x039F9C, MATCH3])

  def test_accepts_short_address_baseline(self):
    self.assertEqual(rx([item(SPEED3)]), [(3 << 16) | (0x75 << 8) | (3 ^ 0x75), MATCH3])

  def test_broadcast_reset(self):
    w = rx([item(pd.RESET)])
    self.assertEqual(w[-1], (pd.RX_STATUS_BROADCAST << 28) | 3)

  def test_four_byte_packet(self):
    w = rx([item(pd.speed_128(3, True, 0x40))])
    self.assertEqual(w, [0x033FC0 << 8 | (3 ^ 0x3F ^ 0xC0), (pd.RX_STATUS_MATCH << 28) | 4])

  def test_long_address(self):
    d = pd.speed_baseline(1234, True, 1, 0b0101)
    w = rx([item(d)], address=LONG1234, long_address=True)
    self.assertEqual(w[-1], (pd.RX_STATUS_MATCH << 28) | 4)
    self.assertEqual(len(w), 2)
    self.assertEqual(rx([item(d)], address=LONG1234 + 1, long_address=True), [])

  def test_packet_over_four_bytes_reported(self):
    w = rx([item(pd.speed_128(1234, True, 0x20))], address=LONG1234, long_address=True)
    self.assertEqual(w, [(pd.RX_STATUS_LONG << 28) | 4])

  def test_other_address_ignored(self):
    self.assertEqual(rx([item(pd.speed_baseline(5, True, 1, 1))]), [])

  def test_idle_ignored(self):
    self.assertEqual(rx([item(pd.IDLE)]), [])

  def test_stretched_zero(self):
    w = rx([item(SPEED3, edits={14: (100, 1000)}), item(SPEED3, edits={15: (9000, 9000), 24: (95, 95)})])
    self.assertEqual([x >> 28 for x in w], [0, 1, 0, 1])

  def test_ten_preamble_bits_accepted(self):
    self.assertEqual(len(rx([item(SPEED3, preamble=10)])), 2)

  def test_nine_preamble_bits_rejected(self):
    self.assertEqual(rx([item(SPEED3, preamble=9)]), [])

  def test_bad_error_byte(self):
    d = pd.with_edc(SPEED3)
    d[-1] ^= 0x10
    w = rx([dict(data=d)])
    self.assertEqual(w, [(pd.RX_STATUS_EDC << 28) | 3])

  def test_one_bit_limits(self):
    r = run(pd.scn_rx_tolerance)
    self.assertEqual(r["rejects"], 4)
    self.assertEqual(len([x for x in r["words"] if x >> 28 == pd.RX_STATUS_MATCH]), 3)

  def test_zero_bit_limits(self):
    w = rx([item(SPEED3, zero=(90.5, 90.5)), item(SPEED3, zero=(10000, 10000))])
    self.assertEqual([x >> 28 for x in w], [0, 1, 0, 1])
    self.assertEqual(w[0], (3 << 16) | (0x75 << 8) | (3 ^ 0x75))

  def test_out_of_tolerance_halves(self):
    for v in (51, 65, 75, 88):
      with self.subTest(v=v):
        self.assertEqual(run(pd.rx_rejects, [v]), 1)

  def test_negative_set(self):
    w = run(pd.scn_rx_negative)["words"]
    self.assertEqual([x >> 28 for x in w].count(pd.RX_STATUS_EDC), 1)
    self.assertEqual([x >> 28 for x in w].count(pd.RX_STATUS_TIMING), 3)
    self.assertEqual([x >> 28 for x in w].count(pd.RX_STATUS_MATCH), 2)


class TestLoopback(unittest.TestCase):
  def test_tx_to_rx(self):
    r = run(pd.scn_loopback)
    self.assertEqual(r["words"], [(3 << 16) | (0x75 << 8) | 0x76, MATCH3, (pd.RX_STATUS_EDC << 28) | 3])
    self.assertEqual(len(r["tx"]["packets"]), 3)


class TestExamples(unittest.TestCase):
  def test_examples_match_firmware(self):
    for name, make in EXAMPLE_FIRMWARE.items():
      with self.subTest(name=name):
        with open(os.path.join(EXAMPLES, name)) as f:
          self.assertEqual(asm.assemble(f.read()), make())

  def test_fits_instruction_memory(self):
    for name, make in EXAMPLE_FIRMWARE.items():
      self.assertLessEqual(len(make()), 256, name)


if __name__ == "__main__":
  unittest.main()
