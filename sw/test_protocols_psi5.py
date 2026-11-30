"""Scenarios of protocols_psi5.py on the ISS: PSI5 sensor transmitter (asynchronous and sync mode) and ECU
receiver. The same scenarios run on the RTL in test/test_protocols_psi5.py. Each example assembles to the firmware
the scenarios run.

Run: cd sw && python3 -m unittest -v test_protocols_psi5
"""

import asyncio
import os
import unittest

import asm
import protocols_psi5 as ps
from rig import IssRig

EXAMPLES = os.path.join(os.path.dirname(os.path.abspath(__file__)), "examples")


def run(scn, **kw):
  return asyncio.run(scn(IssRig(), **kw))


def crc3_by_division(bits):
  """Remainder of (preset 111 shifted past the message) xor (message shifted by 3) modulo x^3 + x + 1, the first bit
  being the highest power: the CRC register of the description computed with polynomial arithmetic."""
  m = int("".join(map(str, bits)), 2)
  v = (m << 3) ^ (7 << len(bits))
  for i in range(v.bit_length() - 1, 2, -1):
    if v >> i & 1:
      v ^= 0b1011 << (i - 3)
  return v


class TestOracles(unittest.TestCase):
  def test_crc3_matches_polynomial_division(self):
    for data in (0, 1, 0x2A5, 0x3FF, 0x155, 0x200):
      bits = [(data >> i) & 1 for i in range(10)]
      crc = crc3_by_division(bits)
      self.assertEqual(ps.psi5_check_bits(data, 10, "crc3"), [(crc >> 2) & 1, (crc >> 1) & 1, crc & 1])

  def test_crc3_of_zero_data(self):
    # register 111 through ten zero bits: 5 1 2 4 3 6 7 5 1 2 (stepped by hand)
    self.assertEqual(crc3_by_division([0] * 10), 2)
    self.assertEqual(ps.psi5_check_bits(0, 10, "crc3"), [0, 1, 0])

  def test_parity_is_even(self):
    self.assertEqual(ps.psi5_check_bits(0b111, 10, "parity"), [1])
    self.assertEqual(ps.psi5_check_bits(0b11, 10, "parity"), [0])

  def test_frame_layout(self):
    bits = ps.psi5_frame_bits(0x001, 10, "parity")
    self.assertEqual(bits, [0, 0, 1] + [0] * 9 + [1])
    self.assertEqual(len(ps.psi5_frame_bits(0, 16, "crc3")), 21)
    self.assertEqual(len(ps.psi5_frame_bits(0, 20, "crc3")), 25)

  def test_decode_rejects(self):
    good = ps.psi5_frame_bits(0x2A5, 10, "crc3")
    self.assertEqual(ps.psi5_decode_bits(good, 10, "crc3"), {"status": "ok", "data": 0x2A5})
    self.assertEqual(ps.psi5_decode_bits(good[:-1], 10, "crc3"), {"status": "length_error", "length": 14})
    self.assertEqual(ps.psi5_decode_bits([0, 1] + good[2:], 10, "crc3")["status"], "bad_start")
    self.assertEqual(ps.psi5_decode_bits(ps.psi5_frame_bits(0x2A5, 10, "crc3", bad_check=True), 10, "crc3")["status"],
                     "bad_check")
    flipped = good[:5] + [1 - good[5]] + good[6:]
    self.assertEqual(ps.psi5_decode_bits(flipped, 10, "crc3")["status"], "bad_check")

  def test_every_single_bit_error_is_caught(self):
    for check in ("crc3", "parity"):
      good = ps.psi5_frame_bits(0x13C, 10, check)
      for i in range(2, len(good)):
        bad = good[:i] + [1 - good[i]] + good[i + 1:]
        self.assertEqual(ps.psi5_decode_bits(bad, 10, check)["status"], "bad_check")

  def test_manchester_levels(self):
    self.assertEqual(ps.psi5_levels([0, 1]), [1, 0, 0, 1])

  def test_line_decoder_flags_a_violation(self):
    b = 480
    edges = [(1000, 1), (1240, 0), (1480, 0)]  # bit 0 is high-low; bit 1 is low-low: not Manchester
    self.assertEqual(ps.decode_line(edges, b, 2), [(1000, None)])

  def test_slot_windows(self):
    us = ps.CLK_PER_US
    self.assertEqual(ps.slot_of(40 * us), (0, True))
    self.assertEqual(ps.slot_of(290 * us), (1, True))
    self.assertEqual(ps.slot_of(120 * us), (0, False))
    self.assertEqual(ps.slot_of(60 * us), (0, False))

  def test_bit_times(self):
    self.assertEqual(ps.bit_clocks(ps.DIV_125K), 60 * 8)
    self.assertEqual(ps.bit_clocks(ps.DIV_189K), 320)


class TestExamples(unittest.TestCase):
  def test_examples_assemble_to_firmware(self):
    for name, words in (
        ("psi5_tx.asm", ps.psi5_tx_prog(10, "crc3", period_ticks=ps.tx_period_ticks(300, 10, "crc3", ps.DIV_125K))),
        ("psi5_tx_sync.asm", ps.psi5_tx_prog(10, "crc3", slot_ticks=ps.tx_slot_ticks(40, ps.DIV_125K))),
        ("psi5_rx.asm", ps.psi5_rx_prog(10, "crc3"))):
      with self.subTest(name=name), open(os.path.join(EXAMPLES, name)) as f:
        self.assertEqual(asm.assemble(f.read()), words)


class TestTransmit(unittest.TestCase):
  def test_125k_crc3(self):
    r = run(ps.scn_psi5_tx)
    self.assertEqual([f["data"] for f in r["frames"]], [0x2A5, 0, 0x3FF])
    self.assertEqual((r["half"], r["period"]), (240, [18000]))

  def test_189k_crc3(self):
    r = run(ps.scn_psi5_tx, div=ps.DIV_189K)
    self.assertEqual((r["half"], r["period"]), (160, [18000]))

  def test_16_bit_parity(self):
    r = run(ps.scn_psi5_tx, data=(0xA5C3, 0xFFFF, 0), n=16, check="parity")
    self.assertEqual([f["status"] for f in r["frames"]], ["ok"] * 3)

  def test_20_bit_crc3_189k(self):
    r = run(ps.scn_psi5_tx, data=(0xA5C3F, 1, 0xFFFFF), n=20, div=ps.DIV_189K)
    self.assertEqual([f["data"] for f in r["frames"]], [0xA5C3F, 1, 0xFFFFF])


class TestSync(unittest.TestCase):
  def test_answers_in_slot_0(self):
    r = run(ps.scn_psi5_sync)
    self.assertEqual([(p["slot"], p["in_window"]) for p in r["pulses"]], [(0, True)] * 3)
    self.assertEqual([p["answer"]["data"] for p in r["pulses"]], [0x155, 0x2AA, 0x3FF])

  def test_answers_in_slot_1(self):
    r = run(ps.scn_psi5_sync, delay_us=ps.SLOT_BASE_US + ps.SLOT_PITCH_US, div=ps.DIV_189K)
    self.assertEqual([(p["slot"], p["in_window"]) for p in r["pulses"]], [(1, True)] * 3)

  def test_late_answer_is_outside_the_slot(self):
    r = run(ps.scn_psi5_sync, delay_us=ps.SLOT_BASE_US + ps.SLOT_TOL_US + 40)
    self.assertEqual([(p["slot"], p["in_window"]) for p in r["pulses"]], [(0, False)] * 3)
    self.assertEqual([p["answer"]["status"] for p in r["pulses"]], ["ok"] * 3)

  def test_no_word_no_answer(self):
    r = run(ps.scn_psi5_sync, data=(1, 2), pulses=4)
    self.assertEqual([p["answer"] and p["answer"]["data"] for p in r["pulses"]], [1, 2, None, None])


class TestReceive(unittest.TestCase):
  def test_ok_bad_check_bad_start(self):
    r = run(ps.scn_psi5_rx)
    self.assertEqual([f["status"] for f in r["frames"]], ["ok", "bad_check", "bad_start"])
    self.assertEqual(r["frames"][0]["data"], 0x2A5)

  def test_parity_16_bit_189k(self):
    r = run(ps.scn_psi5_rx, frames=((0xBEEF, False, False), (0x1234, True, False), (0, False, False)), n=16,
            check="parity", div=ps.DIV_189K)
    self.assertEqual([f["status"] for f in r["frames"]], ["ok", "bad_check", "ok"])
    self.assertEqual(r["frames"][0]["data"], 0xBEEF)

  def test_crc3_20_bit(self):
    r = run(ps.scn_psi5_rx, frames=((0xFFFFF, False, False), (0x80001, False, False)), n=20)
    self.assertEqual([f["data"] for f in r["frames"]], [0xFFFFF, 0x80001])


if __name__ == "__main__":
  unittest.main()
