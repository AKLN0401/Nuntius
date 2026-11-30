"""Scenarios of protocols_unio.py on the ISS: Microchip UNI/O (11AA010) master. The same scenarios run on the RTL in
test/test_protocols_unio.py. The example assembles to the firmware the scenarios run.

Run: cd sw && python3 -m unittest -v test_protocols_unio
A scenario simulates 2 to 10 ms of bus time.
"""

import asyncio
import os
import unittest

import asm
import protocols_unio as un
from rig import IssRig

EXAMPLES = os.path.join(os.path.dirname(os.path.abspath(__file__)), "examples")
HDR_OK = [(0x55, False), (0xA0, True)]


def run(**kw):
  return asyncio.run(un.scn_unio(IssRig(), **kw))


class TestOracles(unittest.TestCase):
  def test_manchester_bits(self):
    self.assertEqual(un.enc_bit(1), [1, 0])
    self.assertEqual(un.enc_bit(0), [0, 1])
    self.assertEqual(un.enc_byte(0x55), [0, 1, 1, 0] * 4)

  def test_transaction_layout(self):
    items = un.unio_items("READ", addr=3, n=2)
    self.assertEqual(items[2:], [("m", 0x03, 1), ("m", 3, 1), ("s", 1), ("s", 0)])
    self.assertEqual(len(un.txn_slots(items)), 2 + 20 * 6)
    self.assertEqual(un.unio_items("WREN")[-1], ("m", 0x96, 0))
    self.assertEqual(un.unio_items("WRITE", addr=1, data=(7, 8))[-2:], [("m", 7, 1), ("m", 8, 0)])

  def test_command_bytes_are_the_literals(self):
    last = lambda k, **kw: un.unio_items(k, **kw)[2]
    self.assertEqual(last("READ")[1], 0x03)
    self.assertEqual(last("WREN")[1], 0x96)
    self.assertEqual(last("WRDI")[1], 0x91)
    self.assertEqual(last("WRITE", data=(1,))[1], 0x6C)
    self.assertEqual(last("RDSR")[1], 0x05)
    self.assertEqual((un.DEV_ADDR, un.HEADER), (0xA0, 0x55))

  def test_decoder_round_trip_on_ideal_samples(self):
    items = [("m", 0x55, 1), ("m", 0xA0, 1)]
    slots = un.txn_slots(items)
    line = [1 - s for s in slots]
    for sak in (40,):
      line[sak:sak + 2] = [0, 1]
    self.assertEqual(un.decode_txn(line, 0, items), [(0x55, False), (0xA0, True)])

  def test_standby_is_600us_plus_two_slots(self):
    self.assertEqual(un.standby_slots(40), 32)  # 30 slots of 20 us


class TestExamples(unittest.TestCase):
  def test_example_assembles_to_firmware(self):
    with open(os.path.join(EXAMPLES, "unio_master.asm")) as f:
      self.assertEqual(asm.assemble(f.read()), un.unio_prog())


class TestMaster(unittest.TestCase):
  def test_read_four_bytes(self):
    r = run(ops=[("READ", 0, 4)])
    self.assertEqual(r["txns"][0], HDR_OK + [(0x03, True), (0, True), (0x11, True), (0x22, True), (0x33, True), (0x44, True)])
    self.assertEqual((r["errors"], r["contention"]), ([], 0))

  def test_write_enable_write_status_read_back(self):
    r = run()
    t = r["txns"]
    self.assertEqual(t[1][-1], (0x96, True))
    self.assertEqual(t[3][-2:], [(0x05, True), (0x01, True)])  # write in progress, latch cleared
    self.assertEqual(t[4][-1], (0x00, True))  # finished
    self.assertEqual(t[5][-6:], [(0x55, True), (0xDE, True), (0xAD, True), (0xBE, True), (0xFF, True), (0xFF, True)])
    self.assertEqual(r["mem"][0x21:0x24], [0xDE, 0xAD, 0xBE])
    self.assertEqual((r["errors"], r["contention"], r["wel"]), ([], 0, False))

  def test_status_shows_write_enable_latch(self):
    r = run(ops=[("RDSR",), ("WREN",), ("RDSR",), ("WRDI",), ("RDSR",)])
    self.assertEqual([t[-1][0] for t in r["txns"] if len(t) == 4], [0, 2, 0])

  def test_page_write_wraps_inside_16_bytes(self):
    r = run(ops=[("WREN",), ("WRITE", 0x3E, (1, 2, 3))])
    self.assertEqual((r["mem"][0x3E], r["mem"][0x3F], r["mem"][0x30]), (1, 2, 3))

  def test_write_without_enable_gets_no_sak(self):
    r = run(ops=[("WRITE", 5, (1, 2)), ("READ", 5, 2)])
    self.assertEqual(r["txns"][0][2], (0x6C, False))
    self.assertEqual(r["log"][0], ("rejected", 0x6C))
    self.assertEqual(r["txns"][1][-2:], [(0xFF, True), (0xFF, True)])

  def test_only_status_is_answered_while_writing(self):
    r = run(ops=[("WREN",), ("WRITE", 4, (9,)), ("GAP", 32), ("READ", 4, 1)], twc=un.TWC_CLOCKS)
    self.assertEqual(r["txns"][2][2], (0x03, False))
    self.assertEqual(r["mem"][4], 9)

  def test_wrong_device_address_gets_no_sak(self):
    r = run(ops=[("READ", 0, 2, 0xA2), ("READ", 1, 1)])
    self.assertEqual(r["txns"][0][:2], [(0x55, False), (0xA2, False)])
    self.assertEqual(r["txns"][1][-1], (0x22, True))

  def test_absent_device_never_acknowledges(self):
    r = run(ops=[("READ", 0, 2)], present=False)
    self.assertEqual([sak for _, sak in r["txns"][0]], [False] * 6)
    self.assertEqual([b for b, _ in r["txns"][0][:4]], [0x55, 0xA0, 0x03, 0x00])

  def test_standby_pulse_shorter_than_600us_is_flagged(self):
    r = run(ops=[("READ", 0, 1), ("GAP", 10), ("READ", 0, 1)])
    self.assertEqual(r["errors"], ["standby"])
    self.assertEqual(r["txns"][1][0], (0x55, False))

  def test_bit_period_out_of_range_is_flagged(self):
    for div in (5, 150):
      r = run(ops=[("READ", 0, 1)], div=div)
      self.assertEqual(r["errors"], ["bit period"], div)
      self.assertEqual(r["txns"][0][0], (0x55, False))

  def test_range_ends_10us_and_100us(self):
    for div in (10, 100):
      r = run(ops=[("READ", 0, 3)], div=div)
      self.assertEqual(r["errors"], [], div)
      self.assertEqual(r["txns"][0][-3:], [(0x11, True), (0x22, True), (0x33, True)])


if __name__ == "__main__":
  unittest.main()
