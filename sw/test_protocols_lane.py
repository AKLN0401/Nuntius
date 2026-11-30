"""Scenarios of protocols_lane.py on the ISS (CAN transmit, HDLC transmit and receive, 1-Wire master), and
the proofs of the tables in lct_more.py. The same scenarios run on the RTL in test/test_protocols_lane.py.

Run: cd sw && python3 -m unittest -v test_protocols_lane
"""

import asyncio
import unittest

import lct
import lct_more
import protocols_lane as pl
from rig import IssRig


def run(scn, **kw):
  return asyncio.run(scn(IssRig(), **kw))


class TestTables(unittest.TestCase):
  def test_certificates(self):
    for make in lct_more.LIBRARY:
      code = make()
      cert = lct.certify(code)
      self.assertTrue(cert["round_trip"].ok, code.name + ": " + cert["round_trip"].detail)
      self.assertTrue(cert["run_length"].ok, code.name)
      self.assertTrue(cert["liveness"].ok, code.name)

  def test_run_lengths_and_overheads(self):
    self.assertEqual(lct.run_length(lct_more.can_stuff_od()).values["run"], 5)
    self.assertEqual(lct.run_length(lct_more.hdlc_nrzi()).values["run"], 6)
    self.assertEqual(lct.liveness(lct_more.can_stuff_od()).values["overhead"], lct.Fraction(1, 4))
    self.assertEqual(lct.liveness(lct_more.hdlc_nrzi()).values["overhead"], lct.Fraction(1, 5))

  def test_hdlc_flags(self):
    self.assertEqual(lct_more.flag_check(), 8191)


class TestOracles(unittest.TestCase):
  def test_known_vectors(self):
    self.assertEqual(pl.hdlc_fcs16(b"123456789"), 0x906E)  # CRC-16/X-25 check value
    self.assertEqual(pl.dow_crc8(b"123456789"), 0xA1)  # CRC-8/MAXIM check value
    self.assertEqual(pl.dow_crc8(pl.ow_rom()), 0)

  def test_can_tail_stuff_frame_exists(self):
    ident, data = pl.CAN_FRAMES[-1]
    self.assertTrue(pl.can_tail_stuffed(ident, data))


class TestCan(unittest.TestCase):
  def test_tx_acknowledged(self):
    run(pl.scn_can_tx)

  def test_tx_no_ack(self):
    run(pl.scn_can_tx, ack=False, frames=pl.CAN_FRAMES[:2])


class TestHdlc(unittest.TestCase):
  def test_tx(self):
    for payload in pl.HDLC_PAYLOADS:
      with self.subTest(payload=payload):
        run(pl.scn_hdlc_tx, payload=payload)

  def test_rx(self):
    for payload in pl.HDLC_PAYLOADS:
      with self.subTest(payload=payload):
        run(pl.scn_hdlc_rx, payload=payload)

  def test_rx_bad_fcs(self):
    run(pl.scn_hdlc_rx, corrupt=True)


class TestOneWire(unittest.TestCase):
  def test_read_rom(self):
    run(pl.scn_onewire_read_rom)

  def test_bad_crc_detected(self):
    run(pl.scn_onewire_read_rom, rom=pl.ow_rom(bad_crc=True))

  def test_no_device(self):
    run(pl.scn_onewire_read_rom, present=False)


if __name__ == "__main__":
  unittest.main()
