"""Scenarios of protocols_serial.py on the ISS: DMX512-A, LIN, MIDI, IrDA SIR, SPI target, I2C target,
SMBus block read with PEC. The same scenarios run on the RTL in test/test_protocols_serial.py.

Run: cd sw && python3 -m unittest -v test_protocols_serial
"""

import asyncio
import unittest

import protocols_serial as ps
from rig import IssRig


def run(scn, **kw):
  return asyncio.run(scn(IssRig(), **kw))


class TestOracles(unittest.TestCase):
  def test_crc8_smbus_check_value(self):
    self.assertEqual(ps.smbus_crc8(b"123456789"), 0xF4)

  def test_lin_protected_identifiers(self):
    for ident, pid in ((0x00, 0x80), (0x01, 0xC1), (0x02, 0x42), (0x03, 0x03), (0x3C, 0x3C), (0x3D, 0x7D),
                       (0x3E, 0xFE), (0x3F, 0xBF)):
      self.assertEqual(ps.lin_parity(ident), pid)

  def test_lin_checksum_carry(self):
    self.assertEqual(ps.lin_checksum(0, [0xFF, 0x01]), 0xFE)
    self.assertEqual(ps.lin_checksum(0, [0x01]), 0xFE)

  def test_midi_running_status(self):
    stream = [0x90, 60, 100, 62, 100, 62, 0, 0x80, 60, 64]
    self.assertEqual(ps.midi_messages(stream), [(0x90, 60, 100), (0x90, 62, 100), (0x90, 62, 0), (0x80, 60, 64)])
    self.assertEqual(ps.midi_running_status_wire([(0x90, 60, 100), (0x90, 62, 100), (0x80, 60, 64)]),
                     [0x90, 60, 100, 62, 100, 0x80, 60, 64])


class TestDmx(unittest.TestCase):
  def test_packets(self):
    r = run(ps.scn_dmx_tx)
    self.assertEqual(r["mab_ok"], [True, True])
    self.assertEqual(r["breaks"], [ps.us(96)] * 2)

  def test_limits(self):
    r = run(ps.scn_dmx_tx, break_us=88, mab_us=8)
    self.assertEqual(r["breaks"], [ps.us(88)] * 2)
    self.assertEqual(r["mab_ok"], [True, True])

  def test_break_one_microsecond_short(self):
    r = run(ps.scn_dmx_tx, break_us=87)
    self.assertEqual(r["slots"], [])
    self.assertEqual(r["shorts"], [ps.us(87)])

  def test_mab_one_microsecond_short(self):
    self.assertEqual(run(ps.scn_dmx_tx, mab_us=7)["mab_ok"], [False, False])


class TestLin(unittest.TestCase):
  def test_master_with_bad_checksum_detected(self):
    r = run(ps.scn_lin_master)
    self.assertEqual([f["cksum_ok"] for f in r["frames"]], [True, False, True])

  def test_master_all_good(self):
    r = run(ps.scn_lin_master, ids=(0x2C, 0x21), bad=())
    self.assertTrue(all(f["cksum_ok"] for f in r["frames"]))

  def test_slave(self):
    run(ps.scn_lin_slave)


class TestMidi(unittest.TestCase):
  def test_tx(self):
    run(ps.scn_midi_tx)

  def test_rx_back_to_back(self):
    run(ps.scn_midi_rx)

  def test_rx_with_gaps(self):
    run(ps.scn_midi_rx, gap_bits=3)


class TestIrda(unittest.TestCase):
  def test_tx(self):
    r = run(ps.scn_irda_tx)
    self.assertEqual(r["widths"], (100, 100))

  def test_rx_nominal_pulse(self):
    run(ps.scn_irda_rx)

  def test_rx_minimum_and_maximum_pulse(self):
    run(ps.scn_irda_rx, width=ps.IR_PULSE_MIN)
    run(ps.scn_irda_rx, width=ps.IR_PULSE_MAX)

  def test_rx_pulse_below_limit_is_missed(self):
    with self.assertRaises(AssertionError):
      run(ps.scn_irda_rx, width=40)


class TestSpiTarget(unittest.TestCase):
  def test_mode0(self):
    run(ps.scn_spi_target, mode=0)

  def test_mode3(self):
    run(ps.scn_spi_target, mode=3)

  def test_fast_clock(self):
    run(ps.scn_spi_target, mode=0, half=10)
    run(ps.scn_spi_target, mode=3, half=10)

  def test_clock_too_fast(self):
    with self.assertRaises(AssertionError):
      run(ps.scn_spi_target, mode=0, half=8)


class TestI2cTarget(unittest.TestCase):
  def test_standard(self):
    run(ps.scn_i2c_target)

  def test_fast(self):
    run(ps.scn_i2c_target, mode="fast")

  def test_clock_stretching(self):
    self.assertTrue(run(ps.scn_i2c_target, stretch=20)["stretched"])
    self.assertTrue(run(ps.scn_i2c_target, mode="fast", stretch=10)["stretched"])


class TestSmbus(unittest.TestCase):
  def test_block_read(self):
    self.assertEqual(run(ps.scn_smbus_block_read)["status"], 1)

  def test_wrong_pec(self):
    r = run(ps.scn_smbus_block_read, pec_error=True)
    self.assertEqual(r["status"], 0)

  def test_no_target(self):
    self.assertEqual(run(ps.scn_smbus_block_read, target=0x0C)["status"], 2)


if __name__ == "__main__":
  unittest.main()
