"""Scenarios of protocols_pulse.py on the ISS (S/PDIF, NEC infrared, DShot600, SENT, DALI, Wiegand, I2S, differential
Manchester), and the proofs of the tables. The same scenarios run on the RTL in test/test_protocols_pulse.py.

Run: cd sw && python3 -m unittest -v test_protocols_pulse
The unscaled NEC frame (about 4 million clocks) runs only with PULSE_SLOW=1 in the environment.
"""

import asyncio
import os
import unittest

import lct
import protocols_pulse as pp
from rig import IssRig


def run(scn, **kw):
  return asyncio.run(scn(IssRig(), **kw))


class TestTables(unittest.TestCase):
  def test_certificates(self):
    for code in (pp.spdif_code(), pp.nec_code(), pp.dali_code(), pp.dm_code()):
      cert = lct.certify(code)
      self.assertTrue(cert["round_trip"].ok, code.name + ": " + cert["round_trip"].detail)
      self.assertTrue(cert["run_length"].ok, code.name)
      self.assertTrue(cert["liveness"].ok, code.name)

  def test_run_lengths(self):
    self.assertEqual(lct.run_length(pp.spdif_code()).values["run"], 2)
    self.assertEqual(lct.run_length(pp.nec_code()).values["run"], 3)
    self.assertEqual(lct.run_length(pp.dali_code()).values["run"], 2)
    self.assertEqual(lct.run_length(pp.dm_code()).values["run"], 2)

  def test_spdif_preamble_entries(self):
    self.assertGreater(pp.spdif_table_check(), 500)

  def test_diff_manchester_violation_symbols(self):
    self.assertEqual(pp.dm_violation_check(), 4)

  def test_tables_fit_eight_states(self):
    for table in (pp.spdif_table(), pp.nec_tx_table(), pp.nec_rx_table(), pp.dali_table(), pp.dm_tx_table(),
                  pp.dm_rx_table()):
      self.assertTrue(all(table[i] == 0 for i in range(64, 128)))
      self.assertTrue(all(lct.unpack(e)[0] < 8 for e in table))


class TestOracles(unittest.TestCase):
  def test_dshot_checksum_is_the_one_bit_serial_register(self):
    for v in range(4096):
      self.assertEqual(pp.dshot_crc(v), pp.crc_serial(pp.bits_msb(v, 12), 4, 1))

  def test_sent_table_is_the_polynomial(self):
    self.assertEqual(pp.SENT_LUT, tuple(pp.crc_serial(pp.bits_msb(v, 4), 4, 0x0D) for v in range(16)))
    for data in ((0, 0, 0, 0, 0, 0), (1, 2, 3, 4, 5, 6), (15,) * 6):
      bits = [b for n in data for b in pp.bits_msb(n, 4)] + [0] * 4
      self.assertEqual(pp.sent_crc(data), pp.crc_serial(bits, 4, 0x0D, 5))

  def test_nec_word_layout(self):
    self.assertEqual(pp.nec_word(0xA5, 0x5A), 0x5AA5)

  def test_wiegand_parity(self):
    bits = pp.wiegand_bits(0x12, 0x3456)
    self.assertEqual(len(bits), 26)
    self.assertEqual(sum(bits[:13]) % 2, 0)
    self.assertEqual(sum(bits[13:]) % 2, 1)

  def test_spdif_preambles_violate_biphase_mark(self):
    for name, cells in pp.SPDIF_PREAMBLE.items():
      c = [int(x) for x in cells]
      starts = [c[2 * i] != (c[2 * i - 1] if i else 0) for i in range(4)]
      self.assertFalse(all(starts), name)


class TestSpdif(unittest.TestCase):
  def test_tx(self):
    run(pp.scn_spdif_tx)

  def test_rx(self):
    run(pp.scn_spdif_rx)

  def test_rx_program_fits_instruction_memory(self):
    self.assertLessEqual(len(pp.spdif_rx_prog()), 256)


class TestNec(unittest.TestCase):
  def test_tx(self):
    run(pp.scn_nec_tx)

  def test_rx(self):
    run(pp.scn_nec_rx)

  @unittest.skipUnless(os.environ.get("PULSE_SLOW"), "unscaled frame: set PULSE_SLOW=1")
  def test_tx_unscaled(self):
    run(pp.scn_nec_tx, t=pp.NEC_T_REAL, items=(("frame", 0x12, 0xED),))


class TestDshot(unittest.TestCase):
  def test_tx(self):
    run(pp.scn_dshot_tx)


class TestSent(unittest.TestCase):
  def test_tx(self):
    run(pp.scn_sent_tx)

  def test_rx(self):
    run(pp.scn_sent_rx)


class TestDali(unittest.TestCase):
  def test_exchanges_scaled(self):
    run(pp.scn_dali, te=250, exchanges=pp.DALI_EXCHANGES_FAST)

  def test_exchange_real_time(self):
    run(pp.scn_dali)


class TestWiegand(unittest.TestCase):
  def test_tx_nominal(self):
    run(pp.scn_wiegand_tx, frames=pp.WG_FRAMES_TX[:1])

  def test_tx_limits(self):
    run(pp.scn_wiegand_tx, frames=pp.WG_FRAMES_TX[1:])

  def test_rx(self):
    run(pp.scn_wiegand_rx)


class TestI2s(unittest.TestCase):
  def test_tx(self):
    run(pp.scn_i2s_tx)


class TestDifferentialManchester(unittest.TestCase):
  def test_round_trip(self):
    run(pp.scn_diffmanchester)


if __name__ == "__main__":
  unittest.main()
