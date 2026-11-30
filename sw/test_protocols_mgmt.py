"""Scenarios of protocols_mgmt.py on the ISS: MDIO station management master and Modbus RTU master. The
same scenarios run on the RTL in test/test_protocols_mgmt.py.

Run: cd sw && python3 -m unittest -v test_protocols_mgmt
"""

import asyncio
import unittest

import protocols_mgmt as pm
from rig import IssRig


def run(scn, **kw):
  return asyncio.run(scn(IssRig(), **kw))


def expand(words):
  """Bits on MDIO for FIFO words (None where the master releases the line)."""
  bits, i = [], 0
  while i < len(words):
    n, read = (words[i] >> 27) + 1, (words[i] >> 26) & 1
    if read:
      bits += [None] * n
      i += 1
    else:
      bits += [(words[i + 1] >> (31 - k)) & 1 for k in range(n)]
      i += 2
  return bits


class TestOracles(unittest.TestCase):
  def test_modbus_crc16_check_value(self):
    self.assertEqual(pm.modbus_crc16(b"123456789"), 0x4B37)

  def test_modbus_request_crc_bytes(self):
    self.assertEqual(pm.modbus_frame(bytes([0x01, 0x03, 0x00, 0x00, 0x00, 0x0A]))[-2:], bytes([0xC5, 0xCD]))

  def test_modbus_crc_of_valid_frame_is_zero(self):
    self.assertEqual(pm.modbus_crc16(pm.modbus_frame(bytes([0x11, 0x03, 0x00, 0x6B, 0x00, 0x03]))), 0)
    self.assertEqual(pm.modbus_frame(bytes([0x11, 0x03, 0x00, 0x6B, 0x00, 0x03]))[-2:], bytes([0x76, 0x87]))

  def test_read_holding_registers_example(self):
    regs = [0] * 0x6B + [0x022B, 0x0000, 0x0064]
    self.assertEqual(pm.modbus_serve(bytes([0x03, 0x00, 0x6B, 0x00, 0x03]), regs),
                     bytes([0x03, 0x06, 0x02, 0x2B, 0x00, 0x00, 0x00, 0x64]))

  def test_exceptions(self):
    regs = [0] * 16
    self.assertEqual(pm.modbus_serve(bytes([0x03, 0x01, 0x00, 0x00, 0x01]), regs), bytes([0x83, 0x02]))
    self.assertEqual(pm.modbus_serve(bytes([0x03, 0x00, 0x0F, 0x00, 0x02]), regs), bytes([0x83, 0x02]))
    self.assertEqual(pm.modbus_serve(bytes([0x03, 0x00, 0x00, 0x00, 0x00]), regs), bytes([0x83, 0x03]))
    self.assertEqual(pm.modbus_serve(bytes([0x03, 0x00, 0x00, 0x00, 0x7E]), regs), bytes([0x83, 0x03]))
    self.assertEqual(pm.modbus_serve(bytes([0x06, 0x00, 0x00, 0x00, 0x01]), regs), bytes([0x86, 0x01]))

  def test_inter_frame_times(self):
    self.assertEqual(pm.mb_times(3125, False), (51562, 120312))
    self.assertEqual(pm.mb_times(1550, True), (45000, 105000))

  def test_mdio_frame_layout(self):
    self.assertEqual(pm.mdio_frame_bits("R", 1, 2),
                     [0, 1, 1, 0, 0, 0, 0, 0, 1, 0, 0, 0, 1, 0, None, 0] + [0] * 16)
    self.assertEqual(pm.mdio_frame_bits("W", 3, 16, 0x1234),
                     [0, 1, 0, 1, 0, 0, 0, 1, 1, 1, 0, 0, 0, 0, 1, 0] + [0, 0, 0, 1, 0, 0, 1, 0, 0, 0, 1, 1, 0, 1, 0, 0])

  def test_mdio_words_carry_the_frame(self):
    for op in (("R", 5, 2), ("R", 31, 31), ("W", 5, 16, 0xA55A), ("W", 0, 0, 0)):
      bits = expand(pm.mdio_words(op))
      frame = pm.mdio_frame_bits(op[0], op[1], op[2], op[3] if op[0] == "W" else 0)
      self.assertEqual(bits[:32], [1] * 32)
      if op[0] == "W":
        self.assertEqual(bits[32:], frame)
      else:
        self.assertEqual(bits[32:46], frame[:14])
        self.assertEqual(bits[46:], [None] * 18)


class TestMdio(unittest.TestCase):
  def test_read_phy_identifier(self):
    r = run(pm.scn_mdio, ops=pm.MDIO_READ_ID)
    self.assertEqual(r["reads"], [(True, 0x001C), (True, 0xC816), (True, 0x1140), (True, 0x782D)])

  def test_write_then_read_back(self):
    r = run(pm.scn_mdio, ops=pm.MDIO_WRITE_READBACK)
    self.assertEqual(r["reads"], [(True, 0xA55A), (True, 0x0140), (True, 0x1140), (True, 0x001C)])

  def test_absent_phy(self):
    r = run(pm.scn_mdio, ops=pm.MDIO_ABSENT)
    self.assertEqual(r["reads"], [(False, 0xFFFF), (True, 0x001C), (True, 0)])
    self.assertEqual(r["log"], [("read", 2), ("read", pm.PHY_VENDOR_REG)])

  def test_slow_clock(self):
    r = run(pm.scn_mdio, ops=pm.MDIO_READ_ID[:2], div=3)
    self.assertEqual(r["reads"], [(True, 0x001C), (True, 0xC816)])

  def test_phy_output_delay_limit(self):
    run(pm.scn_mdio, ops=pm.MDIO_READ_ID[:2], delay=18)


class TestModbus(unittest.TestCase):
  def test_good_read_8e1(self):
    r = run(pm.scn_modbus_read)
    self.assertEqual([x["status"] for x in r["results"]], ["ok", "ok"])
    self.assertEqual(r["results"][0]["regs"], pm.MB_REGS[:10])
    self.assertEqual(r["requests"][0], "01030000000ac5cd")

  def test_good_read_8n2(self):
    r = run(pm.scn_modbus_read, fmt="8N2", reads=((0, 3, None), (5, 2, None)))
    self.assertEqual([x["regs"] for x in r["results"]], [pm.MB_REGS[0:3], pm.MB_REGS[5:7]])

  def test_bad_crc_rejected(self):
    r = run(pm.scn_modbus_read, reads=((0, 2, ("crc",)), (0, 1, None)))
    self.assertEqual([x["status"] for x in r["results"]], ["crc_error", "ok"])
    self.assertNotEqual(r["results"][0]["residue"], 0)

  def test_exception_illegal_data_address(self):
    r = run(pm.scn_modbus_read, reads=((0x100, 1, None), (0, 1, None)))
    self.assertEqual([x["status"] for x in r["results"]], ["exception", "ok"])
    self.assertEqual(r["results"][0]["exception"], 2)
    self.assertEqual(r["results"][0]["bytes"][:6], "018302")

  def test_character_gap_flagged(self):
    r = run(pm.scn_modbus_read, reads=((0, 3, ("gap", 2.0, 3)), (0, 1, None)))
    self.assertEqual([x["status"] for x in r["results"]], ["gap_error", "ok"])
    self.assertEqual(r["results"][0]["flags"], 4)

  def test_character_gap_limit(self):
    r = run(pm.scn_modbus_read, reads=((0, 3, ("gap", 1.4, 3)),))
    self.assertEqual(r["results"][0]["status"], "ok")
    r = run(pm.scn_modbus_read, reads=((0, 3, ("gap", 1.6, 3)),))
    self.assertEqual(r["results"][0]["status"], "gap_error")

  def test_character_gap_limit_8n2(self):
    r = run(pm.scn_modbus_read, fmt="8N2", reads=((0, 2, ("gap", 1.4, 3)),))
    self.assertEqual(r["results"][0]["status"], "ok")
    r = run(pm.scn_modbus_read, fmt="8N2", reads=((0, 2, ("gap", 1.6, 3)),))
    self.assertEqual(r["results"][0]["status"], "gap_error")

  def test_fixed_timers_above_19200_baud(self):
    r = run(pm.scn_modbus_read, div=62, fixed=True, reads=((0, 2, None), (0, 1, None)))
    self.assertEqual([x["status"] for x in r["results"]], ["ok", "ok"])
    r = run(pm.scn_modbus_read, div=62, fixed=True, reads=((0, 2, ("gap", 2.4, 3)),))
    self.assertEqual(r["results"][0]["status"], "ok")
    r = run(pm.scn_modbus_read, div=62, fixed=True, reads=((0, 2, ("gap", 3.0, 3)), (0, 1, None)))
    self.assertEqual([x["status"] for x in r["results"]], ["gap_error", "ok"])


if __name__ == "__main__":
  unittest.main()
