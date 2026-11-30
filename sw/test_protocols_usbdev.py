"""Low-speed USB device scenarios (protocols_usbdev.py) on the ISS. The same scenarios run on the RTL in
test/test_protocols_usbdev.py.

Run: cd sw && python3 -m unittest -v test_protocols_usbdev
"""

import asyncio
import os
import unittest

import asm
import protocols_usbdev as pu
from rig import IssRig

EXAMPLES = os.path.join(os.path.dirname(os.path.abspath(__file__)), "examples")


def run(scn, **kw):
  return asyncio.run(scn(IssRig(), **kw))


class TestReference(unittest.TestCase):
  def test_crc_check_values(self):
    # Token bytes seen on a bus for SETUP and IN to address 0, endpoint 0 (CRC5 0x02), and the CRC16 of an
    # empty data packet (0x0000) and of the GET_DESCRIPTOR request.
    self.assertEqual(pu.token(pu.PID_SETUP, 0, 0).hex(), "2d0010")
    self.assertEqual(pu.token(pu.PID_IN, 0, 0).hex(), "690010")
    self.assertEqual(pu.crc16(b""), 0)
    self.assertEqual(pu.crc16(bytes([0x80, 6, 0, 1, 0, 0, 8, 0])), 0x94EB)

  def test_pid_bytes(self):
    for pid, byte in ((pu.PID_SETUP, 0x2D), (pu.PID_ACK, 0xD2)):
      self.assertEqual(pu.pid_byte(byte & 0xF), byte)


class TestDevice(unittest.TestCase):
  def test_firmware_fits(self):
    self.assertLessEqual(len(pu.build_dev().words()), 256)
    self.assertLessEqual(len(pu.build_rx().words()), 256)

  def test_enumerate(self):
    r = run(pu.scn_enumerate)
    self.assertEqual(r["device"], pu.DEVICE_DESCRIPTOR)
    self.assertEqual(r["config"], pu.CONFIG_DESCRIPTOR)
    for g in r["gaps"]:
      self.assertTrue(2 * pu.USB_P <= g <= 6.5 * pu.USB_P, g)

  def test_enumerate_other_address(self):
    # 63 and 127 put six 1s in a row into SET_ADDRESS data, which exercises bit stuffing in the receiver
    for addr in (63, 127, 1):
      with self.subTest(addr=addr):
        r = run(pu.scn_enumerate, new_addr=addr, recovery_bits=10)
        self.assertEqual(r["device"], pu.DEVICE_DESCRIPTOR)

  def test_negative(self):
    run(pu.scn_negative)

  def test_retry_after_lost_ack(self):
    run(pu.scn_retry)

  def test_bus_reset(self):
    run(pu.scn_bus_reset)


class TestExample(unittest.TestCase):
  def test_examples_assemble_to_firmware(self):
    for name, words in (("usb_device_rx.asm", pu.build_rx().words()), ("usb_device.asm", pu.build_dev().words())):
      with open(os.path.join(EXAMPLES, name)) as f:
        self.assertEqual(asm.assemble(f.read()), words, name)


if __name__ == "__main__":
  unittest.main()
