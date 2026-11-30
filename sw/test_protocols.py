"""Protocol scenarios (protocols.py) on the ISS. The same scenarios run on the RTL in test/test.py.

Run: cd sw && python3 -m unittest -v test_protocols
"""

import asyncio
import unittest

import protocols
from rig import IssRig


def run(scn, **kw):
  return asyncio.run(scn(IssRig(), **kw))


class TestUart(unittest.TestCase):
  def test_tx(self):
    run(protocols.scn_uart_tx)

  def test_tx_115200(self):
    run(protocols.scn_uart_tx, b=2, div=protocols.UART_BAUD_DIV)

  def test_rx(self):
    run(protocols.scn_uart_rx)

  def test_rx_115200(self):
    run(protocols.scn_uart_rx, b=2, div=protocols.UART_BAUD_DIV)


class TestSpi(unittest.TestCase):
  def test_modes(self):
    for cpol in (0, 1):
      for cpha in (0, 1):
        with self.subTest(cpol=cpol, cpha=cpha):
          run(protocols.scn_spi_master, cpol=cpol, cpha=cpha)


class TestI2c(unittest.TestCase):
  def test_standard(self):
    run(protocols.scn_i2c, mode="standard")

  def test_fast(self):
    run(protocols.scn_i2c, mode="fast")


class TestLane(unittest.TestCase):
  def test_crc(self):
    for case in protocols.CRC_CASES:
      with self.subTest(case=case):
        run(protocols.scn_crc, case=case)

  def test_usb_tx(self):
    run(protocols.scn_usb_tx)

  def test_usb_rx(self):
    run(protocols.scn_usb_rx)

  def test_manchester_10mbit(self):
    run(protocols.scn_manchester_tx, p=3)

  def test_manchester_1mbit(self):
    run(protocols.scn_manchester_tx, p=30)


class TestChip(unittest.TestCase):
  def test_crossbar_outputs(self):
    run(protocols.scn_crossbar_outputs)

  def test_crossbar_inputs(self):
    run(protocols.scn_crossbar_inputs)

  def test_host_errors(self):
    run(protocols.scn_host_errors)

  def test_uart_bridge(self):
    run(protocols.scn_uart_bridge)

  def test_irq_handshake(self):
    run(protocols.scn_irq_handshake)

  def test_isa(self):
    run(protocols.scn_isa)

  def test_fifo_own(self):
    run(protocols.scn_fifo_own)

  def test_lane_loopback(self):
    for name in ("usb_nrzi", "can_stuff", "manchester", "biphase_mark", "nrz"):
      with self.subTest(code=name):
        run(protocols.scn_lane_loopback, name=name)

  def test_resync_sweep(self):
    run(protocols.scn_resync_sweep)

  def test_ethernet_frame_1mbit(self):
    run(protocols.scn_manchester_tx, p=30, payload=tuple((7 * i + 3) & 0xFF for i in range(60)))

  def test_lct_ring(self):
    for states in (8, 16):
      with self.subTest(lct_states=states):
        asyncio.run(protocols.scn_lct_ring(IssRig(lct_states=states)))

  def test_depth_2(self):
    for scn, kw in ((protocols.scn_i2c, {}), (protocols.scn_usb_tx, {}), (protocols.scn_host_errors, {}),
                    (protocols.scn_lane_loopback, {"name": "can_stuff"}),
                    (protocols.scn_manchester_tx, {"p": 30, "payload": tuple(range(28))})):
      with self.subTest(scn=scn.__name__):
        asyncio.run(scn(IssRig(fifo_depth=2), **kw))


if __name__ == "__main__":
  unittest.main()
