"""10BASE-T port scenarios of protocols_eth.py on the ISS: link pulses, frame transmit, frame receive, link
integrity monitor, and the independent 802.3 encoder. The same scenarios run on the RTL in
test/test_protocols_eth.py.

Run: cd sw && python3 -m unittest -v test_protocols_eth
"""

import asyncio
import os
import unittest
import zlib

import asm
import protocols_eth as pe
from rig import IssRig

EXAMPLES = os.path.join(os.path.dirname(os.path.abspath(__file__)), "examples")


def run(scn, **kw):
  return asyncio.run(scn(IssRig(), **kw))


class TestEncoder(unittest.TestCase):
  def test_crc32_check_value(self):
    self.assertEqual(zlib.crc32(b"123456789"), 0xCBF43926)

  def test_frame_residue(self):
    f = pe.make_frame(pe.RX_MAC, pe.RX_SA, 0x0800, b"hello")
    self.assertEqual(len(f), 64)
    self.assertEqual(zlib.crc32(f), 0x2144DF1C)  # zlib form of the 0xC704DD7B residue

  def test_preamble_is_alternating(self):
    h = pe.half_bits(pe.PREAMBLE_SFD)
    self.assertEqual(h[:16], [0, 1, 1, 0] * 4)  # bits 1 0 1 0 ...: (low, high) then (high, low)
    self.assertEqual(h[-4:], [0, 1, 0, 1])  # SFD ends with two 1 bits

  def test_tp_idl_hold(self):
    for last in (0x00, 0xFF):
      h = pe.frame_halves(bytes([0, last]))
      self.assertEqual(h[-1], 0)
      self.assertGreaterEqual(h[:-1][::-1].index(0), 5)


class TestFirmware(unittest.TestCase):
  def test_examples_assemble_to_firmware(self):
    for name, make in pe.EXAMPLE_FIRMWARE.items():
      with self.subTest(name=name):
        with open(os.path.join(EXAMPLES, name)) as f:
          self.assertEqual(asm.assemble(f.read()), make())

  def test_fits_instruction_memory(self):
    for name, make in pe.EXAMPLE_FIRMWARE.items():
      self.assertLessEqual(len(make()), 256, name)


class TestTx(unittest.TestCase):
  def test_link_pulses(self):
    run(pe.scn_eth_tx_nlp)

  def test_frame_64_bytes(self):
    run(pe.scn_eth_tx_frame)

  def test_frame_other_header(self):
    run(pe.scn_eth_tx_frame, header=bytes(range(16)))


class TestRx(unittest.TestCase):
  def test_cases(self):
    for name in pe.RX_CASES:
      for ppm in (0, 100, -100):
        with self.subTest(case=name, ppm=ppm):
          run(pe.scn_eth_rx_case, name=name, ppm=ppm)

  def test_phase_of_line_against_chip_clock(self):
    for lead in range(300, 306):
      with self.subTest(lead=lead):
        run(pe.scn_eth_rx_case, name="good64", lead=lead)

  def test_clock_tolerance(self):
    for ppm in (-3000, -1000, 1000, 3000):
      with self.subTest(ppm=ppm):
        run(pe.scn_eth_rx_case, name="good1518", ppm=ppm)


class TestArp(unittest.TestCase):
  def test_reply_model(self):
    # RFC 826 reply: opcode 2, sender = us, target = the requester; 60 bytes plus FCS
    req = pe.arp_request(pe.ARP_PEER_MAC, pe.ARP_PEER_IP, pe.ARP_IP)
    rep = pe.arp_reply(req)
    self.assertEqual(len(req), 64)
    self.assertEqual(rep[0:6], pe.ARP_PEER_MAC)
    self.assertEqual(rep[20:22], b"\x00\x02")
    self.assertEqual(rep[22:32], pe.ARP_MAC + pe.ARP_IP)
    self.assertEqual(rep[32:42], pe.ARP_PEER_MAC + pe.ARP_PEER_IP)
    self.assertEqual(zlib.crc32(rep[:-4]), int.from_bytes(rep[-4:], "little"))

  def test_reply_and_rejects(self):
    r = run(pe.scn_eth_arp, names=("request", "other_ip", "bad_fcs", "not_arp", "unicast_other", "request"))
    self.assertEqual([g is not None for g in r["replies"]], [True, False, False, False, False, True])

  def test_clock_tolerance(self):
    for ppm in (-1000, 1000):
      with self.subTest(ppm=ppm):
        run(pe.scn_eth_arp, ppm=ppm)

  def test_fcs_load_is_exact(self):
    # one clock early misses the last data bit in the CRC; one late lets the lane run empty
    for w in (pe.FCS_WAIT - 1, pe.FCS_WAIT + 1):
      with self.subTest(fcs_wait=w):
        with self.assertRaises(AssertionError):
          run(pe.scn_eth_arp, fcs_wait=w)


class TestLink(unittest.TestCase):
  def test_early_pulses_rejected(self):
    r = run(pe.scn_eth_link, starts=[1000 + 60000 * i for i in range(20)], run_clocks=1400000)
    self.assertEqual(r, {"events": [], "needed": pe.LC_MAX})

  def test_pass_then_loss(self):
    iv = 983040
    gap = 7000000  # longer than link_test_max after the first pulse: the count restarts
    starts = [1000] + [gap + iv * i for i in range(pe.LC_MAX + 3)]
    r = run(pe.scn_eth_link, starts=starts, run_clocks=gap + iv * (pe.LC_MAX + 3) + pe.LINK_LOSS + 400000)
    self.assertEqual([c for c, _ in r["events"]], [1, 0])
    t_pass, t_loss = r["events"][0][1], r["events"][1][1]
    self.assertAlmostEqual(t_pass, starts[pe.LC_MAX + 1], delta=300)
    self.assertAlmostEqual(t_loss, starts[-1] + pe.LINK_LOSS, delta=600)


if __name__ == "__main__":
  unittest.main()
