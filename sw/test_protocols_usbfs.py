"""Full-speed USB device scenarios (protocols_usbfs.py) on the ISS. The same scenarios run on the RTL in
test/test_protocols_usbfs.py.

Run: cd sw && python3 -m unittest -v test_protocols_usbfs
"""

import asyncio
import os
import unittest

import asm
import protocols_usbfs as pu
from rig import IssRig

EXAMPLES = os.path.join(os.path.dirname(os.path.abspath(__file__)), "examples")


def run(scn, **kw):
  return asyncio.run(scn(IssRig(), **kw))


class TestReference(unittest.TestCase):
  def test_crc_check_values(self):
    # Token bytes on a bus for SETUP and IN to address 0, endpoint 0 (CRC5 0x02), the CRC16 of an empty data
    # packet and of the GET_DESCRIPTOR request, and the residue property of CRC16 (8.3.5).
    self.assertEqual(pu.token(pu.PID_SETUP, 0, 0).hex(), "2d0010")
    self.assertEqual(pu.token(pu.PID_IN, 0, 0).hex(), "690010")
    self.assertEqual(pu.crc16(b""), 0)
    self.assertEqual(pu.crc16(bytes([0x80, 6, 0, 1, 0, 0, 8, 0])), 0x94EB)

  def test_residues_do_not_depend_on_data(self):
    import random
    rnd = random.Random(3)
    for pid, n, want in ((pu.PID_DATA0, 8, pu.RES_SETUP_DATA), (pu.PID_DATA1, 0, pu.RES_STATUS_DATA)):
      for _ in range(20):
        self.assertEqual(pu.rx_residue(pid, bytes(rnd.randrange(256) for _ in range(n))), want)

  def test_line_symbols_stuff(self):
    bits = pu.stuffed_bits(bytes([0xFF, 0xFF]))
    run = 0
    for b in bits:
      run = run + 1 if b else 0
      self.assertLessEqual(run, 6)


class TestDevice(unittest.TestCase):
  def test_firmware_fits(self):
    self.assertLessEqual(len(pu.build_dev().words()), 256)
    self.assertLessEqual(len(pu.build_rx().words()), 256)

  def check_gaps(self, r):
    lo, hi = pu.Host.WINDOW
    for g in r["gaps"]:
      self.assertTrue(lo <= g <= hi, g)

  def test_enumerate(self):
    r = run(pu.scn_enumerate)
    self.assertEqual(r["device"], pu.DEVICE_DESCRIPTOR)
    self.assertEqual(r["config"], pu.CONFIG_DESCRIPTOR)
    self.check_gaps(r)

  def test_enumerate_other_address(self):
    for addr in (63, 127, 1):
      with self.subTest(addr=addr):
        self.check_gaps(run(pu.scn_enumerate, new_addr=addr))

  def test_enumerate_host_gaps(self):
    for gap in (10, 11, 13, 17, 40):
      with self.subTest(gap=gap):
        self.check_gaps(run(pu.scn_enumerate, gap=gap))

  def test_enumerate_host_clock_error(self):
    # USB 2.0 7.1.11: a full-speed host or device is within 0.25 %; the chip clock is exact, so the host may
    # be off by that much, and by much more
    for ppm in (-2500, 2500, -5000, 5000, -20000, 20000):
      with self.subTest(ppm=ppm):
        self.check_gaps(run(pu.scn_enumerate, ppm=ppm))

  def test_fastest_reply(self):
    self.assertEqual(run(pu.scn_fastest_reply)["gap"], 2 * pu.P)    # exactly the 2 bit times of 7.1.18.1

  def test_negative(self):
    self.check_gaps(run(pu.scn_negative))

  def test_busy(self):
    self.check_gaps(run(pu.scn_busy))

  def test_retry_after_lost_ack(self):
    self.check_gaps(run(pu.scn_retry))

  def test_bus_reset(self):
    self.check_gaps(run(pu.scn_bus_reset))

  def test_stuffing(self):
    self.check_gaps(run(pu.scn_stuffing))

  def test_host_gaps(self):
    self.check_gaps(run(pu.scn_gaps))

  def test_random_setup_data(self):
    for seed in (1, 2, 3, 4, 5):
      with self.subTest(seed=seed):
        self.check_gaps(run(pu.scn_random, seed=seed, n=100))

  def test_long_packets(self):
    r = run(pu.scn_long)
    self.assertEqual(r["err"], 1 << 7)       # tx_overflow: the words that did not fit were dropped
    self.check_gaps(r)

  def test_bad_status_crc(self):
    self.check_gaps(run(pu.scn_bad_status))


def expected_frame(packet):
  """Words and META (the CRC register) that engine 0 must push for a packet on the line: from the decoded bits."""
  bits = pu.bits_lsb_first([pu.SYNC] + list(packet))
  words = [sum(bits[32 * k + i] << i for i in range(32)) for k in range(len(bits) // 32)]
  crc = pu.crc_reference(bits, 16, 0x8005, 0xFFFF)
  return words + [crc]


class TestReceiver(unittest.TestCase):
  """Engine 0 on its own: every decoded bit counted and every word cut right, whatever the length, the
  stuffing, the host bit phase, and the gap since the last packet. Engine 1 only drains its FIFO here; the
  pushes are logged as they happen so a packet of any length can be checked."""

  async def frames(self, packets, seed, ppm=0):
    import random
    from protocols import Prog
    rnd = random.Random(seed)
    drain = Prog()
    drain.label("main").pull().jmp("always", "main")
    rig = IssRig()
    host = await pu.configure(rig, dev=drain, ppm=ppm)
    log = []
    fifo = rig.chip.txf[1]
    push = fifo.push
    fifo.push = lambda w: (log.append(w & 0xFFFFFFFF), push(w))
    await host.idle(100)
    out = []
    for pkt in packets:
      del log[:]
      host.gap_clocks = 10 + rnd.randrange(8)
      await host.idle(rnd.randrange(40))
      await host.tx(pkt)
      await host.idle(60)
      out.append((pkt, list(log)))
    self.assertEqual(await rig.err(), 0)
    return out

  def test_all_lengths(self):
    import random
    rnd = random.Random(2)
    pkts = []
    for n in range(0, 65):
      fill = (0xFF, 0x00, 0x55, None)[n % 4]
      body = bytes(rnd.randrange(256) if fill is None else fill for _ in range(n))
      pkts.append(pu.data_packet(pu.PID_DATA0 if n % 2 else pu.PID_DATA1, body))
    pkts += [pu.token(pid, a, e) for pid in (pu.PID_IN, pu.PID_OUT, pu.PID_SETUP, pu.PID_SOF)
             for a, e in ((0, 0), (127, 15), (63, 3), (0x55, 5))]
    pkts += [bytes([pu.pid_byte(pid)]) for pid in (pu.PID_ACK, pu.PID_NAK, pu.PID_STALL)]
    for ppm in (0, -2500, 2500, -20000, 20000):
      for pkt, log in asyncio.run(self.frames(pkts, 4, ppm)):
        self.assertEqual(log, expected_frame(pkt), "%d ppm, %s" % (ppm, pkt.hex()))


class TestExample(unittest.TestCase):
  def test_examples_assemble_to_firmware(self):
    for name, words in (("usbfs_rx.asm", pu.build_rx().words()), ("usbfs_dev.asm", pu.build_dev().words())):
      with open(os.path.join(EXAMPLES, name)) as f:
        self.assertEqual(asm.assemble(f.read()), words, name)


if __name__ == "__main__":
  unittest.main()
