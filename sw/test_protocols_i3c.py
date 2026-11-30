"""Scenarios of protocols_i3c.py on the ISS: MIPI I3C Basic SDR controller, with the target model and the
bus monitor checked on their own. The same scenarios run on the RTL in test/test_protocols_i3c.py.

Run: cd sw && python3 -m unittest -v test_protocols_i3c
"""

import asyncio
import os
import unittest

import asm
import disasm
import protocols_i3c as pi
from rig import IssRig

MALFORMED = ["repeated START inside an address header", "controller drove SDA high in an address header",
                         "SCL low below tLOW_OD"]
D, SA = pi.TARGET_DYNAMIC, pi.TARGET_STATIC
SETDASA_LOG = ["S", ("A", 0x7E, "W", 1), ("W", 0x87, 1), "Sr", ("A", SA, "W", 1), ("W", D << 1, 1), "P"]
EXAMPLE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "examples", "i3c_controller.asm")


def run(**kw):
  return asyncio.run(pi.scn_i3c(IssRig(), **kw))


def wave(rows):
  """Feed (cycles, sda, scl, controller oe, controller out, target oe, target out) rows to a monitor."""
  mon, prev, t = pi.I3cMonitor(), (1, 1), 0
  for n, sda, scl, c_oe, c_out, t_oe, t_out in rows:
    for _ in range(n):
      mon.step(t, prev, (sda, scl), (c_oe, c_out), (t_oe, t_out))
      prev, t = (sda, scl), t + 1
  return mon


def frame(addr, byte, od_low=14, od_high=6, drive_high=False, t=None, ack=True):
  """Idle, START, a header (addr7 and W), the ACK clock, one write byte with its T bit, STOP."""
  rows = [(70, 1, 1, 0, 1, 0, 1), (4, 0, 1, 1, 0, 0, 1)]
  header = addr << 1
  for i in range(7, -1, -1):
    b = (header >> i) & 1
    oe, out = (1, 1) if (b and drive_high) else (int(b == 0), 0)
    rows += [(od_low, b, 0, oe, out, 0, 1), (od_high, b, 1, oe, out, 0, 1)]
  a = 0 if ack else 1
  rows += [(od_low, a, 0, 0, 1, int(ack), 0), (od_high, a, 1, 0, 1, int(ack), 0)]
  tb = pi.t_bit(byte) if t is None else t
  for i in range(7, -1, -1):
    b = (byte >> i) & 1
    rows += [(8, b, 0, 1, b, 0, 1), (7, b, 1, 1, b, 0, 1)]
  rows += [(8, tb, 0, 1, tb, 0, 1), (7, tb, 1, 1, tb, 0, 1)]
  rows += [(4, 0, 0, 1, 0, 0, 1), (5, 0, 1, 1, 0, 0, 1), (70, 1, 1, 0, 1, 0, 1)]
  return rows


class TestOracles(unittest.TestCase):
  def test_t_bit_is_odd_parity(self):
    self.assertEqual([pi.t_bit(b) for b in (0x00, 0x01, 0x03, 0xFF, 0xFC, 0x87, 0x12)], [1, 0, 1, 1, 1, 1, 1])
    for b in range(256):
      self.assertEqual((bin(b).count("1") + pi.t_bit(b)) % 2, 1)

  def test_command_words(self):
    self.assertEqual(pi.i3c_cmd(pi.SEND_OD, 0xFC), (3 << 29) | (0xFC << 20))
    self.assertEqual(pi.i3c_cmd(pi.RECV, 0, 1), (5 << 29) | (1 << 28))

  def test_scl_rates(self):
    self.assertAlmostEqual(1e3 / ((pi.PP_LOW + pi.PP_HIGH) * pi.CLK_NS), 4.0)
    self.assertAlmostEqual(1e3 / ((pi.OD_LOW + pi.OD_HIGH) * pi.CLK_NS), 3.0)
    self.assertGreaterEqual(pi.OD_LOW * pi.CLK_NS, pi.T_LOW_OD)
    self.assertGreaterEqual(min(pi.PP_LOW, pi.PP_HIGH, pi.OD_HIGH) * pi.CLK_NS, pi.T_DIG_H)

  def test_firmware_fits(self):
    self.assertLessEqual(len(pi.i3c_prog()), 256)


class TestMonitor(unittest.TestCase):
  def test_clean_frame(self):
    mon = wave(frame(0x7E, 0x87))
    self.assertEqual(mon.violations, [])
    self.assertEqual(mon.events, ["S", ("A", 0x7E, "W", 1), ("W", 0x87, 1), "P"])
    self.assertEqual(mon.rates(), {"od": (14, 6), "pp": (8, 7)})

  def test_open_drain_low_time(self):
    mon = wave(frame(0x7E, 0x87, od_low=10))
    self.assertEqual(set(mon.violations), {"SCL low below tLOW_OD"})

  def test_push_pull_high_in_header(self):
    mon = wave(frame(0x7E, 0x87, drive_high=True))
    self.assertIn("controller drove SDA high in an address header", mon.violations)

  def test_parity(self):
    mon = wave(frame(0x7E, 0x87, t=0))
    self.assertEqual(mon.violations, ["parity"])

  def test_nack_then_clock(self):
    mon = wave(frame(0x7E, 0x87, ack=False))
    self.assertEqual(mon.events[:2], ["S", ("A", 0x7E, "W", 0)])
    self.assertIn("clock after a NACK or the end of a read", mon.violations)


class TestExample(unittest.TestCase):
  def test_example_assembles_to_the_firmware(self):
    with open(EXAMPLE) as f:
      self.assertEqual(asm.assemble(f.read()), pi.i3c_prog())

  def test_disassembler_round_trip(self):
    self.assertEqual(asm.assemble(disasm.render(pi.i3c_prog())), pi.i3c_prog())


class TestController(unittest.TestCase):
  def test_setdasa_write_read(self):
    r = run()
    self.assertEqual(r["log"], SETDASA_LOG + [
      "S", ("A", D, "W", 1), ("W", 0x00, 1), ("W", 0xA5, 1), ("W", 0x5A, 1), ("W", 0xFF, 1),
      "Sr", ("A", D, "R", 1), ("R", 0x12, "cont"), ("R", 0x80, "cont"), ("R", 0x00, "cont"), ("R", 0xE7, "end"), "P"])
    self.assertEqual(r["dynamic"], D)
    self.assertEqual(r["written"], [0x00, 0xA5, 0x5A, 0xFF])
    self.assertEqual(r["results"][-4:], [("R", 0x12, 1), ("R", 0x80, 1), ("R", 0x00, 1), ("R", 0xE7, 0)])
    self.assertEqual(r["rates"], {"od": (14, 6), "pp": (8, 7)})

  def test_unassigned_address_is_nacked(self):
    r = run(ops=[("S",), ("A", D, "W"), ("P",)])
    self.assertEqual(r["log"], ["S", ("A", D, "W", 0), "P"])
    r = run(ops=[("S",), ("A", SA, "W"), ("P",)])
    self.assertEqual(r["log"], ["S", ("A", SA, "W", 0), "P"])

  def test_wrong_static_address_in_setdasa(self):
    r = run(ops=[("S",), ("A", 0x7E, "W"), ("B", 0x87), ("Sr",), ("A", 0x33, "W"), ("P",), ("S",), ("A", D, "W"), ("P",)])
    self.assertEqual(r["log"], ["S", ("A", 0x7E, "W", 1), ("W", 0x87, 1), "Sr", ("A", 0x33, "W", 0), "P",
                                "S", ("A", D, "W", 0), "P"])
    self.assertIsNone(r["dynamic"])

  def test_bad_parity_is_reported_and_dropped(self):
    r = run(ops=pi.SETDASA_OPS + [("S",), ("A", D, "W"), ("B", 0x11), ("B", 0x22, True), ("B", 0x33), ("P",)],
            violations=["parity"])
    self.assertEqual(r["log"][-4:], [("W", 0x11, 1), ("W", 0x22, 0), ("W", 0x33, 1), "P"])
    self.assertEqual(r["written"], [0x11, 0x33])
    self.assertEqual(r["parity_errors"], 1)

  def test_controller_ends_the_read_with_stop(self):
    r = run(ops=pi.SETDASA_OPS + [("S",), ("A", D, "R"), ("R", 4, True), ("P",)], reply=(1, 2, 3, 4, 5, 6))
    self.assertEqual(r["log"][-8:], ["S", ("A", D, "R", 1), ("R", 1, "cont"), ("R", 2, "cont"), ("R", 3, "cont"),
                                     ("R", 4, "term"), "Sr", "P"])

  def test_controller_ends_the_read_with_a_header(self):
    r = run(ops=pi.SETDASA_OPS + [("S",), ("A", D, "R"), ("R", 2, True), ("A", D, "W"), ("B", 0x5A), ("P",)],
            reply=(1, 2, 3))
    self.assertEqual(r["log"][-5:], [("R", 2, "term"), "Sr", ("A", D, "W", 1), ("W", 0x5A, 1), "P"])
    self.assertEqual(r["written"], [0x5A])

  def test_extra_repeated_start_after_termination_is_malformed(self):
    r = run(ops=pi.SETDASA_OPS + [("S",), ("A", D, "R"), ("R", 2, True), ("Sr",), ("A", D, "R"), ("R", 1, True), ("P",)],
            reply=(1, 2, 3, 4, 5, 6), violations=MALFORMED)
    self.assertEqual(r["log"].count("Sr"), 4)

  def test_target_ends_before_the_controller(self):
    r = run(ops=pi.SETDASA_OPS + [("S",), ("A", D, "R"), ("R", 4), ("P",)], reply=(0xAA, 0x55))
    self.assertEqual(r["log"][-4:], [("A", D, "R", 1), ("R", 0xAA, "cont"), ("R", 0x55, "end"), "P"])
    self.assertEqual(r["results"][-4:], [("R", 0xAA, 1), ("R", 0x55, 0), ("R", None), ("R", None)])

  def test_read_terminated_twice_into_headers(self):
    r = run(ops=pi.SETDASA_OPS + [("S",), ("A", D, "R"), ("R", 2, True), ("A", D, "R"), ("R", 2, True), ("P",)],
            reply=(1, 2, 3, 4, 5, 6))
    self.assertEqual(r["log"][-9:], [("A", D, "R", 1), ("R", 1, "cont"), ("R", 2, "term"), "Sr", ("A", D, "R", 1),
                                     ("R", 3, "cont"), ("R", 4, "term"), "Sr", "P"])


if __name__ == "__main__":
  unittest.main()
