"""Scenarios of protocols_irig.py on the ISS: IRIG-B (B00x, DC level shift) generator and reader. The same scenarios
run on the RTL in test/test_protocols_irig.py. Each example assembles to the firmware the scenarios run.

Run: cd sw && python3 -m unittest -v test_protocols_irig
A scenario simulates two frames (about 1.4 million clocks).
"""

import asyncio
import os
import unittest

import asm
import protocols_irig as ir
from rig import IssRig

EXAMPLES = os.path.join(os.path.dirname(os.path.abspath(__file__)), "examples")
T = (26, 331, 12, 34, 56)


def run(scn, **kw):
  return asyncio.run(scn(IssRig(), **kw))


def statuses(r):
  return [f["status"] for f in r["frames"]]


def with_symbols(frame, **changes):
  f = list(frame)
  for pos, value in changes.items():
    f[int(pos[1:])] = value
  return f


class TestOracles(unittest.TestCase):
  def test_markers(self):
    f = ir.irig_pack(*T)
    self.assertEqual([i for i, s in enumerate(f) if s == 2], [0, 9, 19, 29, 39, 49, 59, 69, 79, 89, 99])
    self.assertEqual(len(f), 100)

  def test_time_fields(self):
    f = ir.irig_pack(*T)
    self.assertEqual(f[1:5], [0, 1, 1, 0])  # seconds units 6
    self.assertEqual(f[5:9], [0, 1, 0, 1])  # index mark, tens 5 (1 + 4)
    self.assertEqual(f[10:14], [0, 0, 1, 0])  # minutes units 4
    self.assertEqual(f[15:18], [1, 1, 0])  # minutes tens 3
    self.assertEqual(f[20:24], [0, 1, 0, 0])  # hours units 2
    self.assertEqual(f[25:27], [1, 0])  # hours tens 1
    self.assertEqual(f[30:34], [1, 0, 0, 0])  # day units 1
    self.assertEqual(f[35:39], [1, 1, 0, 0])  # day tens 3
    self.assertEqual(f[40:42], [1, 1])  # day hundreds 3
    self.assertEqual(f[50:54], [0, 1, 1, 0])  # year units 6
    self.assertEqual(f[55:59], [0, 1, 0, 0])  # year tens 2

  def test_straight_binary_seconds(self):
    f = ir.irig_pack(26, 1, 1, 0, 0)
    sbs = sum(f[80 + k] << k for k in range(9)) + (sum(f[90 + k] << k for k in range(8)) << 9)
    self.assertEqual(sbs, 3600)

  def test_round_trip(self):
    self.assertEqual(ir.irig_decode(ir.irig_pack(*T)), {"status": "ok", "year": 26, "day": 331, "time": (12, 34, 56)})
    self.assertEqual(ir.irig_decode(ir.irig_pack(0, 1, 0, 0, 0))["day"], 1)
    self.assertEqual(ir.irig_decode(ir.irig_pack(99, 366, 23, 59, 59))["time"], (23, 59, 59))

  def test_decode_rejects(self):
    f = ir.irig_pack(*T)
    self.assertEqual(ir.irig_decode(f[:99])["status"], "length_error")
    self.assertEqual(ir.irig_decode(with_symbols(f, p5=3))["status"], "width_error")
    self.assertEqual(ir.irig_decode(with_symbols(f, p19=1))["status"], "marker_error")
    self.assertEqual(ir.irig_decode(with_symbols(f, p7=2))["status"], "marker_error")
    self.assertEqual(ir.irig_decode(with_symbols(f, p5=1))["status"], "index_error")
    self.assertEqual(ir.irig_decode(with_symbols(f, p1=1, p2=1, p3=1, p4=1))["status"], "bcd_error")  # seconds units 15
    self.assertEqual(ir.irig_decode(with_symbols(f, p1=0, p2=1, p3=0, p4=1))["status"], "bcd_error")  # seconds units 10
    self.assertEqual(ir.irig_decode(with_symbols(f, p15=0, p16=1, p17=1))["status"], "range_error")  # minutes 64
    self.assertEqual(ir.irig_decode(with_symbols(f, p80=1 - f[80]))["status"], "sbs_error")

  def test_scan_frames(self):
    s = ir.stream(ir.FRAMES)
    self.assertEqual(ir.scan_frames(s), ir.FRAMES)
    self.assertEqual(ir.scan_frames(s[1:]), ir.FRAMES[1:])  # without the P0 before the first frame
    self.assertEqual(ir.scan_frames([0] * 300), [])


class TestExamples(unittest.TestCase):
  def test_examples_assemble_to_firmware(self):
    for name, words in (("irig_tx.asm", ir.irig_tx_prog()), ("irig_rx.asm", ir.irig_rx_prog())):
      with self.subTest(name=name), open(os.path.join(EXAMPLES, name)) as f:
        self.assertEqual(asm.assemble(f.read()), words)


class TestTransmit(unittest.TestCase):
  def test_two_frames_across_midnight(self):
    r = run(ir.scn_irig_tx)
    self.assertEqual([f["time"] for f in r["frames"]], [(23, 59, 58), (23, 59, 59)])
    self.assertEqual(statuses(r), ["ok", "ok"])
    self.assertEqual(r["period"], [6000])
    self.assertEqual(r["widths"], [1200, 3000, 4800])

  def test_new_year_fields(self):
    r = run(ir.scn_irig_tx, frames=ir.irig_run((99, 366, 23, 59, 59), 1) + [ir.irig_pack(0, 1, 0, 0, 0)])
    self.assertEqual([(f["year"], f["day"]) for f in r["frames"]], [(99, 366), (0, 1)])


class TestReceive(unittest.TestCase):
  def test_two_frames(self):
    r = run(ir.scn_irig_rx)
    self.assertEqual([f["time"] for f in r["frames"]], [(23, 59, 58), (23, 59, 59)])
    self.assertEqual(statuses(r), ["ok", "ok"])

  def test_over_wide_pulse(self):
    f = ir.irig_pack(*T)
    r = run(ir.scn_irig_rx, frames=[with_symbols(f, p5=3), ir.irig_pack(*ir.irig_next(T))])
    self.assertEqual(statuses(r), ["width_error", "ok"])

  def test_missing_marker(self):
    f = ir.irig_pack(*T)
    r = run(ir.scn_irig_rx, frames=[with_symbols(f, p39=1), ir.irig_pack(*ir.irig_next(T))])
    self.assertEqual(statuses(r), ["marker_error", "ok"])

  def test_invalid_bcd_and_range(self):
    f = ir.irig_pack(*T)
    r = run(ir.scn_irig_rx, frames=[with_symbols(f, p1=0, p2=1, p3=0, p4=1), with_symbols(f, p15=0, p16=1, p17=1)])
    self.assertEqual(statuses(r), ["bcd_error", "range_error"])

  def test_frame_reference_lost(self):
    f = ir.irig_pack(*T)
    g = ir.irig_pack(*ir.irig_next(T))
    r = run(ir.scn_irig_rx, frames=[with_symbols(f, p0=1), g])
    self.assertEqual(statuses(r), ["ok"])  # the first frame has no Pr, so only the second is found
    self.assertEqual(r["frames"][0]["time"], ir.irig_next(T)[2:])


if __name__ == "__main__":
  unittest.main()
