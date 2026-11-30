"""Scenarios of protocols_microwire.py on the ISS: Microwire 93LC46 master. The same scenarios run on the RTL in
test/test_protocols_microwire.py. The example assembles to the firmware the scenarios run.

Run: cd sw && python3 -m unittest -v test_protocols_microwire
"""

import asyncio
import os
import unittest

import asm
import protocols_microwire as mw
from rig import IssRig

EXAMPLES = os.path.join(os.path.dirname(os.path.abspath(__file__)), "examples")


def run(**kw):
  return asyncio.run(mw.scn_microwire(IssRig(), **kw))


def reads(r):
  return [x[1:] for x in r["results"] if x[0] == "read"]


def poll_counts(r):
  return [x[1] for x in r["results"] if x[0] == "busy"]


class TestOracles(unittest.TestCase):
  def test_command_bits(self):
    self.assertEqual(mw.mw_bits(("READ", 5)), [1, 1, 0, 0, 0, 0, 1, 0, 1])
    self.assertEqual(mw.mw_bits(("ERASE", 0x3F)), [1, 1, 1, 1, 1, 1, 1, 1, 1])
    self.assertEqual(mw.mw_bits(("EWEN",)), [1, 0, 0, 1, 1, 0, 0, 0, 0])
    self.assertEqual(mw.mw_bits(("EWDS",)), [1, 0, 0, 0, 0, 0, 0, 0, 0])
    self.assertEqual(len(mw.mw_bits(("WRITE", 1, 0))), 25)
    self.assertEqual(mw.mw_bits(("WRITE", 1, 0x8001))[9:], [1] + [0] * 14 + [1])

  def test_words(self):
    self.assertEqual(mw.mw_words(("READ", 5)), [(8 << 27) | (1 << 25), 0b110000101 << 23])
    self.assertEqual(len(mw.mw_words(("WRITE", 1, 2))), 3)
    self.assertEqual(len(mw.mw_words(("WRITE", 1, 2, False))), 2)
    self.assertEqual(len(mw.mw_words(("EWEN",))), 2)


class TestExamples(unittest.TestCase):
  def test_example_assembles_to_firmware(self):
    with open(os.path.join(EXAMPLES, "microwire_master.asm")) as f:
      self.assertEqual(asm.assemble(f.read()), mw.microwire_prog())


class TestMaster(unittest.TestCase):
  def test_read_back_preloaded_words(self):
    r = run(ops=mw.MW_SEQ)
    self.assertEqual(reads(r), [(True, 0x1234), (True, 0xBEEF), (True, 0x0F0F)])
    self.assertEqual(r["errors"], [])

  def test_enable_write_read_erase(self):
    r = run()
    self.assertEqual(reads(r), [(True, 0xA55A), (True, 0x0001), (True, 0x0F0F), (True, 0xFFFF)])
    self.assertEqual(r["mem"][5], 0xFFFF)
    self.assertEqual(r["mem"][63], 1)
    self.assertFalse(r["we"])
    self.assertEqual(r["errors"], [])

  def test_ready_poll_sees_busy_during_the_write_cycle(self):
    r = run(ops=[("EWEN",), ("WRITE", 2, 3)])
    self.assertEqual(poll_counts(r), [True])

  def test_write_and_erase_rejected_while_disabled(self):
    r = run(ops=mw.MW_DISABLED)
    self.assertEqual(poll_counts(r)[:2], [False, False])
    self.assertEqual(reads(r)[:2], [(True, 0xFFFF), (True, 0xFFFF)])
    self.assertEqual(r["log"][1:3], [("rejected", "WRITE", 7), ("rejected", "ERASE", 7)])
    self.assertEqual(reads(r)[2:], [(True, 0x1234), (True, 0x1234)])
    self.assertEqual(r["mem"][7], 0x1234)
    self.assertEqual(r["log"][-2:], [("rejected", "WRITE", 7), ("read", 7)])

  def test_absent_device_reads_floating_high(self):
    r = run(ops=mw.MW_SEQ + [("WRITE", 1, 2)], present=False)
    self.assertEqual(r["results"], [("read", False, 0xFFFF)] * 3 + [("busy", False)])

  def test_command_during_write_cycle_is_ignored_and_flagged(self):
    r = run(ops=[("EWEN",), ("WRITE", 3, 0x5555, False), ("READ", 3)])
    self.assertEqual(r["errors"], ["command while busy"])
    self.assertEqual(reads(r), [(False, 0xFFFF)])
    self.assertEqual(r["mem"][3], 0x5555)

  def test_sk_faster_than_250ns_is_flagged(self):
    r = run(ops=mw.MW_SEQ, h=7)
    self.assertEqual(r["errors"], ["SK high", "SK low"])

  def test_nominal_timing_has_no_flags(self):
    self.assertEqual(run(ops=mw.MW_SEQ)["errors"], [])


if __name__ == "__main__":
  unittest.main()
