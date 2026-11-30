"""Scenarios of protocols_ppm.py on the ISS: RC PPM sum-signal generator and decoder. The same scenarios run on the
RTL in test/test_protocols_ppm.py. Each example assembles to the firmware the scenarios run.

Run: cd sw && python3 -m unittest -v test_protocols_ppm
A full 22.5 ms frame is simulated for the nominal cases; the negative cases use shorter frames (13 ms).
"""

import asyncio
import os
import unittest

import asm
import protocols_ppm as pp
from rig import IssRig

EXAMPLES = os.path.join(os.path.dirname(os.path.abspath(__file__)), "examples")
US = pp.CLK_PER_US
SHORT = 13000  # frame length of the negative cases: the sync gap stays above 2.7 ms for channel sums up to 10 ms


def run(scn, **kw):
  return asyncio.run(scn(IssRig(), **kw))


def statuses(r):
  return [f["status"] for f in r["frames"]]


def pulses_at(intervals, sep=350):
  """(fall, rise) in clocks of pulses whose starts are the running sums of the intervals."""
  t, out = 0, []
  for iv in [0] + list(intervals):
    t += iv * US
    out.append((t, t + sep * US))
  return out


class TestOracles(unittest.TestCase):
  def test_sync_gap_fills_the_frame(self):
    iv = pp.ppm_intervals([[1500] * 8, [1000] * 8])
    self.assertEqual(iv, [1500] * 8 + [10500] + [1000] * 8 + [14500])
    self.assertEqual(sum(iv[:9]), 22500)

  def test_all_channels_at_2000_leave_6500_us(self):
    self.assertEqual(pp.ppm_intervals([[2000] * 8])[-1], 6500)

  def test_decode_ok_and_frame_length(self):
    iv = pp.ppm_intervals([pp.good_frame()]) + [1500]
    r = pp.ppm_decode(pulses_at(iv))
    self.assertEqual(r, [{"status": "ok", "channels": pp.good_frame(), "frame_us": 22500}])

  def test_decode_boundaries_are_inclusive(self):
    iv = pp.ppm_intervals([[1000, 2000] * 4], 15000) + [1500]
    self.assertEqual(statuses({"frames": pp.ppm_decode(pulses_at(iv))}), ["ok"])

  def test_decode_out_of_range(self):
    for bad in (999, 2001, 900, 2600):
      iv = pp.ppm_intervals([[1000, 1000, bad, 1000, 1000, 1000, 1000, 1000]], 14000) + [1500]
      r = pp.ppm_decode(pulses_at(iv))
      self.assertEqual((r[0]["status"], r[0]["channel"], r[0]["us"]), ("out_of_range", 3, bad))

  def test_interval_above_2700_is_the_sync_gap(self):
    iv = [1000] * 3 + [2701] + [1000] * 8 + [3000] + [1500]
    self.assertEqual([f["status"] for f in pp.ppm_decode(pulses_at(iv))], ["channel_count", "ok"])

  def test_missing_sync_gap_gives_16_channels(self):
    iv = [1000] * 16 + [3000, 1500]
    self.assertEqual(pp.ppm_decode(pulses_at(iv))[0], {"status": "channel_count", "count": 16, "frame_us": 19000})

  def test_short_frame_and_bad_separator(self):
    iv = [1000] * 7 + [3000] + [1000] * 8 + [3000, 1500]
    r = pp.ppm_decode(pulses_at(iv))
    self.assertEqual((r[0]["status"], r[0]["count"]), ("channel_count", 7))
    self.assertEqual(statuses({"frames": pp.ppm_decode(pulses_at(iv[8:], sep=450))}), ["bad_separator"])
    self.assertEqual(statuses({"frames": pp.ppm_decode(pulses_at(iv[8:], sep=299))}), ["bad_separator"])

  def test_unfinished_frame_is_not_reported(self):
    self.assertEqual(pp.ppm_decode(pulses_at([1000] * 5)), [])


class TestExamples(unittest.TestCase):
  def test_examples_assemble_to_firmware(self):
    for name, words in (("ppm_tx.asm", pp.ppm_tx_prog()), ("ppm_rx.asm", pp.ppm_rx_prog())):
      with self.subTest(name=name), open(os.path.join(EXAMPLES, name)) as f:
        self.assertEqual(asm.assemble(f.read()), words)


class TestGenerate(unittest.TestCase):
  def test_nominal_frame_22_5_ms(self):
    r = run(pp.scn_ppm_tx)
    self.assertEqual(r["frames"], [{"status": "ok", "channels": [1000, 2000, 1500, 1250, 1750, 1000, 2000, 1500],
                                    "frame_us": 22500}])
    self.assertEqual(r["widths"], [350 * US])

  def test_two_frames_with_sync_gaps(self):
    iv = pp.ppm_intervals([[1000] * 8, [1100] * 8], SHORT)
    r = run(pp.scn_ppm_tx, intervals=iv)
    self.assertEqual([f["frame_us"] for f in r["frames"]], [SHORT, SHORT])
    self.assertEqual(r["frames"][1]["channels"], [1100] * 8)

  def test_out_of_range_channel(self):
    iv = pp.ppm_intervals([[1000, 900, 1000, 1000, 1000, 1000, 1000, 1000], [1000, 1000, 1000, 1000, 2100, 1000, 1000, 1000]],
                          SHORT)
    r = run(pp.scn_ppm_tx, intervals=iv)
    self.assertEqual([(f["status"], f["channel"], f["us"]) for f in r["frames"]],
                     [("out_of_range", 2, 900), ("out_of_range", 5, 2100)])

  def test_missing_sync_gap(self):
    iv = [1000] * 16 + [3000] + [1000] * 8 + [3000]
    r = run(pp.scn_ppm_tx, intervals=iv)
    self.assertEqual(statuses(r), ["channel_count", "ok"])
    self.assertEqual(r["frames"][0]["count"], 16)

  def test_wide_separator_is_rejected(self):
    r = run(pp.scn_ppm_tx, intervals=pp.ppm_intervals([[1000] * 8], SHORT), sep_us=450)
    self.assertEqual((statuses(r), r["widths"]), (["bad_separator"], [450 * US]))

  def test_narrow_and_wide_legal_separators(self):
    for sep in (300, 400):
      r = run(pp.scn_ppm_tx, intervals=pp.ppm_intervals([[1000] * 8], SHORT), sep_us=sep)
      self.assertEqual((statuses(r), r["widths"]), (["ok"], [sep * US]))


class TestDecode(unittest.TestCase):
  def test_nominal_frame_22_5_ms(self):
    r = run(pp.scn_ppm_rx, pulses=pp.rx_pulses(pp.ppm_intervals([[1000, 2000, 1500, 1250, 1750, 1000, 2000, 1500]])))
    self.assertEqual(r["frames"], [{"status": "ok", "channels": [1000, 2000, 1500, 1250, 1750, 1000, 2000, 1500],
                                    "frame_us": 22500}])
    self.assertEqual(r["widths"], [350 * US])

  def test_out_of_range_then_good(self):
    iv = pp.ppm_intervals([[1000, 1000, 1000, 2100, 1000, 1000, 1000, 1000], [1100] * 8], SHORT)
    r = run(pp.scn_ppm_rx, pulses=pp.rx_pulses(iv))
    self.assertEqual([(f["status"], f.get("channel")) for f in r["frames"]], [("out_of_range", 4), ("ok", None)])

  def test_missing_sync_gap(self):
    iv = [1000] * 16 + [3000] + pp.ppm_intervals([[1200] * 8], SHORT)
    r = run(pp.scn_ppm_rx, pulses=pp.rx_pulses(iv))
    self.assertEqual(statuses(r), ["channel_count", "ok"])
    self.assertEqual(r["frames"][0]["count"], 16)

  def test_short_frame(self):
    iv = [1000] * 6 + [3000] + pp.ppm_intervals([[1200] * 8], SHORT)
    r = run(pp.scn_ppm_rx, pulses=pp.rx_pulses(iv))
    self.assertEqual((statuses(r), r["frames"][0]["count"]), (["channel_count", "ok"], 6))

  def test_bad_separator(self):
    iv = pp.ppm_intervals([[1000] * 8], SHORT)
    r = run(pp.scn_ppm_rx, pulses=pp.rx_pulses(iv, sep_us=250))
    self.assertEqual(statuses(r), ["bad_separator"])


if __name__ == "__main__":
  unittest.main()
