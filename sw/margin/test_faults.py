"""M3 on the ISS: certifier labels of the faulty tables and the independent decoders' verdicts.

Run: cd sw && python3 -m unittest margin.test_faults
"""

import unittest

import lct
from margin import faults as f
from margin.driver import iss_rig, solve

CAUSE = {
  "usb_drop_stuff": "stuff_bound", "usb_extra_stuff": "round_trip", "usb_stuff_after_5": "round_trip",
  "usb_stuff_after_7": "stuff_bound", "usb_flip_symbol": "round_trip", "usb_stuff_wrong_value": "stuff_bound",
  "usb_stuff_k0": "liveness", "usb_eop_short": "eop", "usb_eop_long": "eop",
  "can_drop_stuff": "stuff_bound", "can_stuff_after_4": "round_trip", "can_stuff_after_6": "stuff_bound",
  "man_first_half": "mid_bit", "man_second_half": "mid_bit", "man_swap_polarity": "round_trip",
}


class TestLabels(unittest.TestCase):
  def test_clean_tables_certify(self):
    for fault in f.make_catalogue():
      cert = lct.certify(fault.clean)
      if fault.family != "manchester":
        self.assertTrue(cert["round_trip"].ok and cert["liveness"].ok, fault.clean.name)

  def test_causes(self):
    for fault in f.make_catalogue():
      lab = f.label(fault)
      self.assertTrue(lab["accepted"], fault.id)
      self.assertEqual(lab["causes"], [CAUSE[fault.id]], fault.id)

  def test_run_bounds(self):
    runs = {fault.id: f.label(fault)["run"] for fault in f.make_catalogue()}
    self.assertEqual((runs["usb_stuff_after_7"], runs["usb_stuff_after_5"]), (8, 6))
    self.assertEqual((runs["can_stuff_after_6"], runs["can_stuff_after_4"]), (6, 4))
    self.assertIsNone(runs["usb_stuff_wrong_value"])

  def test_rejects(self):
    labs = {x.id: f.label(x) for x in f.candidate_rejects()}
    self.assertFalse(any(l["accepted"] for l in labs.values()))
    self.assertEqual(labs["usb_unreachable_entry"]["reason"], "breaks nothing")
    self.assertEqual(labs["usb_wrong_stuff_k0"]["causes"], ["stuff_bound", "liveness"])

  def test_witnesses(self):
    lab = f.label(f.by_id("usb_stuff_after_7"))
    bits = lab["rules"][0][2]["bits"]
    self.assertEqual(bits, [0] + [1] * 7)
    lab = f.label(f.by_id("can_stuff_after_6"))
    self.assertEqual(lab["rules"][0][2]["bits"], [0] * 6)


class TestIssEvidence(unittest.TestCase):
  def test_clean_decodes(self):
    for fam in ("usb", "can", "manchester"):
      f.clean_verdict(fam, solve(f.run_clean(iss_rig(), fam)))

  def test_faults_reported(self):
    for fault in f.make_catalogue():
      f.verdict(fault, solve(f.run_fault(iss_rig(), fault)))


if __name__ == "__main__":
  unittest.main()
