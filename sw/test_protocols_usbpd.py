"""Scenarios of protocols_usbpd.py on the ISS: USB Power Delivery BMC physical layer, source and sink. The same
scenarios run on the RTL in test/test_protocols_usbpd.py. Each example assembles to the firmware the scenarios run.

Run: cd sw && python3 -m unittest -v test_protocols_usbpd
A scenario simulates 0.4 to 1.4 ms of chip time.
"""

import asyncio
import os
import unittest

import asm
import protocols_usbpd as pd
from rig import IssRig

EXAMPLES = os.path.join(os.path.dirname(os.path.abspath(__file__)), "examples")
CAP = pd.SOURCE_CAP
BITS = pd.pd_bits(CAP)


def run(scn, **kw):
  return asyncio.run(scn(IssRig(), **kw))


def line_edges(bits, ui=pd.UI):
  """Edge list of the BMC waveform of bits, written without the firmware or the PdSource model."""
  t, level, out = 0, 0, []
  for b in bits:
    level ^= 1
    out.append((t, level))
    if b:
      level ^= 1
      out.append((t + ui // 2, level))
    t += ui
  return out


class TestOracles(unittest.TestCase):
  def test_crc32_check_value(self):
    self.assertEqual(pd.pd_crc(b"123456789").hex(), "2639f4cb")

  def test_symbol_tables(self):
    self.assertEqual(len(set(pd.DATA_SYMBOLS)), 16)
    ks = {pd.SYNC1, pd.SYNC2, pd.SYNC3, pd.RST1, pd.RST2, pd.EOP_K}
    self.assertEqual(len(ks), 6)
    self.assertFalse(ks & set(pd.DATA_SYMBOLS))

  def test_source_capabilities_bytes(self):
    # header 0x27A1: two objects, MessageID 3, source, revision 3.0, DFP, type 1; PDO 5 V 3 A and 9 V 3 A
    self.assertEqual(CAP.hex(), "a1272c9101202cd10200")
    self.assertEqual(pd.pd_header(1, 2, 3), 0x27A1)
    self.assertEqual(pd.pdo_fixed(5000, 3000) & 0x3FFFFFFF, (100 << 10) | 300)

  def test_goodcrc_bytes(self):
    self.assertEqual(pd.goodcrc(3).hex(), "8106")

  def test_packet_layout(self):
    self.assertEqual(len(BITS), 64 + 20 + 14 * 10 + 5)
    self.assertEqual(BITS[:4], [0, 1, 0, 1])
    self.assertEqual(BITS[62:64], [0, 1])
    self.assertEqual(BITS[64:69], [0, 0, 0, 1, 1])
    self.assertEqual(BITS[79:84], [1, 0, 0, 0, 1])
    self.assertEqual(BITS[-5:], [1, 0, 1, 1, 0])

  def test_parse_round_trip(self):
    r = pd.pd_parse(BITS)
    self.assertEqual((r["status"], r["nobj"], r["msgid"], r["mtype"], r["preamble"]), ("ok", 2, 3, 1, 64))
    self.assertEqual(r["objects"], [pd.PDO_5V, pd.PDO_9V])

  def test_parse_rejects(self):
    self.assertEqual(pd.pd_parse(pd.pd_bits(CAP, crc=bytes(4)))["status"], "crc_error")
    self.assertEqual(pd.pd_parse(BITS[:-5])["status"], "no_eop")
    self.assertEqual(pd.pd_parse(BITS[:90] + [0] * 5 + BITS[95:])["status"], "bad_symbol")
    self.assertEqual(pd.pd_parse(pd.pd_bits(CAP, sop=(pd.SYNC1,) * 4))["status"], "no_sop")
    self.assertEqual(pd.pd_parse(pd.pd_bits(b"\x01\x00"[:1], crc=b""))["status"], "short")
    flipped = list(BITS)
    flipped[100] ^= 1
    self.assertIn(pd.pd_parse(flipped)["status"], ("crc_error", "bad_symbol"))

  def test_parse_flags_a_broken_preamble(self):
    r = pd.pd_parse([0, 0, 1, 1] + BITS[4:])
    self.assertEqual((r["status"], r["preamble_ok"]), ("ok", False))

  def test_bmc_decode_of_a_waveform(self):
    bits, short, long_ = pd.bmc_decode(line_edges(BITS))
    self.assertEqual(bits[:len(BITS) - 1], BITS[:-1])
    self.assertEqual((short, long_), ([100], [200]))

  def test_unit_interval_limits(self):
    self.assertEqual(pd.CLK // pd.UI, 300000)
    self.assertTrue(pd.UI_MIN <= pd.UI <= pd.UI_MAX)
    self.assertEqual((pd.CLK // pd.UI_MAX, pd.CLK // pd.UI_MIN), (270270, 329670))


class TestExamples(unittest.TestCase):
  def test_examples_assemble_to_firmware(self):
    for name, words in (("usbpd_phy.asm", pd.usbpd_phy_prog().words()), ("usbpd_gen.asm", pd.usbpd_gen_prog().words())):
      with self.subTest(name=name), open(os.path.join(EXAMPLES, name)) as f:
        self.assertEqual(asm.assemble(f.read()), words)


class TestSource(unittest.TestCase):
  def test_source_capabilities_and_goodcrc(self):
    r = run(pd.scn_pd_source)
    sent = r["sent"]
    self.assertEqual((sent["status"], sent["preamble"], sent["short"], sent["long"]), ("ok", 64, [100], [200]))
    self.assertEqual(sent["objects"], [pd.PDO_5V, pd.PDO_9V])
    self.assertEqual((r["reply"]["status"], r["reply"]["mtype"], r["reply"]["nobj"], r["reply"]["msgid"]), ("ok", 1, 0, 3))

  def test_no_reply_times_out(self):
    self.assertEqual(run(pd.scn_pd_source, reply="none")["reply"], {"status": "no_frame"})

  def test_reply_with_bad_crc_is_rejected(self):
    self.assertEqual(run(pd.scn_pd_source, reply="bad_crc")["reply"]["status"], "crc_error")

  def test_reply_with_wrong_message_id_is_visible(self):
    r = run(pd.scn_pd_source, reply="wrong_id")
    self.assertEqual((r["reply"]["status"], r["reply"]["msgid"]), ("ok", 2))

  def test_empty_message(self):
    data = pd.pd_bytes(pd.pd_header(7, 0, 1))  # a control message: header only
    r = run(pd.scn_pd_source, data=data)
    self.assertEqual((r["sent"]["nobj"], r["sent"]["mtype"], r["reply"]["msgid"]), (0, 7, 1))

  def test_seven_objects(self):
    data = pd.pd_bytes(pd.pd_header(1, 7, 6), [pd.pdo_fixed(5000 + 1000 * i, 1500) for i in range(7)])
    r = run(pd.scn_pd_source, data=data)
    self.assertEqual((r["sent"]["nobj"], len(r["sent"]["objects"]), r["reply"]["msgid"]), (7, 7, 6))


class TestSink(unittest.TestCase):
  def test_goodcrc_answer(self):
    r = run(pd.scn_pd_sink)
    self.assertEqual((r["received"]["status"], r["received"]["objects"]), ("ok", [pd.PDO_5V, pd.PDO_9V]))
    a = r["answer"]
    self.assertEqual((a["status"], a["mtype"], a["nobj"], a["msgid"], a["power_role"], a["data_role"]),
                     ("ok", 1, 0, 3, 0, 0))
    self.assertEqual((a["short"], a["long"]), ([100], [200]))

  def test_crc_error_gets_no_answer(self):
    r = run(pd.scn_pd_sink, bits=pd.pd_bits(CAP, crc=bytes(4)))
    self.assertEqual((r["received"]["status"], r["answer"]), ("crc_error", None))

  def test_missing_eop_gets_no_answer(self):
    r = run(pd.scn_pd_sink, bits=BITS[:-5])
    self.assertEqual((r["received"]["status"], r["answer"]), ("no_eop", None))

  def test_bad_symbol_gets_no_answer(self):
    r = run(pd.scn_pd_sink, bits=BITS[:90] + [0] * 5 + BITS[95:])
    self.assertEqual((r["received"]["status"], r["answer"]), ("bad_symbol", None))

  def test_no_sop_gets_no_answer(self):
    r = run(pd.scn_pd_sink, bits=pd.pd_bits(CAP, sop=(pd.SYNC1,) * 4))
    self.assertEqual((r["received"]["status"], r["answer"]), ("no_sop", None))

  def test_goodcrc_is_not_acknowledged(self):
    r = run(pd.scn_pd_sink, data=pd.goodcrc(2))
    self.assertEqual((r["received"]["status"], r["answer"]), ("ok", None))

  def test_rate_limits_of_the_specification(self):
    for ui in (pd.UI_MAX, pd.UI_MIN):
      with self.subTest(ui=ui):
        r = run(pd.scn_pd_sink, ui=ui)
        self.assertEqual((r["received"]["status"], r["answer"]["status"]), ("ok", "ok"))

  def test_rate_far_outside_is_not_decoded(self):
    for ui in (120, 270):
      with self.subTest(ui=ui):
        r = run(pd.scn_pd_sink, ui=ui)
        self.assertEqual((r["received"]["status"], r["answer"]), ("no_sop", None))

  def test_short_preamble_still_decodes(self):
    r = run(pd.scn_pd_sink, bits=pd.pd_bits(CAP, preamble=16))
    self.assertEqual((r["received"]["status"], r["received"]["preamble"]), ("ok", 16))


if __name__ == "__main__":
  unittest.main()
