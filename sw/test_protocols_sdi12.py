"""Scenarios of protocols_sdi12.py on the ISS: SDI-12 data recorder and sensor. The same scenarios run on the
RTL in test/test_protocols_sdi12.py.

Run: cd sw && python3 -m unittest -v test_protocols_sdi12
A scenario simulates tens to hundreds of milliseconds of line time (1 ms is 60 000 clocks), so the scenarios
take one to five minutes each on the ISS. The nine-attempt scenario with no sensor (about 0.8 s of line
time) runs only when SDI12_SLOW is set.
"""

import asyncio
import os
import unittest

import asm
import disasm
import protocols_sdi12 as sd
from rig import IssRig

EXAMPLES = os.path.join(os.path.dirname(os.path.abspath(__file__)), "examples")


def run(scn, **kw):
  return asyncio.run(scn(IssRig(), **kw))


class FakeRig:
  def __init__(self):
    self.devices, self.t, self.uio_oe, self.uio_out = [], 0, 0, 0

  def drive_uio(self, bit, val):
    pass


def hand_made_line(frames):
  """Chip drive logs built bit by bit from [(t_on, [(char, bad parity)], break clocks or None, t_off)];
  a break is followed by 400 000 clocks of marking."""
  line = sd.SdiLine(FakeRig())
  for t_on, chars, brk, t_off in frames:
    line.chip_oe += [(t_on, True)]
    t = t_on
    bits = []
    if brk:
      line.chip_sp += [(t, True), (t + brk, False)]
      t += brk + 400000
    for ch, bad in chars:
      bits += sd.frame_bits(ch, bad_parity=bad)
    start = None
    for b in bits + [1]:
      if b == 0 and start is None:
        start = t
      if b == 1 and start is not None:
        line.chip_sp += [(start, True), (t, False)]
        start = None
      t += sd.BIT
    line.chip_oe += [(t_off, False)]
  line.t = frames[-1][3] + 10
  return line


class TestOracles(unittest.TestCase):
  def test_crc_examples_of_the_standard(self):
    # Section 4.4.12.3 and 6.2: responses with their CRC characters
    for body, crc in (("0+3.14", "OqZ"), ("0+3.14+2.718+1.414", "Ipz"), ("0+1.11+2.22+3.33+4.44+5.55+6.66", "I]q"),
                      ("0,CU,degrees C,average air temperature,calibration data,40,1235;", "@|e")):
      self.assertEqual(sd.crc_text(sd.sdi_crc(body)), crc, body)

  def test_crc_unit_equivalence(self):
    """The lane's MSB-first register with polynomial 0x8005, fed LSB first, is the bit reversal of the standard's."""
    for body in ("0+3.14", "0", "0+1.11+2.22"):
      reg = 0
      for ch in body.encode():
        for i in range(8):
          fb = ((ch >> i) & 1) ^ (reg >> 15)
          reg = (reg << 1) & 0xFFFF
          if fb:
            reg ^= 0x8005
      self.assertEqual(int(format(reg, "016b")[::-1], 2), sd.sdi_crc(body))

  def test_character_frame(self):
    self.assertEqual(sd.frame_bits("0"), [0, 0, 0, 0, 0, 1, 1, 0, 0, 1])  # 0x30: even parity bit 0
    self.assertEqual(sd.frame_bits("M"), [0, 1, 0, 1, 1, 0, 0, 1, 0, 1])  # 0x4D has four ones
    self.assertEqual(sd.frame_bits("1")[8], 1)  # 0x31 has three ones
    self.assertEqual(sd.frame_bits("!", bad_parity=True)[8], 1)

  def test_sensor_grammar(self):
    r, crc = sd.sensor_response("0", "", False)
    self.assertEqual(r, "0\r\n")
    r, crc = sd.sensor_response("3", "MC", False)
    self.assertEqual((r, crc), ("30001\r\n", True))
    r, crc = sd.sensor_response("3", "D0", crc)
    self.assertEqual(r, "3+3.14" + sd.crc_text(sd.sdi_crc("3+3.14")) + "\r\n")
    r, crc = sd.sensor_response("3", "M", crc)
    self.assertEqual(sd.sensor_response("3", "D0", crc)[0], "3+3.14\r\n")
    self.assertEqual(sd.sensor_response("0", "I", False)[0], "0" + sd.IDENT + "\r\n")
    self.assertEqual(len(sd.IDENT), 2 + 8 + 6 + 3)
    self.assertIsNone(sd.sensor_response("0", "X", False)[0])

  def test_decoder_on_a_hand_made_waveform(self):
    line = hand_made_line([(1000, [("0", False), ("!", False)], 12 * sd.ms(1), 6000000),
                           (7000000, [("0", False), ("I", True)], None, 9000000)])
    a, b = sd.decode_chip(line, 9100000)
    self.assertEqual((a["break"], a["text"], a["parity_ok"], a["stop_ok"]), (12 * sd.ms(1), "0!", True, True))
    self.assertEqual(a["mark"], 400000)
    self.assertEqual((b["break"], b["text"], b["parity_ok"]), (None, "0I", False))


class TestFirmware(unittest.TestCase):
  def programs(self):
    return {
      "sdi12_phy.asm": (sd.PHY_WORDS, sd.PHY.labels),
      "sdi12_recorder.asm": ((r := sd.recorder_prog()).words(), r.labels),
      "sdi12_sensor.asm": ((s := sd.sensor_prog("0")).words(), s.labels),
    }

  def test_programs_fit_instruction_memory(self):
    for name, (words, _) in self.programs().items():
      self.assertLessEqual(len(words), 256, name)

  def test_examples_assemble_to_the_firmware(self):
    for name, (words, _) in self.programs().items():
      with open(os.path.join(EXAMPLES, name)) as f:
        self.assertEqual(asm.assemble(f.read()), words, name)

  def test_disassembler_round_trip(self):
    for name, (words, labels) in self.programs().items():
      names = {v: k for k, v in labels.items()}
      self.assertEqual(asm.assemble(disasm.render(words, names)), words, name)

  def test_operation_words_address_the_handlers(self):
    # the handler addresses used by engine 1 are the labels of engine 0
    self.assertTrue(all(0 < a < 90 for a in sd.OP.values()))


class TestRecorder(unittest.TestCase):
  def test_acknowledge_active(self):
    r = run(sd.scn_recorder, cmds=(("0!", False),))
    self.assertEqual(r["host"], [[0x30, 13, 10, sd.STATUS_OK | sd.K_FIRST]])
    self.assertEqual([t["text"] for t in r["tx"]], ["0!"])
    self.assertGreaterEqual(r["tx"][0]["break"], sd.ms(12))
    self.assertGreaterEqual(r["tx"][0]["mark"], sd.ms(8.33))

  def test_measurement_then_data_without_a_second_break(self):
    r = run(sd.scn_recorder, cmds=(("0M!", False), ("0D0!", True)))
    self.assertEqual("".join(chr(w) for w in r["host"][0][:-1]), "00001\r\n")
    self.assertEqual("".join(chr(w) for w in r["host"][1][:-1]), "0+3.14\r\n")
    self.assertEqual([t["break"] is not None for t in r["tx"]], [True, False])

  def test_crc_variant_response_is_forwarded(self):
    r = run(sd.scn_recorder, cmds=(("0MC!", False), ("0D0!", True)))
    self.assertEqual("".join(chr(w) for w in r["host"][1][:-1]), "0+3.14OqZ\r\n")

  def test_send_identification(self):
    r = run(sd.scn_recorder, cmds=(("0I!", False),))
    self.assertEqual("".join(chr(w) for w in r["host"][0][:-1]), "0" + sd.IDENT + "\r\n")

  def test_late_response_triggers_a_retry(self):
    r = run(sd.scn_recorder, plan=[dict(delay_ms=18.0), dict()])
    self.assertEqual(r["host"], [[sd.STATUS_FAIL, 0x30, 13, 10, sd.STATUS_OK | (sd.K_FIRST - 1)]])
    self.assertEqual([t["break"] is not None for t in r["tx"]], [True, False])

  def test_parity_error_in_the_response_triggers_a_retry(self):
    r = run(sd.scn_recorder, plan=[dict(bad_parity_at=1), dict()])
    self.assertEqual(r["host"][0][0], 0x30)
    self.assertIn(sd.STATUS_FAIL, r["host"][0])
    self.assertEqual(r["host"][0][-1], sd.STATUS_OK | (sd.K_FIRST - 1))

  def test_wrong_address_in_the_response_triggers_a_retry(self):
    r = run(sd.scn_recorder, plan=[dict(wrong_addr="1"), dict()])
    self.assertEqual(r["host"], [[sd.STATUS_FAIL, 0x30, 13, 10, sd.STATUS_OK | (sd.K_FIRST - 1)]])

  def test_response_interrupted_by_8_33_ms_of_marking_triggers_a_retry(self):
    r = run(sd.scn_recorder, plan=[dict(gap_ms=9.5, gap_after=0), dict()])
    self.assertEqual(r["host"], [[0x30, sd.STATUS_FAIL, 0x30, 13, 10, sd.STATUS_OK | (sd.K_FIRST - 1)]])

  @unittest.skipUnless(os.environ.get("SDI12_SLOW"), "about 0.8 s of line time; set SDI12_SLOW=1")
  def test_no_sensor_gives_up_after_three_sequences_of_three(self):
    r = run(sd.scn_recorder, plan=[dict(silent=True)] * 9)
    self.assertEqual(r["host"], [[sd.STATUS_FAIL] * 9 + [sd.STATUS_GIVEUP]])
    self.assertEqual([t["break"] is not None for t in r["tx"]], [True, False, False] * 3)


class TestSensor(unittest.TestCase):
  def test_acknowledge_measure_and_data_without_a_second_break(self):
    r = run(sd.scn_sensor, steps=[dict(text="0!"), dict(text="0M!", break_ms=0, mark_ms=0),
                                  dict(text="0D0!", break_ms=0, mark_ms=0)])
    self.assertEqual([s["response"] for s in r["steps"]], ["0\r\n", "00001\r\n", "0+3.14\r\n"])

  def test_crc_variant(self):
    r = run(sd.scn_sensor, steps=[dict(text="0MC!"), dict(text="0D0!", break_ms=0, mark_ms=0)])
    self.assertEqual([s["response"] for s in r["steps"]], ["00001\r\n", "0+3.14OqZ\r\n"])

  def test_identification(self):
    r = run(sd.scn_sensor, steps=[dict(text="0I!")])
    self.assertEqual(r["steps"][0]["response"], "0" + sd.IDENT + "\r\n")

  def test_other_address_is_ignored_then_own_address_answers_after_a_new_break(self):
    r = run(sd.scn_sensor, steps=[dict(text="0!"), dict(text="1!", break_ms=0, mark_ms=0, respond=False),
                                  dict(text="0!")])
    self.assertEqual([s["response"] for s in r["steps"]], ["0\r\n", None, "0\r\n"])

  def test_short_break_and_short_marking_are_ignored(self):
    # The wrong address first puts the sensor to sleep, so that only a break can wake it.
    r = run(sd.scn_sensor, steps=[dict(text="1!", respond=False),
                                  dict(text="0!", break_ms=5.0, respond=False),
                                  dict(text="0!", mark_ms=5.0, respond=False),
                                  dict(text="0!", break_ms=12.05, mark_ms=8.33)])
    self.assertEqual([s["response"] for s in r["steps"]], [None, None, None, "0\r\n"])

  def test_parity_error_is_ignored_and_the_retry_without_a_break_is_answered(self):
    r = run(sd.scn_sensor, steps=[dict(text="0!", bad_parity_at=0, respond=False),
                                  dict(text="0!", break_ms=0, mark_ms=17.0)])
    self.assertEqual([s["response"] for s in r["steps"]], [None, "0\r\n"])


if __name__ == "__main__":
  unittest.main()
