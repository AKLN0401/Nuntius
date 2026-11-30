"""Scenarios of protocols_sbus.py on the ISS: Futaba S.BUS transmitter and receiver. The same scenarios run on the
RTL in test/test_protocols_sbus.py. Each example assembles to the firmware the scenarios run.

Run: cd sw && python3 -m unittest -v test_protocols_sbus
A transmit scenario simulates two frames (17 ms at 14 ms period, 10 ms at 7 ms); a receive scenario about 8 ms.
"""

import asyncio
import os
import unittest

import asm
import protocols_sbus as sb
from rig import IssRig

EXAMPLES = os.path.join(os.path.dirname(os.path.abspath(__file__)), "examples")
I = sb.RX_IDLE


def run(scn, **kw):
  return asyncio.run(scn(IssRig(), **kw))


def statuses(r):
  return [f["status"] for f in r["frames"]]


class TestOracles(unittest.TestCase):
  def test_centre_frame_bytes(self):
    # 16 channels at 992, the frame seen from RC receivers at stick centre
    want = "0fe0031ff8c0073ef0810f7ce0031ff8c0073ef0810f7c0000"
    self.assertEqual(sb.sbus_pack([992] * 16).hex(), want)

  def test_channel_packing(self):
    ch = [0] * 16
    ch[0] = 0x7FF
    self.assertEqual(sb.sbus_pack(ch)[1:4], bytes([0xFF, 0x07, 0x00]))
    ch = [0] * 16
    ch[1] = 1
    self.assertEqual(sb.sbus_pack(ch)[1:4], bytes([0x00, 0x08, 0x00]))
    ch = [0] * 16
    ch[15] = 0x7FF
    self.assertEqual(sb.sbus_pack(ch)[21:23], bytes([0xE0, 0xFF]))

  def test_flags_byte(self):
    f = sb.sbus_pack([0] * 16, ch17=True, ch18=True, lost=True, failsafe=True)
    self.assertEqual((f[0], f[23], f[24]), (0x0F, 0x0F, 0x00))
    self.assertEqual(sb.sbus_pack([0] * 16, lost=True)[23], 0x04)

  def test_round_trip_extremes(self):
    r = sb.sbus_decode(sb.FRAME_EDGE)
    self.assertEqual(r["channels"], sb.CH_EDGE)
    self.assertEqual((r["ch17"], r["ch18"], r["lost"], r["failsafe"]), (True, False, False, False))
    r = sb.sbus_decode(sb.FRAME_FAILSAFE)
    self.assertEqual((r["ch17"], r["ch18"], r["lost"], r["failsafe"]), (False, True, True, True))

  def test_decode_rejects(self):
    f = sb.FRAME_RAMP
    self.assertEqual(sb.sbus_decode(f[:24])["status"], "length_error")
    self.assertEqual(sb.sbus_decode(f + f)["status"], "length_error")
    self.assertEqual(sb.sbus_decode(b"\x0e" + f[1:])["status"], "bad_header")
    self.assertEqual(sb.sbus_decode(f[:24] + b"\x04")["status"], "bad_footer")
    self.assertEqual(sb.sbus_decode(f, errs=1)["status"], "char_error")

  def test_character_bits(self):
    self.assertEqual(sb.char_bits(0x0F), [0, 1, 1, 1, 1, 0, 0, 0, 0, 0, 1, 1])
    self.assertEqual(sb.char_bits(0x01), [0, 1, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1])
    self.assertEqual(sb.char_bits(0x01, bad_parity=True)[9], 0)

  def test_baud(self):
    self.assertEqual(60000000 // sb.BIT, sb.BAUD)


class TestExamples(unittest.TestCase):
  def test_examples_assemble_to_firmware(self):
    for name, words in (("sbus_tx.asm", sb.sbus_tx_prog(sb.PERIOD_MS)),
                        ("sbus_tx_fast.asm", sb.sbus_tx_prog(sb.FAST_PERIOD_MS)),
                        ("sbus_rx.asm", sb.sbus_rx_prog())):
      with self.subTest(name=name), open(os.path.join(EXAMPLES, name)) as f:
        self.assertEqual(asm.assemble(f.read()), words)


class TestTransmit(unittest.TestCase):
  def test_two_frames_14ms(self):
    r = run(sb.scn_sbus_tx)
    self.assertEqual(statuses(r), ["ok", "ok"])
    self.assertEqual(r["frames"][0]["channels"], sb.CH_EDGE)
    self.assertEqual(r["frames"][1]["failsafe"], True)
    self.assertEqual((r["bit"], r["byte"], r["frame_time"]), (600, [7200], [180000]))
    self.assertEqual(r["frame_period"], [840000])

  def test_fast_mode_7ms(self):
    r = run(sb.scn_sbus_tx, frames=(sb.FRAME_RAMP, sb.FRAME_EDGE), period_ms=7)
    self.assertEqual(statuses(r), ["ok", "ok"])
    self.assertEqual((r["bit"], r["byte"], r["frame_time"]), (600, [7200], [180000]))
    self.assertEqual(r["frame_period"], [420000])


class TestReceive(unittest.TestCase):
  def test_extreme_values_and_flags(self):
    r = run(sb.scn_sbus_rx)
    self.assertEqual(statuses(r), ["ok", "ok"])
    self.assertEqual(r["frames"][0]["channels"], sb.CH_EDGE)
    self.assertEqual([r["frames"][1][k] for k in ("ch17", "ch18", "lost", "failsafe")], [False, True, True, True])

  def test_parity_error(self):
    r = run(sb.scn_sbus_rx, frames=((sb.FRAME_RAMP, 5, I), (sb.FRAME_EDGE, None, I)))
    self.assertEqual(statuses(r), ["char_error", "ok"])

  def test_missing_byte_resyncs(self):
    short = sb.FRAME_RAMP[:10] + sb.FRAME_RAMP[11:]
    r = run(sb.scn_sbus_rx, frames=((short, None, I), (sb.FRAME_EDGE, None, I)))
    self.assertEqual(statuses(r), ["length_error", "ok"])
    self.assertEqual(r["frames"][0]["length"], 24)

  def test_bad_header_and_footer(self):
    f = sb.FRAME_RAMP
    r = run(sb.scn_sbus_rx, frames=((b"\x0e" + f[1:], None, I), (f[:24] + b"\x04", None, I), (f, None, I)))
    self.assertEqual(statuses(r), ["bad_header", "bad_footer", "ok"])

  def test_frames_closer_than_the_gap_merge(self):
    r = run(sb.scn_sbus_rx, frames=((sb.FRAME_RAMP, None, 24000), (sb.FRAME_EDGE, None, I)))
    self.assertEqual(r["frames"], [{"status": "length_error", "length": 50}])

  def test_full_11ms_gap(self):
    r = run(sb.scn_sbus_rx, frames=((sb.FRAME_RAMP, None, 11 * 60000), (sb.FRAME_EDGE, None, I)))
    self.assertEqual(statuses(r), ["ok", "ok"])


if __name__ == "__main__":
  unittest.main()
