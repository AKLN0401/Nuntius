"""ISS tests of sdcard_sd.py: the SD native-mode host firmware against the card model, the bus checker, and
the sigrok pin capture. Run: cd sw/trial && python3 -m unittest -v test_sdcard_sd
"""

import asyncio
import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))

import asm  # noqa: E402
import sdcard_sd as sd  # noqa: E402
from rig import IssRig  # noqa: E402

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "signoff", "sigrok", "out")


def run(**kw):
  rig = IssRig()
  return rig, asyncio.run(sd.scn_sdcard_sd(rig, **kw))


class TestSdcardSd(unittest.TestCase):
  def test_payload_transaction(self):
    vcd = os.path.join(OUT, "trial_sdcard_sd_iss.pins.vcd")
    os.makedirs(OUT, exist_ok=True)
    rig, out = run(vcd=vcd)
    self.assertEqual(out["payload"], "e2403cde33fe4128")
    self.assertEqual([c[0] for c in out["cmds"]],
                     ["CMD0", "CMD8", "CMD55", "ACMD41", "CMD55", "ACMD41", "CMD2", "CMD3", "CMD7", "CMD32", "CMD33"])
    self.assertEqual(out["cmds"][1][2] & 0xFFF, 0x1AA)
    host = sd.sigrok_decode(vcd, os.path.join(OUT, "trial_sdcard_sd_iss.sigrok.txt"))
    args = [a for c, a in host if c.endswith("(32)") or c.endswith("(33)")]
    self.assertEqual(b"".join(a.to_bytes(4, "big") for a in args), sd.PAYLOAD)

  def test_response_delay_limits(self):
    for ncr in (2, 64):
      _, out = run(ncr=ncr, busy=0)
      self.assertEqual(out["payload"], "e2403cde33fe4128")

  def test_other_payload(self):
    _, out = run(payload=bytes(range(8)))
    self.assertEqual(out["payload"], "0001020304050607")

  def test_checker_rejects_bad_crc(self):
    rig = IssRig()
    card_holder = []
    orig = sd.SdBusCard.__init__
    def init(self, *a, **k):
      orig(self, *a, **k)
      card_holder.append(self)
    sd.SdBusCard.__init__ = init
    try:
      asyncio.run(sd.scn_sdcard_sd(rig))
    finally:
      sd.SdBusCard.__init__ = orig
    samples = sd.bus_samples(rig, card_holder[0])
    bad = list(samples)
    first = next(i for i, s in enumerate(bad) if i and s[0] == 1 and bad[i - 1][0] == 0 and s[1] == 0)
    # flip CMD for the whole high phase of the clock that carries the first command's argument bit
    idx = [i for i in range(1, len(bad)) if bad[i][0] == 1 and bad[i - 1][0] == 0]
    k = idx.index(first) + 20
    for j in range(idx[k], idx[k] + 20):
      bad[j] = (bad[j][0], 1 - bad[j][1])
    with self.assertRaises(AssertionError):
      sd.check_bus(bad)

  def test_card_ignores_bad_crc(self):
    rig = IssRig()
    card = sd.SdBusCard(rig)
    frame = sd.sd_command_frame(0, 0)
    frame[5] ^= 0x10
    self.assertIsNone(card.command(frame))
    self.assertTrue(card.errors)

  def test_example_asm_matches_firmware(self):
    with open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "examples", "trial_sdcard_sd.asm")) as f:
      self.assertEqual(asm.assemble(f.read()), sd.sd_cmd_prog())

  def test_known_response_crc(self):
    # R7 for CMD8 with 0x1AA, as the card sends it
    bits = sd.r_with_crc(8, 0x1AA)
    self.assertEqual(len(bits), 48)
    self.assertEqual(sd.to_int(bits[40:47]), sd.sd_crc7(bytes([8, 0, 0, 1, 0xAA])))
    self.assertEqual(len(sd.r2(sd.CID)), 136)
    self.assertEqual(len(sd.r3(0xC0FF8000)), 48)


if __name__ == "__main__":
  unittest.main()
