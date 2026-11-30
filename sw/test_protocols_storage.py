"""Scenarios of protocols_storage.py on the ISS: quad SPI flash read, SD card in SPI mode. The same
scenarios run on the RTL in test/test_protocols_storage.py.

Run: cd sw && python3 -m unittest -v test_protocols_storage
"""

import asyncio
import os
import unittest

import asm
import protocols_storage as ps
from rig import IssRig, Rig

EXAMPLES = os.path.join(os.path.dirname(os.path.abspath(__file__)), "examples")


def run(scn, **kw):
  return asyncio.run(scn(IssRig(), **kw))


class PadBench:
  """Hand-driven pads for a device model: no chip, one rig tick per call."""

  def __init__(self, rig):
    self.rig = rig

  def tick(self, dev, n=1):
    for _ in range(n):
      self.rig.t += 1
      dev.step(self.rig)


class FlashMaster(PadBench):
  """Master side of Fast Read Quad Output, written from the datasheet waveform: SCK idles low,
  instruction and address on IO0 (one rising edge per bit), eight dummy clocks with the lines
  released, then four bits per clock sampled before each rising edge."""

  def __init__(self, **kw):
    super().__init__(Rig())
    self.flash = ps.QspiFlash(self.rig, **kw)
    self.set(0, 1, None)

  def set(self, sck, cs, io0):
    self.rig.uo = sck | (cs << 1)
    self.rig.uio_oe = 0 if io0 is None else 1
    self.rig.uio_out = 0 if io0 is None else io0

  def clock(self, io0):
    self.set(0, 0, io0)
    self.tick(self.flash, 4)
    self.set(1, 0, io0)
    self.tick(self.flash, 4)

  def read(self, cmd, addr, nibbles):
    self.set(0, 1, None)
    self.tick(self.flash, 2)
    self.set(0, 0, None)
    self.tick(self.flash, 2)
    for bit in [(cmd >> i) & 1 for i in range(7, -1, -1)] + [(addr >> i) & 1 for i in range(23, -1, -1)]:
      self.clock(bit)
    for _ in range(8):
      self.clock(None)
    lines = []
    for _ in range(nibbles):
      self.set(0, 0, None)
      self.tick(self.flash, 4)
      lines.append([(self.rig.uio_in >> i) & 1 for i in range(4)])
      self.set(1, 0, None)
      self.tick(self.flash, 4)
    self.set(0, 1, None)
    self.tick(self.flash, 2)
    return lines


def byte_of(lines):
  """Two clocks of (IO0, IO1, IO2, IO3) to a byte: first clock carries bits 7-4, second bits 3-0."""
  bits = {}
  for k, clock in enumerate(lines):
    for io, v in enumerate(clock):
      bits[(7 - 4 * k) - 3 + io] = v
  return sum(v << i for i, v in bits.items())


class TestOracles(unittest.TestCase):
  def test_crc7_check_values(self):
    self.assertEqual((ps.sd_crc7([0x40, 0, 0, 0, 0]) << 1) | 1, 0x95)
    self.assertEqual(ps.sd_crc7([0x40, 0, 0, 0, 0]), 0x4A)
    self.assertEqual(ps.sd_crc7([0x51, 0, 0, 0, 0]), 0x2A)
    self.assertEqual(ps.sd_crc7([0x11, 0, 0, 0x09, 0]), 0x33)

  def test_command_frames(self):
    self.assertEqual(ps.sd_command_frame(0, 0), [0x40, 0, 0, 0, 0, 0x95])
    self.assertEqual(ps.sd_command_frame(8, 0x1AA), [0x48, 0, 0, 0x01, 0xAA, 0x87])
    self.assertEqual(ps.sd_command_frame(17, 0)[-1], 0x55)
    self.assertEqual(ps.sd_command_frame(55, 0)[-1], 0x65)
    self.assertEqual(ps.sd_command_frame(41, 0x40000000), [0x69, 0x40, 0, 0, 0, 0x77])
    self.assertEqual(ps.sd_command_frame(58, 0)[-1], 0xFD)

  def test_crc16_check_values(self):
    self.assertEqual(ps.sd_crc16(b"123456789"), 0x31C3)
    self.assertEqual(ps.sd_crc16([0xFF] * 512), 0x7FA1)

  def test_crc16_residue(self):
    data = ps.sd_block(3)
    crc = ps.sd_crc16(data)
    self.assertEqual(ps.sd_crc16(data + [crc >> 8, crc & 0xFF]), 0)


class TestFlashModel(unittest.TestCase):
  def test_quad_output_bit_placement(self):
    master = FlashMaster()
    lines = master.read(0x6B, 0x001234, 6)
    self.assertEqual([byte_of(lines[2 * i:2 * i + 2]) for i in range(3)],
                     [ps.flash_byte(0x1234 + i) for i in range(3)])
    self.assertEqual(master.flash.log, [(0x6B, 0x1234, 6)])
    self.assertEqual(master.flash.errors, [])

  def test_address_rolls_over(self):
    master = FlashMaster(size=1 << 12, tv=0)
    lines = master.read(0x6B, 0x000FFF, 4)
    self.assertEqual([byte_of(lines[0:2]), byte_of(lines[2:4])], [ps.flash_byte(0xFFF), ps.flash_byte(0)])

  def test_other_instruction_is_ignored(self):
    master = FlashMaster()
    lines = master.read(0x03, 0x000010, 4)
    self.assertEqual(lines, [[1, 1, 1, 1]] * 4)
    self.assertEqual(master.flash.log, [(0x03, 0x10, 4)])

  def test_master_driving_io1_is_an_error(self):
    master = FlashMaster()
    master.tick(master.flash, 2)
    master.set(0, 0, 0)
    master.rig.uio_oe = 0b11
    master.tick(master.flash, 2)
    master.set(1, 0, 0)
    master.rig.uio_oe = 0b11
    master.tick(master.flash, 2)
    self.assertTrue(master.flash.errors)


class SdMaster(PadBench):
  """SPI master for the card model: mode 0, MOSI changes while SCK is low, MISO sampled before each
  rising edge. half is the number of rig ticks per SCK phase."""

  def __init__(self, **kw):
    super().__init__(Rig())
    self.card, self.half = ps.SdCard(self.rig, **kw), 200
    self.set(0, 1, 1)
    self.tick(self.card, 2)

  def set(self, sck, mosi, cs):
    self.rig.uo = mosi | (sck << 1) | (cs << 2)

  def clocks(self, n):
    for _ in range(n):
      self.set(0, 1, 1)
      self.tick(self.card, self.half)
      self.set(1, 1, 1)
      self.tick(self.card, self.half)
    self.set(0, 1, 1)
    self.tick(self.card, self.half)

  def xfer(self, byte):
    got = 0
    for i in range(7, -1, -1):
      self.set(0, (byte >> i) & 1, 0)
      self.tick(self.card, self.half)
      got = (got << 1) | ((self.rig.ui >> 3) & 1)
      self.set(1, (byte >> i) & 1, 0)
      self.tick(self.card, self.half)
    self.set(0, 1, 0)
    self.tick(self.card, self.half)
    return got

  def command(self, idx, arg, extra=0, polls=9):
    for b in ps.sd_command_frame(idx, arg):
      self.xfer(b)
    for _ in range(polls):
      r = self.xfer(0xFF)
      if r & 0x80 == 0:
        return [r] + [self.xfer(0xFF) for _ in range(extra)]
    return None


class TestCardModel(unittest.TestCase):
  def test_spi_mode_sequence(self):
    m = SdMaster(busy=1, ncr=1, nac=2)
    m.clocks(80)
    self.assertEqual(m.command(0, 0), [0x01])
    self.assertEqual(m.command(8, 0x1AA, 4), [0x01, 0x00, 0x00, 0x01, 0xAA])
    self.assertEqual(m.command(55, 0), [0x01])
    self.assertEqual(m.command(41, 0x40000000), [0x01])
    self.assertEqual(m.command(55, 0), [0x01])
    self.assertEqual(m.command(41, 0x40000000), [0x00])
    self.assertEqual(m.command(58, 0, 4), [0x00, 0xC0, 0xFF, 0x80, 0x00])
    m.half = 2
    self.assertEqual(m.command(17, 3), [0x00])
    for _ in range(2):
      self.assertEqual(m.xfer(0xFF), 0xFF)
    self.assertEqual(m.xfer(0xFF), 0xFE)
    data = [m.xfer(0xFF) for _ in range(512)]
    crc = (m.xfer(0xFF) << 8) | m.xfer(0xFF)
    self.assertEqual(data, ps.sd_block(3))
    self.assertEqual(crc, ps.sd_crc16(data))
    self.assertEqual(m.card.errors, [])

  def test_short_power_up_is_flagged(self):
    m = SdMaster()
    m.clocks(40)
    m.command(0, 0)
    self.assertEqual(m.card.errors, ["CMD0 after only 40 clocks"])

  def test_fast_clock_during_identification_is_flagged(self):
    m = SdMaster()
    m.half = 20
    m.clocks(80)
    self.assertTrue(m.card.errors)

  def test_command_before_cmd0_gets_no_response(self):
    m = SdMaster()
    m.clocks(80)
    self.assertIsNone(m.command(8, 0x1AA, 4))

  def test_cmd0_with_bad_crc(self):
    m = SdMaster()
    m.clocks(80)
    for b in ps.sd_command_frame(0, 0)[:-1] + [0x94]:
      m.xfer(b)
    self.assertEqual(m.xfer(0xFF), 0xFF)
    self.assertEqual(m.xfer(0xFF), 0x09)

  def test_absent_card_reads_ones(self):
    m = SdMaster(present=False)
    m.clocks(80)
    self.assertIsNone(m.command(0, 0))


class TestQspi(unittest.TestCase):
  def test_reads(self):
    r = run(ps.scn_qspi_read)
    self.assertEqual(r["log"], [(0x6B, 0x1234, 32), (0x6B, 0xFFFFC, 16), (0x6B, 0, 8)])
    self.assertEqual(r["data"][1][4:], r["data"][2][:4])

  def test_one_byte(self):
    self.assertEqual(run(ps.scn_qspi_read, reads=((0x000100, 1),))["data"], [[ps.flash_byte(0x100)]])

  def test_unsupported_instruction_reads_ones(self):
    self.assertEqual(run(ps.scn_qspi_read, reads=((0x40, 5),), cmd=0x00)["data"], [[0xFF] * 5])

  def test_clock_to_output_margin(self):
    for tv in (0, 1, 3):
      run(ps.scn_qspi_read, reads=((0x1234, 8),), tv=tv)
    with self.assertRaises(AssertionError):
      run(ps.scn_qspi_read, reads=((0x1234, 8),), tv=4)


class TestSd(unittest.TestCase):
  def test_read_block(self):
    r = run(ps.scn_sd_read)
    self.assertEqual((r["ocr"], r["init"], r["read"], r["crc_bad"]), (0xC0FF8000, 0, 0, 0))
    self.assertEqual(r["data"], ps.sd_block(5))
    self.assertEqual([e[1] for e in r["log"] if e[0] == "CMD"], [0, 8, 55, 41, 55, 41, 55, 41, 58, 17])
    self.assertTrue(all(e[3] for e in r["log"] if e[0] == "CMD"))

  def test_other_block(self):
    self.assertEqual(run(ps.scn_sd_read, block=63)["data"], ps.sd_block(63))

  def test_corrupted_data_is_detected(self):
    r = run(ps.scn_sd_read, corrupt=300)
    self.assertEqual((r["init"], r["read"], r["crc_bad"]), (0, 0, 1))

  def test_corrupted_first_and_last_byte(self):
    self.assertEqual(run(ps.scn_sd_read, corrupt=0)["crc_bad"], 1)
    self.assertEqual(run(ps.scn_sd_read, corrupt=511)["crc_bad"], 1)

  def test_card_absent(self):
    r = run(ps.scn_sd_read, present=False)
    self.assertEqual((r["init"], r["log"]), (ps.SD_INIT_NO_CARD, []))

  def test_response_delay_limits(self):
    run(ps.scn_sd_read, ncr=0, nac=0)
    run(ps.scn_sd_read, ncr=8, nac=5)

  def test_card_ready_at_first_acmd41(self):
    r = run(ps.scn_sd_read, busy=0)
    self.assertEqual([e[1] for e in r["log"] if e[0] == "CMD"], [0, 8, 55, 41, 58, 17])

  def test_acmd41_never_ready(self):
    r = run(ps.scn_sd_read, busy=1000, tries=3)
    self.assertEqual((r["ocr"], r["init"]), (0, ps.SD_INIT_ACMD41))
    self.assertEqual(sum(1 for e in r["log"] if e[:2] == ("CMD", 41)), 4)

  def test_acmd41_ready_on_last_try(self):
    self.assertEqual(run(ps.scn_sd_read, busy=3, tries=3)["init"], 0)

  def test_version_1_card_rejected(self):
    r = run(ps.scn_sd_read, v2=False)
    self.assertEqual(r["init"], ps.SD_INIT_CMD8)

  def test_byte_addressed_card_rejected(self):
    r = run(ps.scn_sd_read, sdhc=False)
    self.assertEqual((r["ocr"], r["init"]), (0x80FF8000, ps.SD_INIT_CMD58))

  def test_block_out_of_range(self):
    r = run(ps.scn_sd_read, block=64)
    self.assertEqual((r["init"], r["read"]), (0, ps.SD_READ_CMD17))

  def test_data_error_token(self):
    r = run(ps.scn_sd_read, error_token=0x08)
    self.assertEqual(r["read"], ps.SD_READ_TOKEN_ERROR)

  def test_start_token_timeout(self):
    r = run(ps.scn_sd_read, token_polls=3, nac=10)
    self.assertEqual(r["read"], ps.SD_READ_TIMEOUT)

  def test_start_token_on_last_poll(self):
    self.assertEqual(run(ps.scn_sd_read, token_polls=3, nac=3)["read"], 0)


class TestExamples(unittest.TestCase):
  def test_examples_match_firmware(self):
    for name, words in {"qspi_read.asm": ps.qspi_prog(), "sd_spi.asm": ps.sd_spi_prog(),
                        "sd_read.asm": ps.sd_seq_prog(5)}.items():
      with open(os.path.join(EXAMPLES, name)) as f:
        self.assertEqual(asm.assemble(f.read()), words, name)


if __name__ == "__main__":
  unittest.main()
