"""Unit tests for the ISS against spec.md and independent protocol references.

Run: cd sw && python3 -m unittest -v
"""

import unittest

import isa
from iss import Chip, Lane

def load(chip, e, words):
  for i, w in enumerate(words):
    chip.host_write(0x1000 * e + 4 * i, w)


def start(chip, e):
  """Run engine e. R12: a run write right after an instruction-memory write is ignored, so wait 2 cycles."""
  chip.run(2)
  chip.host_write(0x4000 + 0x100 * e, 1)


def entry(next_state, out_sym, adv, cnt_op, event=0):
  return (next_state << 6) | (out_sym << 4) | (adv << 3) | (cnt_op << 1) | event


def lct_index(state, sel2, sel1, sel0):
  return (state << 3) | (sel2 << 2) | (sel1 << 1) | sel0


def crc_reference(data_bits, width, poly, init):
  """Textbook MSB-first CRC register, independent of the lane code."""
  reg = init
  top = 1 << (width - 1)
  mask = (1 << width) - 1
  for b in data_bits:
    fb = b ^ (1 if reg & top else 0)
    reg = (reg << 1) & mask
    if fb:
      reg ^= poly
  return reg


def bits_lsb_first(data):
  return [(byte >> i) & 1 for byte in data for i in range(8)]


def bits_msb_first(data):
  return [(byte >> (7 - i)) & 1 for byte in data for i in range(8)]


def reverse(v, width):
  r = 0
  for i in range(width):
    r = (r << 1) | ((v >> i) & 1)
  return r


class TestCrc(unittest.TestCase):
  """Lane CRC (R27) against the published check values of "123456789"."""

  def lane_crc(self, bits, width, poly, init):
    lane = Lane(16)
    lane.crcw_reg = width
    lane.crcpoly = poly
    crc = init
    for b in bits:
      crc = lane.crc_bit(crc, b)
    return crc

  def test_reference_matches_lane(self):
    bits = bits_lsb_first(b"123456789")
    self.assertEqual(self.lane_crc(bits, 16, 0x8005, 0xFFFF), crc_reference(bits, 16, 0x8005, 0xFFFF))

  def test_crc32_ethernet(self):
    crc = self.lane_crc(bits_lsb_first(b"123456789"), 32, 0x04C11DB7, 0xFFFFFFFF)
    self.assertEqual(reverse(crc, 32) ^ 0xFFFFFFFF, 0xCBF43926)

  def test_crc16_usb(self):
    crc = self.lane_crc(bits_lsb_first(b"123456789"), 16, 0x8005, 0xFFFF)
    self.assertEqual(reverse(crc, 16) ^ 0xFFFF, 0xB4C8)

  def test_crc5_usb(self):
    crc = self.lane_crc(bits_lsb_first(b"123456789"), 5, 0x05, 0x1F)
    self.assertEqual(reverse(crc, 5) ^ 0x1F, 0x19)

  def test_crc15_can(self):
    crc = self.lane_crc(bits_msb_first(b"123456789"), 15, 0x4599, 0)
    self.assertEqual(crc, 0x059E)


class TestEngine(unittest.TestCase):

  def test_jmp_x_decrement_wraps(self):
    chip = Chip()
    load(chip, 0, [
      isa.encode("SET", isa.set_operand("x", 3)),
      isa.encode("JMP", isa.jmp("x--", 1)),
      isa.encode("JMP", isa.jmp("always", 2)),
    ])
    start(chip, 0)
    chip.run(10)
    eng = chip.engines[0]
    self.assertEqual(eng.x, 0xFFFFFFFF)
    self.assertEqual(eng.pc, 2)

  def test_wait_timeout_takes_t_plus_one_ticks(self):
    chip = Chip()
    load(chip, 0, [
      isa.encode("SET", isa.set_operand("t", 5)),
      isa.encode("WAIT", isa.wait(1, "pin", 0, tmo=True)),
      isa.encode("JMP", isa.jmp("always", 2)),
    ])
    start(chip, 0)
    chip.run(1)
    for _ in range(6):
      self.assertEqual(chip.engines[0].pc, 1)
      chip.run(1)
    self.assertEqual(chip.engines[0].pc, 2)
    self.assertEqual(chip.engines[0].to, 1)

  def test_illegal_opcode_sets_error_and_continues(self):
    chip = Chip()
    load(chip, 0, [31 << 27, isa.encode("JMP", isa.jmp("always", 1))])
    start(chip, 0)
    chip.run(3)
    self.assertTrue(chip.host_read(0x8004) & (1 << 3))
    self.assertEqual(chip.engines[0].pc, 1)

  def test_imem_write_while_running_is_ignored(self):
    chip = Chip()
    load(chip, 0, [isa.encode("JMP", isa.jmp("always", 0))])
    start(chip, 0)
    chip.run(2)
    chip.host_write(0x0004, 0x1234)
    self.assertEqual(chip.engines[0].imem[1], 0)
    self.assertTrue(chip.host_read(0x8004) & 1)

  def test_output_latency_is_two_cycles(self):
    chip = Chip()
    chip.host_write(0x6000, 1 | (0 << 2))  # pad 0 (uo_out[0]) <- engine 0, logical pin 0
    load(chip, 0, [
      isa.encode("SET", isa.set_operand("pins", 1)),
      isa.encode("JMP", isa.jmp("always", 1)),
    ])
    start(chip, 0)
    chip.step()  # cycle c: SET executes
    self.assertEqual(chip.uo_out & 1, 0)  # pad value during c + 1
    chip.step()
    self.assertEqual(chip.uo_out & 1, 1)  # pad value during c + 2


class TestAutopull(unittest.TestCase):

  def test_at_most_one_pop_per_tick(self):
    chip = Chip()
    chip.host_write(0x400C, 0 | (1 << 6))  # OSR threshold 32, LSB first, autopull
    load(chip, 0, [
      isa.encode("OUT", isa.shift_operand(isa.OUT_DSTS["x"], 32)),  # encodes as n = 0
      isa.encode("JMP", isa.jmp("always", 1)),
    ])
    for w in (0x11111111, 0x22222222):
      chip.host_write(0x7000, w)
      chip.step()  # one staged host word at a time (chip R19)
    start(chip, 0)
    chip.run(4)
    eng = chip.engines[0]
    self.assertEqual(eng.x, 0x11111111)
    self.assertEqual(eng.osr_cnt, 32, "the post-shift reload is skipped in the tick that already loaded")
    self.assertEqual(chip.txf[0].level(), 1)


class TestUartTx(unittest.TestCase):
  """Firmware UART TX (8N1, LSB first) decoded by an independent sampler."""

  BIT_TICKS = 8
  DIV = 10

  def program(self):
    b = self.BIT_TICKS
    return [
      isa.encode("SET", isa.set_operand("pins", 1)),
      isa.encode("PULL", isa.pull()),                                   # 1: wait for a byte
      isa.encode("SET", isa.set_operand("x", 7)),
      isa.encode("SET", isa.set_operand("pins", 0), delay=b - 1),       # start bit
      isa.encode("OUT", isa.shift_operand(isa.OUT_DSTS["pins"], 1), delay=b - 2),  # 4: data bit
      isa.encode("JMP", isa.jmp("x--", 4)),
      isa.encode("SET", isa.set_operand("pins", 1), delay=b - 2),       # stop bit
      isa.encode("JMP", isa.jmp("always", 1)),
    ]

  def test_byte_on_pad(self):
    chip = Chip()
    chip.host_write(0x6000, 1)
    chip.host_write(0x4008, self.DIV)
    load(chip, 0, self.program())
    chip.host_write(0x7000, 0xA5)
    start(chip, 0)
    trace = []
    for _ in range(12 * self.BIT_TICKS * self.DIV):
      chip.step()
      trace.append(chip.uo_out & 1)
    bit_cycles = self.BIT_TICKS * self.DIV
    t0 = trace.index(0, trace.index(1))
    sample = [trace[t0 + bit_cycles // 2 + k * bit_cycles] for k in range(10)]
    self.assertEqual(sample[0], 0)
    self.assertEqual(sample[9], 1)
    value = sum(bit << i for i, bit in enumerate(sample[1:9]))
    self.assertEqual(value, 0xA5)
    edges = [i for i in range(t0, t0 + 9 * bit_cycles) if trace[i] != trace[i - 1]]
    for e in edges:
      self.assertEqual((e - t0) % bit_cycles, 0, "edge off the bit grid")


def nrzi_stuff_tx_table():
  """USB-style NRZI with 6-ones bit stuffing. State = line level; counter counts ones (K = 6)."""
  table = [0] * 128
  for level in (0, 1):
    for b in (0, 1):
      table[lct_index(level, 0, 1, b)] = entry(1 - level, 1 - level, 0, 2)  # stuff: toggle, hold bit
      if b == 1:
        table[lct_index(level, 0, 0, 1)] = entry(level, level, 1, 1)
      else:
        table[lct_index(level, 0, 0, 0)] = entry(1 - level, 1 - level, 1, 2)
  return table


HUNT = 2


def nrzi_unstuff_rx_table():
  """Inverse of nrzi_stuff_tx_table. State = previous line level, or HUNT before the first
  transition from the idle level 0, which is the first bit (a 0) of the sync byte."""
  table = [0] * 128
  for sel1 in (0, 1):
    table[lct_index(HUNT, 0, sel1, 0)] = entry(HUNT, 0, 0, 2)
    table[lct_index(HUNT, 0, sel1, 1)] = entry(1, 0, 1, 2)
  for level in (0, 1):
    for a in (0, 1):
      table[lct_index(level, 0, 1, a)] = entry(a, 0, 0, 2)  # stuff bit: drop
      if a == level:
        table[lct_index(level, 0, 0, a)] = entry(level, 1, 1, 1)
      else:
        table[lct_index(level, 0, 0, a)] = entry(a, 0, 1, 2)
  return table


def nrzi_unstuff_decode(levels, start_level):
  out = []
  prev = start_level
  ones = 0
  for lv in levels:
    if ones == 6:
      ones = 0
      prev = lv
      continue
    if lv == prev:
      out.append(1)
      ones += 1
    else:
      out.append(0)
      ones = 0
    prev = lv
  return out


class TestLaneNrzi(unittest.TestCase):
  """Lane TX with an NRZI plus bit-stuffing table, looped back into lane RX on engine 1."""

  P = 4

  def setup_tx(self, chip):
    chip.host_write(0x6000 + 4 * 7, 1 | (0 << 2))   # uio[0] <- engine 0 logical pin 0 (A)
    chip.host_write(0x6000 + 4 * 8, 1 | (1 << 2))   # uio[1] <- engine 0 logical pin 1 (B)
    for j, w in enumerate(nrzi_stuff_tx_table()):
      chip.host_write(0x2000 + 4 * j, w)
    chip.host_write(0x5000, self.P)
    chip.host_write(0x5008, 0 | (1 << 4) | (2 << 8) | (6 << 16))   # A=0, B=1, sel1=counter hit, K=6
    chip.host_write(0x500C, 0b110 | (0b101 << 3))  # {oe, B, A}: sym 0 -> A=0 B=1, sym 1 -> A=1 B=0
    chip.host_write(0x5018, 8 | (1 << 6))   # LSR threshold 8, LSB first, FIFO attach
    load(chip, 0, [
      isa.encode("LANE", isa.lane("tx")),
      isa.encode("WAIT", isa.wait(1, "lane", isa.LANE_FLAGS["underrun"])),
      isa.encode("LANE", isa.lane("disable")),
      isa.encode("JMP", isa.jmp("always", 3)),
    ])

  def test_tx_waveform_decodes(self):
    chip = Chip()
    self.setup_tx(chip)
    data = [0xFF, 0x3C]
    for d in data:
      chip.host_write(0x7000, d)
      chip.step()  # one staged host word at a time (chip R19)
    start(chip, 0)
    levels = []
    pending = []
    for _ in range(40 * self.P):
      lane = chip.lanes[0]
      stepping = lane.mode == "tx" and lane.phase == self.P - 1 and not lane.lsr_empty()
      chip.step()
      pending = [c - 1 for c in pending]
      if stepping:
        pending.append(1)
      if pending and pending[0] == 0:
        pending.pop(0)
        levels.append(chip.uio_out & 1)
    bits = nrzi_unstuff_decode(levels, start_level=0)
    self.assertEqual(bits[:16], bits_lsb_first(bytes(data)))
    self.assertGreater(len(levels), 16, "a stuff bit should follow six ones")

  def test_loopback_rx(self):
    chip = Chip()
    self.setup_tx(chip)
    chip.host_write(0x6040 + 4 * 8, 5)   # engine 1 logical pin 0 <- uio_in[0]
    for j, w in enumerate(nrzi_unstuff_rx_table()):
      chip.host_write(0x3000 + 4 * j, w)
    chip.host_write(0x5100, self.P | (2 << 16))       # P, S = 2 (mid-symbol)
    chip.host_write(0x5104, 1 | (2 << 2) | (1 << 4))  # hard sync on either edge
    chip.host_write(0x5108, 0 | (1 << 4) | (2 << 8) | (6 << 16))
    chip.host_write(0x5118, 8 | (1 << 6))
    load(chip, 1, [
      isa.encode("LANE", isa.lane("state", HUNT)),
      isa.encode("LANE", isa.lane("rx")),
      isa.encode("JMP", isa.jmp("always", 2)),
    ])
    data = [0x80, 0xFF, 0x3C]  # sync byte 0x80 = bits 0000000 1, LSB first
    for d in data:
      chip.host_write(0x7000, d)
      chip.step()  # one staged host word at a time (chip R19)
    start(chip, 1)
    chip.run(3)
    start(chip, 0)
    for _ in range(60 * self.P):
      chip.set_inputs(0, chip.uio_out & chip.uio_oe)
      chip.step()
    got = [chip.host_read(0x7014) >> 24 for _ in range(chip.rxf[1].level())]
    self.assertEqual(got[:3], data)


class HostFifoReadTest(unittest.TestCase):
  def test_peek_then_pop(self):
    chip = Chip()
    chip.rxf[0].words = [0x11, 0x22]
    self.assertEqual(chip.host_peek(0x7004), 0x11)
    self.assertEqual(chip.rxf[0].level(), 2)  # a peek has no side effect
    chip.host_pop(0x7004)
    self.assertEqual(chip.rxf[0].words, [0x22])
    self.assertEqual(chip.err, 0)

  def test_prefetch_never_clocked_keeps_word(self):
    chip = Chip()
    chip.rxf[1].words = [0x33]
    chip.host_peek(0x7014)
    self.assertEqual(chip.rxf[1].words, [0x33])

  def test_underflow_at_pop_and_late_word_kept(self):
    chip = Chip()
    self.assertEqual(chip.host_peek(0x7004), 0)
    chip.rxf[0].words = [0x44]  # a word arrives between prefetch and pop
    chip.host_pop(0x7004)
    self.assertEqual(chip.rxf[0].words, [0x44])
    self.assertTrue(chip.err & (1 << 8))



class LctReadTest(unittest.TestCase):
  def test_read_returns_zero_while_lane_enabled(self):
    chip = Chip()
    chip.host_write(0x3000 + 4 * 5, 0x2A5)
    self.assertEqual(chip.host_peek(0x3000 + 4 * 5), 0x2A5)
    for mode in ("tx", "rx"):
      chip.lanes[1].mode = mode
      self.assertEqual(chip.host_peek(0x3000 + 4 * 5), 0)
    chip.lanes[1].mode = "off"
    self.assertEqual(chip.host_peek(0x3000 + 4 * 5), 0x2A5)

if __name__ == "__main__":
  unittest.main()
