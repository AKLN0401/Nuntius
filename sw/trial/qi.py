"""Qi receiver-to-transmitter packet (Wireless Power Consortium Qi, communications interface) as firmware.

Packet: preamble of 11 to 25 one-bits, then header, message and checksum bytes. Each byte is a start bit 0, eight data bits
LSB first, an odd parity bit, and a stop bit 1. The checksum is the XOR of the header and message bytes. Bits are
differentially bi-phase coded at 2 kbit/s: the level changes at every bit boundary, and a 1 also changes in the middle
of the bit. The checker below is written from that description, not from any decoder.

The chip sends header HEADER, the 8 payload bytes as the message, and the checksum byte. Time scale: one engine tick is DIV clocks, a half
bit is H ticks, so a bit is 2 * H * DIV = 300 clocks = 5 us at 60 MHz instead of 500 us: factor 100.
"""

import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
from protocols import Prog  # noqa: E402

PAYLOAD = bytes.fromhex("bb93d3d35edf6889")
HEADER = 0x86  # 0x80-0x87 carry an 8-byte message (size table below); not a packet type I know to be assigned (the decoder labels it Unknown)
PREAMBLE = 16
TRAIL = 2  # first bits of the next preamble: sigrok qi annotates the last byte only after a further bit
DIV, H = 5, 30  # engine DIV and ticks per half bit
HALF = DIV * H  # clocks per half bit
BIT = 2 * HALF
SCALE = 100  # real bit time 500 us / simulated bit time at 60 MHz (5 us)
SHIFTCFG = 1 << 5  # OSR shifts left: MSB first
PAD = 0  # output pad: uo_out[0], logical pin 0


def byte_bits(b):
  data = [(b >> i) & 1 for i in range(8)]
  return [0] + data + [1 - sum(data) % 2] + [1]


def packet_bits(payload):
  packet = bytes([HEADER]) + bytes(payload)
  checksum = 0
  for b in packet:
    checksum ^= b
  bits = [1] * PREAMBLE
  for b in packet + bytes([checksum]):
    bits += byte_bits(b)
  return bits


def halfbits(bits, level=0):
  """Differential bi-phase: toggle at every bit start, again mid-bit for a 1."""
  out = []
  for b in bits:
    level ^= 1
    out.append(level)
    if b:
      level ^= 1
    out.append(level)
  return out


def words(payload):
  """Half-bit levels, MSB first, 32 per FIFO word; idle level 0 is padded in front so the line starts quiet."""
  hb = halfbits(packet_bits(payload) + [1] * TRAIL)
  hb = [0] * (-len(hb) % 32) + hb
  return [sum(b << (31 - i) for i, b in enumerate(hb[k:k + 32])) for k in range(0, len(hb), 32)]


def prog():
  """One word is 32 half bits. Every OUT starts a half bit of H ticks: the loop body is OUT (delay H-2) and JMP; the last OUT
  is shortened by the JMP, PULL, and SET that follow it, so the half bits across a word boundary are as long as the rest."""
  p = Prog()
  p.set("pins", 0)
  p.label("main").pull()
  p.set("y", 30)
  p.label("loop").out("pins", 1, delay=H - 2)
  p.jmp("y--", "loop")
  p.out("pins", 1, delay=H - 4)
  p.jmp("always", "main")
  return p.words()


def edges(trace, pad=PAD):
  prev, out = 0, []
  for i, (uo, _, _) in enumerate(trace):
    v = (uo >> pad) & 1
    if v != prev:
      out.append(i)
    prev = v
  return out


class QiError(Exception):
  pass


def message_size(h):
  """Header to message size, WPC Qi table as I remember it; the coordinator's rule (1 + h/32, then 8 + (h-0xE0)/8) was tried and
  disagreed with the decoder's behaviour on 0xE4, so the table is unconfirmed by an independent source."""
  if h < 0x20:
    return 1
  if h < 0x80:
    return 2 + (h - 0x20) // 16
  if h < 0xE0:
    return 8 + (h - 0x80) // 8
  return 20 + (h - 0xE0) // 4


def decode(trace, pad=PAD, half=HALF):
  """Receiver of the packet: anchor on the first edge, sample the line in the middle of each half bit, require a transition
  at every bit boundary, then check framing, parity, and checksum. Returns the message bytes; the header sets the size."""
  e = edges(trace, pad)
  if not e:
    raise QiError("no edges")
  levels = []
  k = 0
  while e[0] + k * half + half // 2 < len(trace):
    levels.append((trace[e[0] + k * half + half // 2][0] >> pad) & 1)
    k += 1
  bits, prev = [], 0
  for a, b in zip(levels[0::2], levels[1::2]):
    if a == prev:
      break
    bits.append(1 if a != b else 0)
    prev = b
  n = 0
  while bits[n] == 1:
    n += 1
  if not 11 <= n <= 25:
    raise QiError("preamble of %d bits" % n)
  rest = bits[n:]
  data = []
  while len(data) < 2 or len(data) < message_size(data[0]) + 2:
    chunk = rest[11 * len(data):11 * len(data) + 11]
    if len(chunk) < 11:
      raise QiError("packet cut short after %d bytes" % len(data))
    s, d, par, stop = chunk[0], chunk[1:9], chunk[9], chunk[10]
    if s != 0 or stop != 1:
      raise QiError("framing of byte %d" % len(data))
    if (sum(d) + par) % 2 != 1:
      raise QiError("parity of byte %d" % len(data))
    data.append(sum(v << j for j, v in enumerate(d)))
  if any(v != 1 for v in rest[11 * len(data):]):
    raise QiError("bits after the checksum are not preamble ones")
  x = 0
  for b in data[:-1]:
    x ^= b
  if x != data[-1]:
    raise QiError("checksum %02x, expected %02x" % (data[-1], x))
  return bytes(data[1:-1])


def write_vcd(trace, path, pad=PAD):
  """Pad waveform with the time axis rescaled from the 20 ns bench clock to the 60 MHz design clock (x5/3 fewer ns per
  cycle: 16.667 ns) and multiplied by SCALE, so the bit time is 500 us. Timestamps in ns."""
  with open(path, "w") as f:
    f.write("$timescale 1 ns $end\n$scope module tb $end\n$var wire 1 q qi $end\n$upscope $end\n$enddefinitions $end\n")
    prev = None
    for i, (uo, _, _) in enumerate(trace):
      v = (uo >> pad) & 1
      if v != prev:
        f.write("#%d\n%dq\n" % (i * SCALE * 50 // 3, v))
        prev = v
    f.write("#%d\n%dq\n" % (len(trace) * SCALE * 50 // 3 + 5_000_000, 1 - prev))


async def scn_qi_tx(rig, payload=PAYLOAD):
  """Chip transmits the packet on uo_out[0]; the receiver model above decodes it from the pad."""
  await rig.owner(PAD, 0, 0)
  await rig.engine_cfg(0, DIV, SHIFTCFG)
  await rig.load(0, prog())
  ws = words(payload)
  for w in ws[:rig.fifo_depth]:
    await rig.tx_put(0, w)
  await rig.start(0)
  for w in ws[rig.fifo_depth:]:
    await rig.cycle(32 * HALF)
    await rig.tx_put_when_space(0, w)
  await rig.cycle((rig.fifo_depth + 1) * 32 * HALF + 4 * BIT)
  got = decode(rig.trace)
  assert got == bytes(payload), got.hex()
  assert await rig.err() == 0
  return {"payload": got.hex(), "half_bits": 2 * (len(packet_bits(payload)) + TRAIL)}


if __name__ == "__main__":
  # python3 qi.py > qi.asm: the firmware as assembler text is kept in sw/examples/trial_qi.asm
  print(len(prog()), "instructions")
