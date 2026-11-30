"""Flexibility trial: HDMI-CEC initiator firmware, a follower device model, and a decoder-independent
checker, all written from the HDMI-CEC specification (CEC bus section of HDMI 1.4b), not from the firmware.

The chip sends one directly addressed message: header 0x40 (initiator 4 = playback device 1,
destination 0 = TV), opcode 0x89 <Vendor Command> and the 8 payload bytes as its operands: 10 blocks.

Time scale 1:100. CEC times are given in real milliseconds and divided by 100 in simulation; a bit
period of 2.4 ms becomes 24 us (1440 clocks of 60 MHz). One engine tick (DIV 30) is 0.05 ms of CEC time.
rescale_vcd() converts the captured time to clock cycles (20 ns simulation clock) and maps cycles to
16.667 ns x 100 before sigrok decodes.

Line: one open-drain wire on uio[0] (pad 7, input pad 5) with a pull-up; the chip and the follower pull low.
"""

import sys

from protocols import Prog
from protocols_serial import SHIFTCFG_I2C_MASTER, EdgeLog, Proc, collect_rx, edge_runs

SCALE = 100
CLK_MHZ = 60  # chip clock 16.667 ns; the 20 ns cocotb clock only paces the simulation
DIV = 30
PAYLOAD = bytes.fromhex("8bbbab0f3cb1ad63")
HEADER, OPCODE = 0x40, 0x89
MESSAGE = [HEADER, OPCODE] + list(PAYLOAD)


def ms(x):
  """Real CEC milliseconds as simulated clock cycles."""
  return round(x * 1000 * CLK_MHZ / SCALE)


def cec_prog():
  """Initiator. TX FIFO word: bits 31:23 hold data byte (MSB first) then EOM; one word per block. A bit
  period is 48 ticks of 0.05 ms: logical 1 low 12 ticks (0.6 ms), logical 0 low 30 (1.5 ms), start bit low
  74 (3.7 ms) and 90 long (4.5 ms). The ACK bit is sent as 1 and the line is sampled 21 ticks (1.05 ms)
  after its falling edge. Delays are chosen so every fall to fall time is exact. The ISR collects one
  ACK bit per block (0 = acknowledged); it is pushed after the EOM block."""
  p = Prog()
  p.set("pindirs", 0)
  p.set("x", 24)
  p.label("idle").jmp("x--", "idle", delay=15)  # 25 * 16 ticks = 20 ms bus idle before the start bit
  p.set("pindirs", 1, delay=31)
  p.set("x", 0, delay=31)
  p.set("x", 0, delay=9)
  p.set("pindirs", 0, delay=11)
  p.label("blk").pull()
  p.set("x", 8)
  p.label("bit").out("y", 1)
  p.jmp("!y", "b0")
  p.set("pindirs", 1, delay=11)
  p.set("pindirs", 0, delay=31)
  p.jmp("x--", "bit", delay=1)
  p.set("x", 0)
  p.set("x", 0)
  p.label("ack").set("pindirs", 1, delay=11)
  p.set("pindirs", 0, delay=8)
  p.in_("pins", 1, delay=21)
  p.jmp("!y", "blk")
  p.push()
  p.label("end").jmp("always", "end")
  p.label("b0").set("pindirs", 1, delay=29)
  p.set("pindirs", 0, delay=13)
  p.jmp("x--", "bit", delay=1)
  p.set("x", 0)
  p.jmp("always", "ack")
  return p.words()


def cec_words(message):
  last = len(message) - 1
  return [(((b << 1) | (i == last)) << 23) for i, b in enumerate(message)]


class CecBus:
  """Wired-AND line on uio[0]; the follower pulls it low with node_low."""

  def __init__(self, rig):
    self.node_low = 0
    self.level = 1
    self.t = 0
    rig.drive_uio(0, 1)
    rig.devices.append(self)
    self.log = EdgeLog(rig, lambda r: self.level)

  def step(self, rig):
    chip_low = (rig.uio_oe & 1) and not (rig.uio_out & 1)
    self.level = 0 if chip_low or self.node_low else 1
    self.t = rig.t
    rig.drive_uio(0, self.level)


def follower(bus, addr, rx):
  """Follower at logical address addr. Start bit: low 3.7 +- 0.2 ms, 4.5 +- 0.2 ms from fall to fall.
  Data bit: sampled 1.05 ms after the falling edge. Block: 8 data bits MSB first, EOM, ACK. On a message
  directed to addr the follower pulls the line low through the ACK bit until 1.5 ms after its fall.
  rx collects (byte, eom) of every block."""
  while True:
    yield lambda: bus.level == 0
    t_start = bus.t
    yield lambda: bus.level == 1
    low = bus.t - t_start
    yield lambda: bus.level == 0
    if not (ms(3.5) <= low <= ms(3.9) and ms(4.3) <= bus.t - t_start <= ms(4.7)):
      continue
    directed = None
    eom = 0
    while not eom:
      bits = []
      for i in range(10):
        if i == 8 and directed is None:
          directed = sum(v << (7 - k) for k, v in enumerate(bits[:8])) & 0xF == addr
        if i == 9 and directed:
          bus.node_low = 1
        yield ms(1.05)
        bits.append(bus.level)
        if i == 9:
          break
        yield lambda: bus.level == 1
        yield lambda: bus.level == 0
      yield ms(1.5) - ms(1.05)
      bus.node_low = 0
      byte = sum(b << (7 - k) for k, b in enumerate(bits[:8]))
      eom = bits[8]
      rx.append((byte, eom))
      yield lambda: bus.level == 1 or eom
      yield lambda: bus.level == 0 or eom


def check_line(edges):
  """Decode the line edges by the CEC timing windows, independent of the chip and the follower. Returns
  [(byte, eom, ack)] with ack = 1 when the follower pulled the ACK bit low (low time of a logical 0)."""
  runs = edge_runs(edges)
  assert ms(3.5) <= runs[0][1] - runs[0][0] <= ms(3.9), "start bit low time"
  assert ms(4.3) <= runs[1][0] - runs[0][0] <= ms(4.7), "start bit period"
  bits = []
  for k, (fall, rise) in enumerate(runs[1:]):
    low = rise - fall
    assert ms(0.4) <= low <= ms(0.8) or ms(1.3) <= low <= ms(1.7), "bit %d low time %d" % (k, low)
    if k + 2 < len(runs):
      assert ms(2.05) <= runs[k + 2][0] - fall <= ms(2.75), "bit %d period" % k
    bits.append(1 if low < ms(1.05) else 0)
  assert len(bits) % 10 == 0, "%d bits" % len(bits)
  out = []
  for b in range(0, len(bits), 10):
    blk = bits[b:b + 10]
    out.append((sum(v << (7 - i) for i, v in enumerate(blk[:8])), blk[8], 1 - blk[9]))
  return out


async def scn_cec(rig, addr=0, message=MESSAGE):
  """Returns the blocks seen on the line (byte, eom, acked), the follower's view, and the chip's ACK
  word (one bit per block, 0 = acknowledged)."""
  bus = CecBus(rig)
  rx = []
  Proc(rig, follower(bus, addr, rx))
  await rig.owner(7, 0, 0)
  await rig.insel(0, 0, 5)
  await rig.engine_cfg(0, DIV, SHIFTCFG_I2C_MASTER)
  await rig.load(0, cec_prog())
  words = cec_words(message)
  for w in words[:rig.fifo_depth]:
    await rig.tx_put(0, w)
  await rig.start(0)
  for w in words[rig.fifo_depth:]:
    await rig.tx_put_when_space(0, w)
  got = []
  await collect_rx(rig, 0, got, 1, ms(100) + ms(4.5) * 2 * len(words))
  await rig.cycle(ms(5))
  blocks = check_line(bus.log.edges)
  assert await rig.err() == 0
  return {"blocks": blocks, "follower": rx, "acks": got[0]}


def rescale_vcd(src, dst):
  """vcd_pins.py output -> one-channel VCD 'cec' (from u0) in microseconds, times multiplied by SCALE.
  One falling edge 5 ms after the last event closes the final bit for the decoder (the next message's start)."""
  with open(src) as f, open(dst, "w") as out:
    ident = None
    for line in f:
      tok = line.split()
      if tok[:1] == ["$var"] and tok[4] == "u0":
        ident = tok[3]
      elif tok[:1] == ["$enddefinitions"]:
        break
    out.write("$timescale 1us $end\n$scope module tb $end\n$var wire 1 c cec $end\n$upscope $end\n$enddefinitions $end\n")
    t = last = None
    for line in f:
      if line.startswith("#"):
        t = round(int(line[1:]) // 20000 * 1e6 / CLK_MHZ * SCALE / 1e6)  # cycles -> us
      elif line.strip() and line.strip()[1:] == ident and line[0] != last:
        last = line[0]
        out.write("#%d\n%sc\n" % (t, line[0]))
    out.write("#%d\n0c\n" % (t + 5000))


if __name__ == "__main__":
  rescale_vcd(sys.argv[1], sys.argv[2])
