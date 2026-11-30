"""PSI5 (Peripheral Sensor Interface 5) as firmware: the chip as a sensor that transmits data frames (asynchronous
or answering an ECU sync pulse in a time slot) and as an ECU-side receiver that decodes frames.

Same structure as protocols_sbus.py: firmware, external models, scenarios. Each scenario is `async def name(rig)`
and returns a dict of observables; the RTL test requires the same dict from the ISS. The frame oracle, the source
model and the line decoder are written from the description below, never from the firmware. Observables contain
only intervals between pad edges (host access takes different numbers of clocks on the ISS and the RTL).

Source of the description: the PSI5 specification (v1.3 / v2.x, PSI5 consortium) was not at hand; everything below
is as recalled and not checked against the document:
  physical  the sensor modulates its supply current; the ECU sees a low-current and a high-current level. This
            design represents the current as a digital level: idle (base current) low, high current high
  rate      125 kbit/s (bit 8 us) or 189 kbit/s (bit 5.29 us); this design runs 187.5 kbit/s (bit 5.33 us, 0.8
            percent below 189) because the engine divider is an integer
  coding    Manchester: every bit has a level change in its middle; a 0 is high then low, a 1 is low then high
  frame     2 start bits (S1 S2, both 0), the data field (10 bits, or 16 or 20 bits in the larger variants) sent
            LSB first, then the error detection: 3-bit CRC, or 1 parity bit
  CRC       polynomial x^3 + x + 1, register preset 111, fed the data bits in transmission order; the CRC is sent
            MSB first, so the register is 0 after the check bits too. Parity: even over the data bits
  sync mode the ECU raises its supply for a sync pulse; the sensor answers in its time slot, a fixed delay after the
            pulse. Asynchronous mode: the sensor sends frames at its own period
Uncertain in this recollection: the values of the start bits, the Manchester polarity, the bit order of the CRC,
and every slot timing. Choices that are this design's, not the protocol's: the slot timing constants below (slot k
starts SLOT_BASE_US + k * SLOT_PITCH_US after the rising edge of the sync pulse, with a tolerance), the sync pulse
width, the data field widths tested, and the receiver sampling each bit once, in the middle of its second half
(a Manchester violation is therefore seen only through the check bits).
"""

import lct
from protocols import Prog, lane_setup
from protocols_serial import EdgeLog, Proc, level_at

CLK_PER_US = 60
LSR_EMPTY = 1  # lane flag number

HALF = 20  # engine ticks per half bit
DIV_125K = 12  # half bit 240 clocks, bit 480 clocks (8 us)
DIV_189K = 8  # half bit 160 clocks, bit 320 clocks (187.5 kbit/s)

SLOT_BASE_US, SLOT_PITCH_US, SLOT_TOL_US = 40, 250, 12
SYNC_WIDTH_US = 16
START_BITS = (0, 0)
FRAME_OVERHEAD_TICKS = 17  # engine ticks of a frame outside the bit loop and the idle loop, plus the CRC wait (measured)
SLOT_OVERHEAD_TICKS = 4  # ticks from the sync edge to the first bit beyond the delay loop (measured)

CHECKS = {"crc3": 3, "parity": 1}
SEEDS = {"crc3": 7, "parity": 0}
LANE_CRC = {"crc3": (3, 3), "parity": (1, 1)}  # (polynomial without the top term, width)


def bit_clocks(div):
  return 2 * HALF * div


# ---- Oracles from the description --------------------------------------------------------------------

def psi5_check_bits(data, n, check):
  """Error detection bits as sent, from the data field of n bits."""
  bits = [(data >> i) & 1 for i in range(n)]
  if check == "parity":
    return [sum(bits) & 1]
  reg = 0b111
  for b in bits:
    fb = b ^ (reg >> 2)
    reg = (reg << 1) & 0b111
    if fb:
      reg ^= 0b011
  return [(reg >> 2) & 1, (reg >> 1) & 1, reg & 1]


def psi5_frame_bits(data, n, check, bad_check=False, start=START_BITS):
  """Bits of one frame in transmission order. bad_check inverts the last check bit."""
  assert 0 <= data < (1 << n)
  chk = psi5_check_bits(data, n, check)
  if bad_check:
    chk[-1] ^= 1
  return list(start) + [(data >> i) & 1 for i in range(n)] + chk


def psi5_decode_bits(bits, n, check):
  """Verdict on the bits of one received frame."""
  c = CHECKS[check]
  if len(bits) != 2 + n + c:
    return {"status": "length_error", "length": len(bits)}
  if tuple(bits[:2]) != START_BITS:
    return {"status": "bad_start"}
  data = sum(b << i for i, b in enumerate(bits[2:2 + n]))
  if bits[2 + n:] != psi5_check_bits(data, n, check):
    return {"status": "bad_check"}
  return {"status": "ok", "data": data}


def psi5_levels(bits):
  """Half-bit line levels, two per bit."""
  return [lv for b in bits for lv in (1 - b, b)]


def decode_line(edges, b, nbits):
  """Frames on the line from its edge list [(time, level)]: (start time, bits or None for a Manchester violation).
  A frame starts at a rising edge after the previous frame; each half bit is sampled in its middle."""
  out, next_ok = [], 0
  for t, lv in edges:
    if lv != 1 or t < next_ok:
      continue
    bits = []
    for k in range(nbits):
      a, c = (level_at(edges, t + k * b + b // 4), level_at(edges, t + k * b + 3 * b // 4))
      bits.append(c if a != c else None)
    out.append((t, None if None in bits else bits))
    next_ok = t + nbits * b
  return out


def slot_of(offset_clocks):
  """Nearest slot index and whether the offset is inside that slot's tolerance."""
  k = max(0, round((offset_clocks - SLOT_BASE_US * CLK_PER_US) / (SLOT_PITCH_US * CLK_PER_US)))
  return k, abs(offset_clocks - (SLOT_BASE_US + k * SLOT_PITCH_US) * CLK_PER_US) <= SLOT_TOL_US * CLK_PER_US


# ---- Transmit: firmware ------------------------------------------------------------------------------
# Engine 0 at DIV_125K or DIV_189K (HALF = 20 ticks per half bit). Logical pin 0 is pad 0 (uo_out[0], idle low);
# logical input 0 is ui_in[3] (the ECU sync pulse). The host pushes one word per frame: the data field in the low
# n bits. The lane is a check calculator (as in protocols_sbus.py): the NRZ table shifting the LSR LSB first, one bit
# per clock, into the CRC unit (crc3: width 3 polynomial 3 preset 7; parity: width 1 polynomial 1 preset 0). The
# firmware builds the word S1 S2 data check (check MSB first, via a bit reverse) in the OSR and sends it LSB first,
# two half bits per bit. Sync mode waits for a rising edge on the input and then for the slot delay; asynchronous
# mode idles after each frame so that frame starts are `period_ticks` apart.
def tx_period_ticks(period_us, n, check, div):
  """Idle-loop count that puts frame starts period_us apart; the CRC wait lasts one tick per div clocks of the
  n + 1 clocks the lane needs."""
  return period_us * CLK_PER_US // div - FRAME_OVERHEAD_TICKS - -(-(n + 1) // div) - 2 * HALF * (n + CHECKS[check] + 2)


def tx_slot_ticks(delay_us, div):
  return delay_us * CLK_PER_US // div - SLOT_OVERHEAD_TICKS


def shiftcfg_tx(n, check):
  return (n + CHECKS[check] + 2) | (1 << 13)  # OSR threshold = frame bits, OSR shifts right, ISR shifts left


def psi5_tx_prog(n=10, check="crc3", slot_ticks=None, period_ticks=None, half=HALF):
  c = CHECKS[check]
  p = Prog()
  p.set("pins", 0)
  p.lane("crcon")
  p.lane("tx")
  p.label("frame").pull()
  p.mov("x", "none", "osr")
  p.set("y", SEEDS[check])
  p.mov("crc", "none", "y")
  p.mov("lsr", "none", "x")
  p.wait(1, "lane", LSR_EMPTY)
  p.mov("osr", "reverse", "crc")
  p.out("null", 32 - c)
  p.out("y", c)
  p.mov("isr", "none", "y")
  p.in_("x", n)
  p.in_("null", 2)
  p.mov("osr", "none", "isr")
  if slot_ticks is not None:
    p.wait(0, "pin", 0)
    p.wait(1, "pin", 0)
    p.set("x", slot_ticks)
    p.label("slot").jmp("x--", "slot")
  p.label("bit").out("y", 1)
  p.mov("pins", "invert", "y", delay=half - 1)
  p.mov("pins", "none", "y", delay=half - 3)
  p.jmp("!osre", "bit")
  p.set("y", 0)
  p.set("pins", 0)
  if period_ticks is not None:
    p.set("x", period_ticks)
    p.label("idle").jmp("x--", "idle")
  p.jmp("always", "frame")
  return p.words()


# ---- Receive: firmware -------------------------------------------------------------------------------
# Engine 0, logical input 0 = ui_in[3]. After a rising edge (the first half of S1, a 0) each bit is sampled once, in
# the middle of its second half, which is the bit value. The n + c + 2 samples fill the ISR (first sample highest).
# The start bits are split off, the data and check bits go through the CRC unit MSB first (the register is 0 for
# a valid frame), and two words are pushed: the data and check bits as received (first bit highest), then
# remainder << 2 | start bits. A valid frame has a second word of 0.
def shiftcfg_rx():
  return 1 << 13  # ISR shifts left


def psi5_rx_prog(n=10, check="crc3", half=HALF):
  c = CHECKS[check]
  b = 2 * half
  m = n + c
  spare = b - 2 - 31  # ticks the sample instruction's delay field cannot cover
  p = Prog()
  p.lane("crcon")
  p.lane("tx")
  p.label("frame").wait(0, "pin", 0)
  p.wait(1, "pin", 0)
  p.set("x", m + 1, delay=(3 * half) // 2 - 2)
  p.label("smp").in_("pins", 1, delay=31)
  p.set("t", 0, delay=spare - 1)
  p.jmp("x--", "smp")
  p.mov("osr", "none", "isr")
  p.out("null", m)
  p.out("y", 2)
  p.mov("osr", "none", "isr")
  p.out("x", m)
  p.set("t", SEEDS[check])
  p.mov("crc", "none", "t")
  p.mov("isr", "none", "x")
  p.in_("null", 32 - m)
  p.mov("lsr", "none", "isr")
  p.wait(1, "lane", LSR_EMPTY)
  p.mov("isr", "none", "x")
  p.push()
  p.mov("isr", "none", "crc")
  p.in_("y", 2)
  p.push()
  p.jmp("always", "frame")
  return p.words()


# ---- Line models -------------------------------------------------------------------------------------

class PsiSource:
  """A sensor on ui_in[3] (idle low). frames: (bits, idle clocks after the frame)."""

  def __init__(self, rig, frames, b, lead=20 * 480):
    self.frames, self.b, self.lead = frames, b, lead
    rig.drive_ui(3, 0)
    Proc(rig, self.run(rig))

  def run(self, rig):
    yield self.lead
    for bits, idle in self.frames:
      for lv in psi5_levels(bits):
        rig.drive_ui(3, lv)
        yield self.b // 2
      rig.drive_ui(3, 0)
      yield idle


class SyncSource:
  """An ECU on ui_in[3] (idle low): `count` sync pulses of SYNC_WIDTH_US every `period` clocks. rises holds the
  time of each rising edge."""

  def __init__(self, rig, count, period, lead=100 * CLK_PER_US):
    self.rises = []
    rig.drive_ui(3, 0)
    Proc(rig, self.run(rig, count, period, lead))

  def run(self, rig, count, period, lead):
    yield lead
    for _ in range(count):
      self.rises.append(rig.t)
      rig.drive_ui(3, 1)
      yield SYNC_WIDTH_US * CLK_PER_US
      rig.drive_ui(3, 0)
      yield period - SYNC_WIDTH_US * CLK_PER_US


# ---- Transmit scenarios ------------------------------------------------------------------------------

async def tx_setup(rig, n, check, div, **kw):
  await rig.owner(0, 0, 0)
  await rig.insel(0, 0, 0)
  await rig.engine_cfg(0, div, shiftcfg_tx(n, check))
  code = lct.nrz()
  await lane_setup(rig, 0, code.tx.table, code.outmap, p=1, lsr_t=n, lsb_first=True, crc=LANE_CRC[check],
                   pin_a=6, pin_b=7)
  await rig.load(0, psi5_tx_prog(n, check, **kw))
  await rig.start(0)


async def feed(rig, words, run_clocks):
  """Push the words as the FIFO empties and run for run_clocks."""
  for _ in range(run_clocks // 500 + 1):
    while words and (await rig.levels())["tx0"] < rig.fifo_depth:
      await rig.tx_put(0, words.pop(0))
    await rig.cycle(500)


async def scn_psi5_tx(rig, data=(0x2A5, 0x000, 0x3FF), n=10, check="crc3", div=DIV_125K, period_us=300):
  """The chip as an asynchronous sensor: send the data words and decode them from pad 0 with the model. Returns the
  decoded frames and the measured line timing in clocks."""
  b = bit_clocks(div)
  edges = EdgeLog(rig, lambda r: r.pad_out(0))
  period_ticks = tx_period_ticks(period_us, n, check, div)
  await tx_setup(rig, n, check, div, period_ticks=period_ticks)
  await feed(rig, list(data), (len(data) + 1) * period_us * CLK_PER_US)
  nbits = n + CHECKS[check] + 2
  frames = decode_line(edges.edges, b, nbits)
  assert len(frames) == len(data), (len(frames), len(data))
  assert all(bits is not None for _, bits in frames), "Manchester violation"
  decoded = [psi5_decode_bits(bits, n, check) for _, bits in frames]
  assert decoded == [{"status": "ok", "data": d} for d in data], decoded
  starts = [t for t, _ in frames]
  widths = [t2 - t1 for (t1, _), (t2, _) in zip(edges.edges, edges.edges[1:])]
  assert await rig.err() == 0
  return {"frames": decoded, "half": min(widths), "period": sorted({y - x for x, y in zip(starts, starts[1:])}),
          "frame_time": sorted({edges.edges[-1][0] - starts[-1]}), "n": n, "check": check}


async def scn_psi5_sync(rig, data=(0x155, 0x2AA, 0x3FF), n=10, check="crc3", div=DIV_125K,
                        delay_us=SLOT_BASE_US, sync_period_us=1000, pulses=None):
  """The chip as a sensor answering ECU sync pulses delay_us after each; the ECU model checks the slot of each answer.
  Each pulse has its own frame in `data`; pulses beyond len(data) get no answer (the firmware waits for a word)."""
  b = bit_clocks(div)
  pulses = len(data) if pulses is None else pulses
  edges = EdgeLog(rig, lambda r: r.pad_out(0))
  slot_ticks = tx_slot_ticks(delay_us, div)
  await tx_setup(rig, n, check, div, slot_ticks=slot_ticks)
  for w in data[:rig.fifo_depth]:
    await rig.tx_put(0, w)
  ecu = SyncSource(rig, pulses, sync_period_us * CLK_PER_US)
  await rig.cycle((pulses + 1) * sync_period_us * CLK_PER_US)
  nbits = n + CHECKS[check] + 2
  frames = decode_line(edges.edges, b, nbits)
  out = []
  for i, rise in enumerate(ecu.rises):
    nxt = ecu.rises[i + 1] if i + 1 < len(ecu.rises) else float("inf")
    mine = [(t, bits) for t, bits in frames if rise < t < nxt]
    if not mine:
      out.append({"answer": None})
      continue
    t, bits = mine[0]
    k, ok = slot_of(t - rise)
    out.append({"answer": psi5_decode_bits(bits, n, check), "slot": k, "in_window": ok})
  assert await rig.err() == 0
  return {"pulses": out}


# ---- Receive scenario --------------------------------------------------------------------------------

IDLE = 100 * CLK_PER_US


async def scn_psi5_rx(rig, frames=((0x2A5, False, False), (0x3FF, True, False), (0x001, False, True)), n=10,
                      check="crc3", div=DIV_125K):
  """The chip as an ECU receiver: the source sends frames (data, bad check, bad start bit) and the chip's word pairs
  are decoded."""
  b = bit_clocks(div)
  await rig.insel(0, 0, 0)
  await rig.engine_cfg(0, div, shiftcfg_rx())
  code = lct.nrz()
  await lane_setup(rig, 0, code.tx.table, code.outmap, p=1, lsr_t=n + CHECKS[check], lsb_first=False,
                   crc=LANE_CRC[check], pin_a=6, pin_b=7)
  await rig.load(0, psi5_rx_prog(n, check))
  await rig.start(0)
  sent, want = [], []
  for d, bad_check, bad_start in frames:
    bits = psi5_frame_bits(d, n, check, bad_check=bad_check, start=(0, 1) if bad_start else START_BITS)
    sent.append((bits, IDLE))
    want.append(psi5_decode_bits(bits, n, check))
  PsiSource(rig, sent, b)
  c = CHECKS[check]
  words = []
  for _ in range((len(frames) * (n + c + 2) * b + len(frames) * IDLE) // 500 + 2000):
    words += await rig.rx_drain(0)
    if len(words) >= 2 * len(frames):
      break
    await rig.cycle(500)
  got = []
  for raw, flags in zip(words[0::2], words[1::2]):
    if flags & 3:
      got.append({"status": "bad_start"})
    elif flags >> 2:
      got.append({"status": "bad_check"})
    else:
      bits = [(raw >> (n + c - 1 - i)) & 1 for i in range(n)]
      got.append({"status": "ok", "data": sum(x << i for i, x in enumerate(bits))})
  assert got == want, (got, want)
  assert await rig.err() == 0
  return {"frames": got, "words": len(words)}
