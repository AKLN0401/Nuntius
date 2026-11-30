"""RC pulse-position sum signal (PPM, CPPM) as firmware: the chip as a receiver or flight-controller PPM source
(generator) and as the decoder of such a signal.

Same structure as protocols_sbus.py: firmware, external models, scenarios. Each scenario is `async def name(rig)`
and returns a dict of observables; the RTL test requires the same dict from the ISS. The frame oracle, the source
model and the pulse decoder are written from the description below, never from the firmware. Observables contain
only intervals between pad edges (host access takes different numbers of clocks on the ISS and the RTL).

Source of the description: PPM sum signals have no standard document. Everything below is from memory of the
widely published description (RC receiver and flight-controller documentation), not checked against a document:
  signal   one wire; the channels are the times between successive separator pulses
  channel  8 channels, each 1000 to 2000 us from the start of one separator pulse to the start of the next
  pulse    a separator pulse is 300 to 400 us wide (polarity differs between products; this design uses a low
           pulse on an idle-high line)
  frame    22.5 ms from the first pulse of a frame to the first pulse of the next; the sync gap is the interval after
           the 8th channel that fills the frame (22.5 ms minus the channel sum, at least 6.5 ms when all channels are
           at 2000 us); a receiver takes any interval above 2.7 ms as the sync gap
  pulses   a frame has 9 pulses: 8 channel intervals, then the sync gap closes the frame
Choices that are this design's, not the protocol's: the separator width is fixed at assembly time (350 us); the
host supplies the sync gap word (22.5 ms minus the channel sum) because the engine has no subtract; the
receiver firmware only captures pulse edge times (a 32-bit clock timestamp) and the host decoder does the
arithmetic, as the engine has no subtract; range limits are enforced by the decoder, not the generator.
"""

from protocols import Prog
from protocols_serial import EdgeLog, Proc

CLK_PER_US = 60

CH_COUNT = 8
CH_MIN_US, CH_MAX_US = 1000, 2000
SEP_MIN_US, SEP_MAX_US = 300, 400
SYNC_MIN_US = 2700
FRAME_US = 22500
SEP_US = 350
TAIL_US = 1500  # first channel interval of the next frame, which ends the sync gap at the receiver


# ---- Oracles from the description --------------------------------------------------------------------

def ppm_intervals(frames, frame_us=FRAME_US):
  """Interval list (us) of the given frames: per frame 8 channel values then the sync gap that fills frame_us."""
  out = []
  for ch in frames:
    assert len(ch) == CH_COUNT
    out += list(ch) + [frame_us - sum(ch)]
  return out


def ppm_decode_group(intervals, widths):
  """Verdict on the intervals and pulse widths (us) of one frame, taken between two sync gaps."""
  if len(intervals) != CH_COUNT:
    return {"status": "channel_count", "count": len(intervals)}
  for i, w in enumerate(widths):
    if not SEP_MIN_US <= w <= SEP_MAX_US:
      return {"status": "bad_separator", "channel": i + 1, "us": w}
  for i, v in enumerate(intervals):
    if not CH_MIN_US <= v <= CH_MAX_US:
      return {"status": "out_of_range", "channel": i + 1, "us": v}
  return {"status": "ok", "channels": list(intervals)}


def ppm_decode(pulses):
  """Frames from pulses [(fall time, rise time)] in clocks. Pulse k and k + 1 bound interval k; an interval above
  SYNC_MIN_US closes the group before it, which is decoded; intervals after the last sync gap belong to an
  unfinished frame and are not reported. Each frame also reports its length, first pulse to first pulse."""
  falls = [f for f, _ in pulses]
  us = lambda clocks: int(round(clocks / CLK_PER_US))
  frames, group, widths, start = [], [], [], falls[0] if falls else 0
  for k in range(len(pulses) - 1):
    iv = us(falls[k + 1] - falls[k])
    if iv > SYNC_MIN_US:
      v = ppm_decode_group(group, widths)
      v["frame_us"] = us(falls[k + 1] - start) if group else None
      frames.append(v)
      group, widths, start = [], [], falls[k + 1]
    else:
      group.append(iv)
      widths.append(us(pulses[k][1] - pulses[k][0]))
  return frames


def pulses_of(edges):
  """(fall, rise) pairs from an edge list [(time, level)]."""
  return [(t1, t2) for (t1, l1), (t2, l2) in zip(edges, edges[1:]) if l1 == 0 and l2 == 1]


# ---- Transmit: firmware ------------------------------------------------------------------------------
# Engine 0 at DIV 60 (one tick is 1 us). Logical pin 0 is pad 0 (uo_out[0]), idle high. The host pushes one word
# per interval: the time in us from this pulse start to the next. The firmware pulls it, drops the line for
# sep_us, raises it, and idles for the rest. The constants (4 and 5 ticks) are the instructions outside the two
# count-down loops; a pulled word of w us gives an interval of exactly w us when the FIFO is not empty.
def ppm_tx_prog(sep_us=SEP_US):
  p = Prog()
  p.set("pins", 1)
  p.label("iv").pull()
  p.set("pins", 0)
  p.mov("x", "none", "osr")
  p.add("x", -(sep_us + 4))
  p.set("y", sep_us - 5)
  p.label("low").jmp("y--", "low")
  p.set("pins", 1)
  p.label("high").jmp("x--", "high")
  p.jmp("always", "iv")
  return p.words()


# ---- Receive: firmware -------------------------------------------------------------------------------
# Engine 0 at DIV 1, logical input 0 = ui_in[3] (idle high). The firmware pushes the clock timestamp of each falling
# edge and then of the next rising edge: two words per pulse.
def ppm_rx_prog():
  p = Prog()
  p.label("pulse").wait(0, "pin", 0)
  p.in_("time", 32)
  p.push()
  p.wait(1, "pin", 0)
  p.in_("time", 32)
  p.push()
  p.jmp("always", "pulse")
  return p.words()


# ---- Line model --------------------------------------------------------------------------------------

class PpmSource:
  """A PPM source on ui_in[3] (idle high). pulses: (width us, interval us to the next pulse start); the last
  interval is not waited for."""

  def __init__(self, rig, pulses, lead=100 * CLK_PER_US):
    rig.drive_ui(3, 1)
    Proc(rig, self.run(rig, pulses, lead))

  def run(self, rig, pulses, lead):
    yield lead
    for width, interval in pulses:
      rig.drive_ui(3, 0)
      yield width * CLK_PER_US
      rig.drive_ui(3, 1)
      yield (interval - width) * CLK_PER_US


# ---- Scenarios ---------------------------------------------------------------------------------------

def good_frame(base=1000):
  return [base + 100 * i for i in range(CH_COUNT)]


async def scn_ppm_tx(rig, intervals=None, sep_us=SEP_US):
  """The chip as a PPM generator: send the intervals (us; default one full 22.5 ms frame) and decode the pad with
  the model. The tail interval is added so that the last sync gap has an end."""
  if intervals is None:
    intervals = ppm_intervals([[1000, 2000, 1500, 1250, 1750, 1000, 2000, 1500]])
  words = list(intervals) + [TAIL_US]
  edges = EdgeLog(rig, lambda r: r.pad_out(0))
  await rig.owner(0, 0, 0)
  await rig.engine_cfg(0, 60, 0)
  await rig.load(0, ppm_tx_prog(sep_us))
  await rig.start(0)
  total = sum(intervals) * CLK_PER_US
  for _ in range(total // 2000 + 200):
    while words and (await rig.levels())["tx0"] < rig.fifo_depth:
      await rig.tx_put(0, words.pop(0))
    await rig.cycle(2000)
    if not words and len(pulses_of(edges.edges)) == len(intervals) + 1:
      break
  await rig.cycle(500 * CLK_PER_US)
  pulses = pulses_of(edges.edges)
  assert len(pulses) == len(intervals) + 1, (len(pulses), len(intervals))
  assert await rig.err() == 0
  return {"frames": ppm_decode(pulses), "widths": sorted({r - f for f, r in pulses})}


async def scn_ppm_rx(rig, pulses):
  """The chip as a PPM decoder: the source plays pulses (width us, interval us) and a last pulse that ends the
  final interval; the firmware's timestamp words are decoded with the model."""
  PpmSource(rig, list(pulses) + [(SEP_US, 1)], lead=300 * CLK_PER_US)  # first: it drives the idle-high line
  await rig.insel(0, 0, 0)
  await rig.engine_cfg(0, 1, 0)
  await rig.load(0, ppm_rx_prog())
  await rig.start(0)
  words = []
  for _ in range(sum(i for _, i in pulses) * CLK_PER_US // 6000 + 400):
    words += await rig.rx_drain(0)
    if len(words) == 2 * (len(pulses) + 1):
      break
    await rig.cycle(6000)
  assert len(words) == 2 * (len(pulses) + 1), len(words)
  assert await rig.err() == 0
  t0 = words[0]
  pairs = [((words[i] - t0) & 0xFFFFFFFF, (words[i + 1] - t0) & 0xFFFFFFFF) for i in range(0, len(words), 2)]
  return {"frames": ppm_decode(pairs), "widths": sorted({r - f for f, r in pairs})}


def rx_pulses(intervals, sep_us=SEP_US):
  return [(sep_us, iv) for iv in intervals]
