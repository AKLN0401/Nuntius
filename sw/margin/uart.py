"""UART device models with derived tolerances, and the M1 (rate stress) and M2 (sample-point scan) trials.

All times are in clocks. A frame is 8N1, least significant bit first: bit index i = 0 is the start bit,
1..8 the data bits, 9 the stop bit.

Receiver model (device receives; the chip transmits)
----------------------------------------------------
Sampling rule: a tick grid (time zero is the first clock at which the chip drives the idle level) of Q clocks (tick times n with n % Q == phase), N ticks per nominal bit,
Pd = N * Q. The line is sampled at every tick. A start is detected at the first tick whose sample is 0
after a tick whose sample was 1. Bit i is the majority of three samples taken h-1, h and h+1 ticks
after N * i ticks past the detection tick (h = N / 2 is the centre). Start must read 0 and stop must
read 1, else the frame is rejected.

Derivation. Let t_s be the first clock at which the line is 0 and t_d the detection tick,
delta = t_d - t_s, 0 <= delta < Q. The chip sends bit i during the clocks [t_s + i*T, t_s + (i+1)*T - 1].
The samples of bit i are at t_d + i*Pd + (h-1+c)*Q, c = 0, 1, 2. A bit is read correctly when at least two
samples fall inside its window.
  Slow (T > Pd): samples move earlier relative to the windows. Samples c = 1, 2 are the two latest; the
  binding case is the stop bit (i = 9) after a data bit D7 = 0, whose window starts at t_s + 9T. Needing
  t_d + 9*Pd + h*Q >= t_s + 9*T gives  T <= Pd + floor((delta + h*Q) / 9).
  Fast (T < Pd): samples move later. Samples c = 0, 1 are the two earliest; the binding case is D7 = 0
  (i = 8, followed by the stop bit 1), whose window ends at t_s + 9*T - 1. Needing
  t_d + 8*Pd + h*Q <= t_s + 9*T - 1 gives  T >= Pd - floor((Pd - h*Q - delta - 1) / 9).
Earlier bits have smaller i and a larger margin. The data bytes must therefore have D7 = 0.

Transmitter model (device transmits; the chip receives)
-------------------------------------------------------
Bit k is nominally on the line during [t0 + k*T, t0 + (k+1)*T - 1] with its own period T. A rising edge
(0 to 1) is late by `skew` clocks (duty-cycle distortion); falling edges are on time. The chip lane uses no
resynchronization after the first edge (the first edge is always hard, R22), so the strobe for bit i is
at t0 + S + i*P (P = lane period; the strobe reads the pin S clocks after the edge: the synchronizer delay
cancels, because the edge is detected d clocks after it and the strobe is S clocks after the detection).
Bit i is read correctly when t0 + i*T + (skew if bit i is a rising bit) <= t0 + S + i*P <= t0 + (i+1)*T - 1
(a 0 bit before a rising edge extends to (i+1)*T + skew - 1, which is looser). With D = T - P the
passing sample offsets are the intersection over i = 0..9 of
  S >= i*D + skew (rising bits)   and   S <= (i+1)*T - 1 - i*P = T - 1 + i*D (bits followed by a falling edge).
The stop bit has no later edge, so its upper bound does not apply.
"""

import isa
import lct
import protocols as pr
from rig import Rig

IDLE_FRAMES = 2


def frame_bits(byte):
  return [0] + [(byte >> i) & 1 for i in range(8)] + [1]


def majority(samples):
  return int(sum(samples) >= 2)


class UartRxModel:
  """Device receiver. Reads output pad `pad`. frames: list of (byte, stop_ok); deltas: detection latencies."""

  def __init__(self, rig, pad, oversample=16, centre=8, tick=32, phase=0, on_frame=None):
    self.pad, self.n_over, self.h, self.q, self.phase = pad, oversample, centre, tick, phase
    self.on_frame = on_frame
    self.frames, self.deltas = [], []
    self.n = None
    self.prev_sample = 0
    self.prev_clock = 0
    self.last_fall = None
    self.k = None
    self.samples = {}
    rig.devices.append(self)

  def step(self, rig):
    v = rig.pad_out(self.pad)
    if self.n is None:
      if v == 0:
        return
      self.n = 0
    if self.prev_clock == 1 and v == 0:
      self.last_fall = self.n
    self.prev_clock = v
    if (self.n - self.phase) % self.q == 0:
      self.tick(rig, v)
    self.n += 1

  def tick(self, rig, v):
    if self.k is None:
      if self.prev_sample == 1 and v == 0:
        self.k = 0
        self.samples = {}
        self.delta = self.n - self.last_fall
      self.prev_sample = v
      return
    self.k += 1
    i, c = divmod(self.k - (self.h - 1), self.n_over)
    if self.k >= self.h - 1 and c < 3 and i <= 9:
      self.samples.setdefault(i, []).append(v)
    if self.k == self.n_over * 9 + self.h + 1:
      bits = [majority(self.samples[i]) for i in range(10)]
      self.k = None
      self.prev_sample = v
      if bits[0] == 0:
        self.deltas.append(self.delta)
        self.frames.append((sum(b << i for i, b in enumerate(bits[1:9])), bits[9] == 1))
        if self.on_frame:
          self.on_frame(rig, self.frames[-1])


def eye_limits(p, t, skew, byte=0x55):
  """Derived passing range (S_min, S_max) of the chip sample offset for a device transmitting `byte` with
  period t into a lane of period p (docstring derivation); S_max = p - 1 is the TIMER limit and S = 0 is
  never sampled after the first hard sync (the strobe at phase 0 is P clocks after the edge)."""
  bits = frame_bits(byte)
  d = t - p
  lo, hi = 1, p - 1
  for i, b in enumerate(bits):
    rising = b == 1 and i >= 1 and bits[i - 1] == 0
    lo = max(lo, i * d + (skew if rising else 0))
    if i < 9:
      nxt_rising = bits[i + 1] == 1 and b == 0
      hi = min(hi, t - 1 + i * d + (skew if nxt_rising else 0))
  return lo, hi


def rx_limits(oversample, centre, tick, delta):
  """Derived passing range (T_min, T_max) of the chip's bit period, in clocks (docstring derivation)."""
  pd = oversample * tick
  t_max = pd + (delta + centre * tick) // 9
  t_min = pd - (pd - centre * tick - delta - 1) // 9
  return t_min, t_max


def tx_firmware(t, lead):
  """Chip 8N1 transmitter on logical pin 0, bit period exactly t clocks (engine DIV 1, t >= 5).
  Idles high for about `lead` clocks first. Bytes come from the TX FIFO; each frame is followed by two idle bits."""
  p = pr.Prog()
  p.set("pins", 1)
  p.set("y", lead)
  p.label("lead").jmp("y--", "lead")
  p.label("frame").pull()
  p.set("x", 7)
  p.set("pins", 0)
  p.set("y", t - 3)
  p.label("s").jmp("y--", "s")
  p.label("bit").out("pins", 1)
  p.set("y", t - 4)
  p.label("d").jmp("y--", "d")
  p.jmp("x--", "bit")
  p.set("pins", 1)
  p.set("y", 3 * t - 4)
  p.label("e").jmp("y--", "e")
  p.jmp("always", "frame")
  return p.words()


LEAD = 600
M1_BYTE = 0x55


async def m1_run(rig, t, model_kw, byte=M1_BYTE, lead=LEAD):
  """The chip sends one byte with bit period t clocks to a receiver model. Returns the model."""
  await rig.owner(0, 0, 0)
  await rig.engine_cfg(0, 1)
  await rig.load(0, tx_firmware(t, lead))
  model = UartRxModel(rig, 0, **model_kw)
  await rig.tx_put(0, byte)
  await rig.start(0)
  await rig.run_until(lambda: len(model.frames) >= 1, lead + 20 * t)
  return model


def m1_trial(model_kw, byte=M1_BYTE):
  """trial(rig, t, y): true when the model decodes the byte with a good stop bit."""
  async def trial(rig, t, y=None):
    model = await m1_run_safe(rig, t, model_kw, byte)
    return model.frames == [(byte, True)]
  return trial


async def m1_run_safe(rig, t, model_kw, byte):
  """As m1_run but a frame the model rejects ends the run by timeout instead of failing."""
  await rig.owner(0, 0, 0)
  await rig.engine_cfg(0, 1)
  await rig.load(0, tx_firmware(t, LEAD))
  model = UartRxModel(rig, 0, **model_kw)
  await rig.tx_put(0, byte)
  await rig.start(0)
  await rig.cycle(LEAD + 13 * t + 2 * model.q * model.n_over)
  return model


class UartTxModel:
  """Device transmitter on ui_in[bit]: one frame with bit period t whose rising edges are `skew` clocks late."""

  def __init__(self, rig, bit, t, skew, byte):
    self.bit, self.t, self.skew = bit, t, skew
    self.bits = frame_bits(byte)
    self.t0 = None
    rig.drive_ui(bit, 1)
    rig.devices.append(self)

  def begin(self, rig, at=0):
    self.t0 = rig.t + at + 1  # the first drive is made after the next clock

  def level(self, tau):
    if tau < 0 or tau >= 10 * self.t:
      return 1
    k = tau // self.t
    b = self.bits[k]
    if b == 1 and k >= 1 and self.bits[k - 1] == 0 and tau < k * self.t + self.skew:
      return 0
    return b

  def step(self, rig):
    if self.t0 is not None:
      rig.drive_ui(self.bit, self.level(rig.t - self.t0))


def uart_rx_table():
  """States 0 idle, 1 data, 2 stop. sel0 = pin A, sel1 = counter hit (K = 7). The stop state raises the event
  flag when the stop bit reads 0."""
  def rule(state, sel2, hit, a):
    if state == 0:
      return (0, 0, 0, lct.CNT_CLEAR) if a else (1, 0, 0, lct.CNT_CLEAR)
    if state == 1:
      return (2, a, 1, lct.CNT_CLEAR) if hit else (1, a, 1, lct.CNT_INC)
    return (0, 0, 0, lct.CNT_CLEAR, 0 if a else 1)
  return lct.build(3, rule)


async def m2_run(rig, p, s, t, skew, byte=M1_BYTE, mode=pr.SYNC_NONE, shift=0):
  """The device sends one frame (period t, rising edges `skew` late) to a chip lane with period p and
  sample offset s. Returns (received words, lane flags)."""
  await rig.insel(1, 0, 0)
  await rig.insel(1, 1, 1)
  await pr.lane_setup(rig, 1, uart_rx_table(), [(0, 0)] * 4, p=p, s=s, sync=(mode, pr.EDGE_FALLING, 1),
                      sel1=lct.SEL_HIT, k=7, lsr_t=8, attach=True)
  await rig.engine_cfg(1, 1)
  prog = pr.Prog()
  prog.lane("state", 0)
  prog.lane("rx")
  prog.label("end").jmp("always", "end")
  await rig.load(1, prog.words())
  src = UartTxModel(rig, 3, t, skew, byte)
  await rig.start(1)
  await rig.cycle(3 * p)
  src.begin(rig, shift)
  await rig.cycle(12 * max(t, p) + 2 * p + shift)
  words = await rig.rx_drain(1)
  flags = (await rig.read(0x5100 + 0x28))[0]
  return words, flags


def m2_trial(p, t, skew, byte=M1_BYTE, shift=0):
  """trial(rig, s, y): true when the lane returns exactly the byte and no event flag."""
  async def trial(rig, s, y=None):
    words, flags = await m2_run(rig, p, s, t, skew, byte, shift=shift)
    return [w >> 24 for w in words] == [byte] and not flags & 1
  return trial


class Echo:
  """Device that answers with the byte its receiver decoded, at absolute rig time t_answer, if the frame was good."""

  def __init__(self, rig, rx, tx, t_answer):
    self.rx, self.tx, self.t_answer = rx, tx, t_answer
    rig.devices.append(self)

  def step(self, rig):
    if self.tx.t0 is None and rig.t >= self.t_answer and self.rx.frames and self.rx.frames[0][1]:
      self.tx.bits = frame_bits(self.rx.frames[0][0])
      self.tx.begin(rig)


async def answer_run(rig, t, s, model_kw, p, skew, byte=M1_BYTE, lead=LEAD, mode=pr.SYNC_NONE):
  """The chip sends `byte` with period t; the device receiver decodes it and answers with period p
  and rising edges `skew` late; the chip lane (period p, sample offset s) receives. Returns (words, flags)."""
  await rig.owner(0, 0, 0)
  await rig.engine_cfg(0, 1)
  await rig.load(0, tx_firmware(t, lead))
  await rig.insel(1, 0, 0)
  await rig.insel(1, 1, 1)
  await pr.lane_setup(rig, 1, uart_rx_table(), [(0, 0)] * 4, p=p, s=s, sync=(mode, pr.EDGE_FALLING, 1),
                      sel1=lct.SEL_HIT, k=7, lsr_t=8, attach=True)
  await rig.engine_cfg(1, 1)
  prog = pr.Prog()
  prog.lane("state", 0)
  prog.lane("rx")
  prog.label("end").jmp("always", "end")
  await rig.load(1, prog.words())
  rx = UartRxModel(rig, 0, **model_kw)
  tx = UartTxModel(rig, 3, p, skew, 0)
  await rig.tx_put(0, byte)
  await rig.start(1)
  echo = Echo(rig, rx, tx, rig.t + lead + 14 * (p + 80) + 2 * p)
  await rig.start(0)
  await rig.run_until(lambda: tx.t0 is not None or rig.t > echo.t_answer + 1, 100 * (lead + 20 * p))
  await rig.cycle(12 * p + 2 * p)
  words = await rig.rx_drain(1)
  flags = (await rig.read(0x5100 + 0x28))[0]
  return words, flags, rx.deltas


def answer_trial(model_kw, p, skew, byte=M1_BYTE):
  """trial(rig, t, s): chip period t, chip sample offset s; true when the chip reads the echoed byte."""
  async def trial(rig, t, s):
    words, flags, _ = await answer_run(rig, t, s, model_kw, p, skew, byte)
    return [w >> 24 for w in words] == [byte] and not flags & 1
  return trial
