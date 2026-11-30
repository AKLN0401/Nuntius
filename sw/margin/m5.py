"""M5: PRBS word-error counter and a loopback bit-error-rate stream.

Counter. Engine 0 regenerates PRBS words from its lane CRC unit and pushes each to engine 1; every `every`-th word
it adds 1, a single-bit error in the low bit (prbs.sender_firmware). Engine 1 regenerates the same sequence from its
own lane and counts the words that differ in T (prbs.checker_firmware). The engines are aligned by IRQ 0 so the
result does not depend on how long the host takes between the two start writes. The word has reads * r bits
(PRBS31: 32, PRBS15: 28) and one word takes reads * r * p clocks.

Stream. The host feeds a PRBS word stream through the lane 0 USB table at a bit period t32 / 32 clocks, lane 1
decodes it at P = 40, and the host counts word and bit errors against the stream it sent.
"""

import lct
import protocols as pr
from margin import method_c, prbs, prbs_ref as ref
from margin.dither import pad_delays, pattern_word, split_period

CASES = {31: (16, 1, 2), 15: (14, 1, 2)}  # n: bits per read, P, reads per word
T_ADDR = 0x4000 + 0x100 + 0x28  # engine 1 debug register T


def with_irq(builder, prefix):
  """Run an prbs firmware builder with `prefix(prog)` emitted first."""
  class Prefixed(pr.Prog):
    def __init__(self):
      super().__init__()
      prefix(self)

  saved = prbs.pr
  proxy = type("Proxy", (), {"Prog": Prefixed, "__getattr__": lambda self, k: getattr(saved, k)})()
  prbs.pr = proxy
  try:
    return builder()
  finally:
    prbs.pr = saved


def words_per_second(n, clock_hz=60e6):
  r, p, reads = CASES[n]
  return clock_hz / (reads * r * p), reads * r


def firmware(n, every, lead):
  r, p, reads = CASES[n]
  seed = 0xACE1
  send = with_irq(lambda: prbs.sender_firmware(n, "reciprocal", r, p, reads, every, seed),
                  lambda prog: prog.irq("set", 0))
  check = with_irq(lambda: prbs.checker_firmware(n, "reciprocal", r, p, reads, seed, lead),
                   lambda prog: prog.wait(1, "irq", 0))
  return send, check


async def setup(rig, n, every, lead):
  r, p, reads = CASES[n]
  poly = prbs.POLY_RECIPROCAL[n]
  for e in (0, 1):
    await pr.lane_setup(rig, e, prbs.table(), [pr.USB_J, pr.USB_K, pr.USB_SE0, pr.USB_SE0], p=p, lsr_t=32,
                        crc=(poly, n))
    await rig.engine_cfg(e, 1, shiftcfg=(1 << 13))
  send, check = firmware(n, every, lead)
  await rig.load(0, send)
  await rig.load(1, check)


async def count_run(rig, n, every, cycles, lead=24):
  """Start both engines, run `cycles` clocks after the sender starts; returns (errors read from T, ERR flags)."""
  await setup(rig, n, every, lead)
  await rig.start(1)
  await rig.start(0)
  await rig.cycle(cycles)
  return (await rig.read(T_ADDR))[0], await rig.err()


def checker_top(n, every, lead):
  """Instruction address of the checker's loop head (one pass per word)."""
  prog = pr.Prog()
  holder = {}
  orig = pr.Prog.label

  def label(self, name):
    if name == "top":
      holder["top"] = len(self.items)
    return orig(self, name)

  pr.Prog.label = label
  try:
    firmware(n, every, lead)
  finally:
    pr.Prog.label = orig
  return holder["top"]


class WordProbe:
  """ISS only: counts the checker's passes through its loop head (one per word) without touching the chip."""

  def __init__(self, rig, top):
    self.words, self.top, self.prev = 0, top, None
    step = rig.chip.step

    def counted():
      step()
      pc = rig.chip.engines[1].pc
      if pc == self.top and self.prev != self.top:
        self.words += 1
      self.prev = pc

    rig.chip.step = counted


# ---- Loopback stream -------------------------------------------------------------------------------

PREAMBLE = 0xAAAAAAAA  # first bit 0, so the receive lane meets an edge at the first symbol


def prbs_words(n, count):
  """MSB-first-by-time words of the O.150 sequence from the PRBS reference, packed LSB first as sent."""
  bits = ref.sequence(n, 32 * count)
  return [sum(bits[32 * i + j] << j for j in range(32)) for i in range(count)]


async def stream_run(rig, words, period, p_rx=40, p_tx=30):
  """Send PREAMBLE + words at the bit period `period` (clocks, multiple of 1/32); returns the received words
  after the preamble."""
  base, k = split_period(period)
  code = lct.usb_nrzi()
  pr.PadLoopback(rig)
  await rig.owner(7, 0, 0)
  await rig.owner(8, 0, 1)
  await rig.insel(1, 0, 5)
  await rig.insel(1, 1, 6)
  await pr.lane_setup(rig, 0, code.tx.table, code.outmap, p=p_tx, sel1=lct.SEL_HIT, k=6, lsr_t=32, attach=True)
  rx_sel1, rx_sel2 = code.rx.sels
  await pr.lane_setup(rig, 1, code.rx.table, code.outmap, p=p_rx, s=p_rx // 2,
                      sync=(pr.SYNC_HARD, pr.EDGE_EITHER, 1), sel1=rx_sel1, sel2=rx_sel2, k=code.rx.k, lsr_t=32,
                      attach=True)
  await rig.engine_cfg(0, 1)
  await rig.engine_cfg(1, 1)
  d1, d2 = pad_delays(base - 9)
  tx = pr.Prog()
  tx.set("x", pattern_word(k) & 0xFFFF)
  tx.in_("x", 16)
  tx.set("x", pattern_word(k) >> 16)
  tx.in_("x", 16)
  tx.irq("set", 0)
  tx.label("top").lane("tx", delay=d1)
  tx.mov("osr", "none", "isr")
  tx.out("x", 1)
  tx.mov("y", "none", "isr")
  tx.in_("y", 1)
  tx.jmp("!x", "short")
  tx.set("x", 0)
  tx.jmp("always", "join")
  tx.label("short").set("x", 0)
  tx.label("join").jmp("always", "top", delay=d2 + 1)
  rx = pr.Prog()
  rx.lane("state", code.rx.start)
  rx.wait(1, "irq", 0)
  rx.set("y", 22)
  rx.label("w").jmp("y--", "w")
  rx.lane("rx")
  rx.label("end").jmp("always", "end")
  await rig.load(0, tx.words())
  await rig.load(1, rx.words())
  sent = [PREAMBLE] + list(words)
  queue, got = list(sent), []
  for _ in range(rig.fifo_depth - 1):
    await rig.tx_put(0, queue.pop(0))
  await rig.start(1)
  await rig.start(0)
  guard = 0
  while len(got) < len(sent) and guard < 40 * len(sent):
    await rig.cycle(int(8 * period))
    got += await rig.rx_drain(1)
    while queue and (await rig.levels())["tx0"] < rig.fifo_depth:
      await rig.tx_put(0, queue.pop(0))
    guard += 1
  await rig.halt(0)
  await rig.halt(1)
  return got[1:], list(words)


def score(got, want):
  """(word errors, bit errors) with a missing word counted as an error of 32 bits."""
  werr = berr = 0
  for i, w in enumerate(want):
    g = got[i] if i < len(got) else None
    if g != w:
      werr += 1
      berr += 32 if g is None else bin(g ^ w).count("1")
  return werr, berr


def stream_trial(n, count, p_rx=40):
  words = prbs_words(n, count)

  async def trial(rig, t32, y=None):
    got, want = await stream_run(rig, words, t32 / 32, p_rx)
    return score(got, want)[0] == 0
  return trial
