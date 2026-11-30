"""MIL-STD-1553B on the Nuntius chip: bus controller transmit, remote terminal receive and respond, a bus model
and decoder written from the standard, the line-code tables, and the scenarios shared by the ISS tests
(test_protocols_1553.py) and the RTL cocotb tests (test/test_protocols_1553.py).

Standard: MIL-STD-1553B, 21 September 1978 (the basic issue; ibiblio.org/apollo/Shuttle/MIL-STD-1553B.pdf). Every
value in the "Standard model" section is read from that text; paragraph numbers are those of that issue:
  4.3.3.2  Manchester II bi-phase level; a logic 1 is a positive pulse followed by a negative pulse, a logic 0
           the reverse; a transition through zero at the midpoint of each bit time
  4.3.3.3  1.0 Mbit/s, +-0.1 %
  4.3.3.4  20 bit times per word: sync, 16 bits, parity
  4.3.3.5.1.1, 4.3.3.5.2.1  command and status sync: positive 1.5 bit times then negative 1.5; data sync: negative
           1.5 then positive 1.5
  4.3.3.5.1.2-.5  command word fields: RT address (5), T/R (1; 1 = transmit), subaddress/mode (5), word count (5;
           00000 means 32); address 31 is the broadcast address
  4.3.3.5.1.6  odd parity over the 16 bits; most significant bit first (4.3.2)
  4.3.3.5.3  status word: address, message error (bit time 9), instrumentation, service request, reserved,
           broadcast command received (bit time 15), busy, subsystem flag, dynamic bus control, terminal flag
  4.3.3.6.1/.2  receive and transmit message formats: words contiguous, with no interword gap
  4.3.3.6.7.1  broadcast: the RT sets the broadcast bit and does not transmit a status word
  4.3.3.7  intermessage gap at least 4.0 us, mid-bit zero crossing of the last bit to mid zero crossing of the next
           command sync
  4.3.3.8  response within 4.0 to 12.0 us, mid-bit zero crossing of the last bit of the last word to the mid zero
           crossing of the status word sync
  4.3.3.9  no-response time-out at least 14.0 us
  4.4.1.1  word validation: valid sync, valid Manchester, 16 bits plus parity, odd parity
  4.4.1.2  improperly timed data syncs are a message error
  4.4.3.6  invalid data or a word count error: set the message error bit and suppress the status word
  4.5.2.1.1.2  transmitter zero crossings within 25 ns of ideal; 4.5.2.2.2.1 receiver tolerates +-150 ns

Pins. Transmit (engine 1, lane 1): pad 7 (uio[0]) is TX+ and pad 8 (uio[1]) is TX-: (1,0) drives the bus positive,
(0,1) negative, (0,0) idle. Receive (engine 0, lane 0): ui[3] is RXP, high while the bus differential exceeds
the positive receiver threshold, and ui[4] is RXN, high while it is below the negative threshold; both low is idle.
These are single-ended logic levels: the bus needs an external transformer-coupled transceiver (4.5.1, 4.5.2),
for example a Holt HI-1573 or an Aeroflex/Cobham 1553 transceiver with TX inhibit, whose comparator outputs give
RXP and RXN. None of that is built; the model drives the pads directly.
"""

import asm
import lct
from protocols import EDGE_EITHER, SYNC_HARD, lane_setup
from rig import FIFO_BASE

RX1_NOT_EMPTY = 0x40  # STATUS bit 6
CLK_PER_BIT = 60  # 1.0 Mbit/s at the 60 MHz chip clock (4.3.3.3)
HALF = CLK_PER_BIT // 2
SYNC_HALVES = 6
WORD_HALVES = 40  # 20 bit times (4.3.3.4)
WORD_CLOCKS = WORD_HALVES * HALF
BROADCAST = 31

# Status word flags: bit time within the 20-bit word (4.3.3.5.3). The static flags of the terminal firmware.
STATUS_BIT_TIMES = dict(message_error=9, instrumentation=10, service_request=11, broadcast=15, busy=16,
                        subsystem=17, dbc=18, terminal=19)

# Chip pin allocation
TXP_PAD, TXN_PAD = 7, 8
RXP_PAD, RXN_PAD = 0, 1  # engine 0 inputs 0 and 1
RXP_UI_BIT, RXN_UI_BIT = 3, 4

# Standard limits in clocks at 60 MHz
RESPONSE_MIN = 4 * 60  # 4.3.3.8
RESPONSE_MAX = 12 * 60
GAP_MIN = 4 * 60  # 4.3.3.7
NO_RESPONSE_TIMEOUT = 14 * 60  # 4.3.3.9
NO_RESPONSE_WAIT = 678  # T of the bus controller's status wait: ticks from the end of the command word

# ---- Standard model: encoder, bus waveform, and decoder (written from the standard) ---------------------------


def odd_parity_bit(v):
  """4.3.3.5.1.6: the parity bit that makes the number of ones in the 17 bits odd."""
  return 1 - (bin(v & 0xFFFF).count("1") & 1)


def word_halves(value, kind, bad_parity=False, bad_sync=None, manchester_fault=None):
  """Half-bit levels (+1 or -1) of one word: sync, 16 bits MSB first, parity (4.3.3.2, 4.3.3.5).
  kind 'C' is a command or status sync, 'D' a data sync. bad_parity flips the parity bit; bad_sync is None or
  a list of six levels that replace the sync; manchester_fault is the index (0-16) of a bit whose second half
  repeats its first half."""
  if bad_sync is not None:
    halves = list(bad_sync)
  elif kind == "C":
    halves = [1, 1, 1, -1, -1, -1]
  else:
    halves = [-1, -1, -1, 1, 1, 1]
  bits = [(value >> (15 - i)) & 1 for i in range(16)]
  p = odd_parity_bit(value)
  bits.append(p ^ 1 if bad_parity else p)
  for i, b in enumerate(bits):
    first = 1 if b else -1
    second = first if manchester_fault == i else -first
    halves += [first, second]
  return halves


class Wave:
  """The bus differential as a function of time: words laid out half bit by half bit. Each word is a dict with
  halves (a list of +-1), start (clock, may be fractional) and the bit time scale (1 + ppm * 1e-6). Between
  half bits of opposite sign the receiver outputs RXP and RXN are both low for `dead` clocks (comparator dead
  band at the zero crossing)."""

  def __init__(self, dead=2.0):
    self.parts = []  # (start, halves, half_clocks)
    self.dead = dead

  def add(self, start, halves, ppm=0.0):
    self.parts.append((start, list(halves), HALF * (1 + ppm * 1e-6)))

  def level(self, t):
    for start, halves, h in self.parts:
      if start <= t < start + len(halves) * h:
        k = int((t - start) // h)
        local = t - start - k * h
        v = halves[k]
        if k > 0 and halves[k - 1] != v and local < self.dead / 2:
          return 0
        if k + 1 < len(halves) and halves[k + 1] != v and h - local <= self.dead / 2:
          return 0
        return v
    return 0


def crossings(levels):
  """Zero crossings of a per-clock list of +1, -1, 0 as (time, sign after). A change of sign through zeros is
  at the middle of the zeros; idle to nonzero is at the first nonzero clock."""
  out, last, zero_from = [], 0, None
  for t, v in enumerate(levels):
    if v == 0:
      if zero_from is None:
        zero_from = t
      continue
    if last != 0 and v != last:
      out.append(((zero_from + t) / 2 if zero_from is not None else t, v))
    elif last == 0:
      out.append((t, v))
    zero_from = None
    last = v
  return out


def decode_word(levels, ts, tol=2):
  """Decode the word whose sync starts at clock ts from per-clock levels, as 4.4.1.1 validates a word: a valid
  sync, valid Manchester, 16 bits plus parity, odd parity. The sampling grid is the ideal 30 clock half bit; every
  zero crossing inside the word must sit on that grid within tol clocks (4.5.2.1.1.2 allows 25 ns = 1.5 clocks).
  Returns a dict with the word value, kind, validity, the list of faults, and the sync mid crossing time."""
  faults = []
  if ts + WORD_CLOCKS > len(levels):
    return {"kind": None, "value": None, "valid": False, "faults": ["truncated"], "ts": ts, "mid": None}
  samples = [levels[ts + HALF * k + HALF // 2] for k in range(WORD_HALVES)]
  if 0 in samples:
    faults.append("idle inside word")
  sync = samples[:6]
  if sync == [1, 1, 1, -1, -1, -1]:
    kind = "C"
  elif sync == [-1, -1, -1, 1, 1, 1]:
    kind = "D"
  else:
    kind = None
    faults.append("sync")
  bits = []
  for i in range(17):
    a, b = samples[6 + 2 * i], samples[7 + 2 * i]
    if a == 0 or b == 0 or a == b:
      faults.append("manchester")
      bits.append(None)
    else:
      bits.append(1 if a > 0 else 0)
  value = None
  if None not in bits:
    value = int("".join(str(x) for x in bits[:16]), 2)
    if (sum(bits) & 1) != 1:
      faults.append("parity")
  window = [c for c in crossings(levels[ts:ts + WORD_CLOCKS]) if c[0] > 0]
  mid = None
  for t, _ in window:
    off = (t % HALF)
    off = min(off, HALF - off)
    if off > tol:
      faults.append("crossing off grid")
      break
  near = [t for t, _ in window if abs(t - 3 * HALF) <= tol]
  if near:
    mid = ts + near[0]
  elif kind is not None:
    faults.append("no mid-sync crossing")
  return {"kind": kind, "value": value, "valid": not faults, "faults": faults, "ts": ts, "mid": mid}


def decode_stream(levels, tol=2):
  """All words in a per-clock level list. A word starts at the first nonzero clock after idle, or exactly where
  the previous word ended when the line is not idle then (contiguous words, 4.3.3.6.1)."""
  words, t, n = [], 0, len(levels)
  while t < n:
    if levels[t] == 0:
      t += 1
      continue
    w = decode_word(levels, t, tol)
    words.append(w)
    t += WORD_CLOCKS
    if w["faults"] == ["truncated"]:
      break
  return words


def mid_parity_crossing(word):
  """Clock of the mid-bit zero crossing of the parity bit (the 4.3.3.8 and 4.3.3.7 reference for a word's end)."""
  return word["ts"] + WORD_CLOCKS - HALF


def response_time(last_word_of_command, status_word):
  """4.3.3.8: mid-bit crossing of the last bit of the last word to the mid crossing of the status sync."""
  return status_word["mid"] - mid_parity_crossing(last_word_of_command)


def command_word(rt, tr, sub, count):
  """4.3.3.5.1: address (5), T/R (1), subaddress/mode (5), word count (5; 32 words is 00000)."""
  return (rt << 11) | (tr << 10) | (sub << 5) | (count & 31)


def status_word(rt, message_error=0, broadcast=0, instrumentation=0, service_request=0, busy=0, subsystem=0, dbc=0,
                terminal=0):
  """4.3.3.5.3: address, message error (bit time 9), instrumentation (10), service request (11), three reserved,
  broadcast command received (15), busy (16), subsystem flag (17), dynamic bus control acceptance (18), terminal
  flag (19). Bit time 4 is the first bit after the sync, so bit time n of the 20 sits at word bit 19 - n."""
  flags = (message_error << 10) | (instrumentation << 9) | (service_request << 8) | (broadcast << 4) | (busy << 3) \
      | (subsystem << 2) | (dbc << 1) | terminal
  return (rt << 11) | flags


# ---- Transmit: line-code table, firmware ---------------------------------------------------------------------
# The lane sends half-bit levels from the LSR (1 = positive, 0 = negative) at one symbol per half bit; the engine
# builds the levels, so sync, Manchester coding, and parity are firmware. LSR threshold 20: one FIFO-less chunk is
# 20 half bits, two chunks make a word.

TX_OUTMAP = [(0, 0), (0, 1), (1, 0), (0, 0)]  # symbol 0 idle, 1 negative, 2 positive: (TX+, TX-)
TX_P = HALF
TX_CHUNK = 20


def tx_table():
  """State 0 idle, state 1 running. sel2 = LSR empty. When the LSR runs empty the line goes idle (symbol 0) at
  that very symbol boundary and the event flag marks the end of the transmission."""
  def rule(s, empty, _sel1, b):
    if empty:
      return (0, 0, 0, lct.CNT_HOLD, 1) if s == 1 else (0, 0, 0)
    return 1, 1 + b, 1
  return lct.build(2, rule)


# Engine 1 shift configuration: OSR thresholds at 16 (JMP !osre loops over 16 bits), both shift registers shift
# left (most significant bit first), no autopush or autopull.
TX_SHIFTCFG = 16 | (1 << 5) | (1 << 13)

PAIR = """\
  OUT x, 1
  IN x, 1
  MOV x, ~x
  IN x, 1
"""

# Word format in a TX FIFO word: bit 31 last word of the message, bit 30 command/status sync (else data sync),
# bits 29:14 the 16 data bits. The firmware appends parity and Manchester codes the word.
TX_HEAD = """\
; 1553 word encoder, engine 1. Lane 1: tx table (idle/run), P = 30 clocks (a half bit), LSR threshold 20, MSB
; first, no FIFO attach, sel2 = LSR empty. Pads: TX+ logical pin 0, TX- logical pin 1 (outmap: idle 00, negative 01,
; positive 10). DIV 1. SHIFTCFG: OSR threshold 16, OSR and ISR shift left. Lane CRC width 32 is used as a 32-bit
; register (it holds the data word while the OSR is consumed). T holds the last-word flag.
; Each FIFO word is one 1553 word: bit 31 last, bit 30 command/status sync, bits 29:14 data. The engine builds
; two 20-half-bit chunks per word (sync + 7 bits; 9 bits + parity), each loaded into the LSR as the previous one
; empties, so words are contiguous. Parity is the ones count of the data (loop over the OSR), odd parity bit =
; not the low bit of the count.
"""

TX_ENC_START = """\
enc:
  OUT x, 1
  MOV t, x
  OUT y, 1
  MOV crc, osr
  JMP !y, dsync
  SET x, 0x38
  JMP always, syncgo
dsync:
  SET x, 0x07
syncgo:
  IN x, 6
"""

TX_CHUNK_A_TAIL = """\
  IN null, 12
  WAIT 1, lane, lsr_empty
  MOV lsr, isr
  MOV osr, crc
  SET y, 0
count:
  OUT x, 1
  JMP !x, skip
  ADD y, 1
skip:
  JMP !osre, count
  MOV osr, crc
  OUT null, 7
"""

TX_CHUNK_B_TAIL = """\
  MOV x, ~y
  IN x, 1
  IN y, 1
  IN null, 12
  WAIT 1, lane, lsr_empty
  MOV lsr, isr
"""


ENCODER = TX_ENC_START + PAIR * 7 + TX_CHUNK_A_TAIL + PAIR * 9 + TX_CHUNK_B_TAIL


def bc_asm(gap=180):
  """Bus controller transmit: engine 1 sends whatever words the host queues, one message per last-flag, with a
  mandatory gap before the next message (4.3.3.7: at least 4.0 us mid crossing to mid crossing; gap = 180 gives 360
  clocks, 6.0 us). When bit 13 of the last word is set the message expects a status word: the engine waits for
  RXP to go high (the status sync) for up to NO_RESPONSE_WAIT ticks, pushes 1 to the host RX FIFO if it did, and
  waits out the status word; otherwise it pushes 0 and sends the next message at once, 14 us after the last
  parity bit (4.3.3.9)."""
  loops = gap - 4
  text = (
    "  SET pindirs, 3\n  SET pins, 0\n  LANE state, 0\n  LANE clrevent\n  LANE tx\n"
    + TX_HEAD + "word:\n  PULL\n" + ENCODER
    + "  OUT y, 1\n  MOV x, t\n  JMP !x, word\n  WAIT 1, lane, event\n  LANE clrevent\n  JMP !y, gap0\n"
    + "  SET t, %d\n  WAIT 1, pin, 0, tmo\n  JMP to, silent\n" % NO_RESPONSE_WAIT
    + "  SET x, 0\n  MOV isr, x\n  SET x, 1\n  IN x, 1\n  PUSH noblock\n"
    + "  SET x, %d\nstat:\n  JMP x--, stat delay=9\n" % (WORD_CLOCKS // 10 - 1)
    + "gap0:\n  SET x, %d\ngap:\n  JMP x--, gap\n  JMP always, word\n" % loops
    + "silent:\n  SET x, 0\n  MOV isr, x\n  PUSH noblock\n  JMP always, word\n")
  return text


def bc_prog(gap=180):
  return asm.assemble(bc_asm(gap))


def fifo_word(value, kind, last, expect=False):
  """expect (bit 13, honoured on the last word of a message): the bus controller waits for a status word."""
  return (int(last) << 31) | ((1 if kind == "C" else 0) << 30) | ((value & 0xFFFF) << 14) | (int(expect) << 13)


async def tx_setup(rig):
  await rig.owner(TXP_PAD, 1, 0)
  await rig.owner(TXN_PAD, 1, 1)
  await rig.insel(1, 0, RXP_PAD)
  await rig.insel(1, 1, RXN_PAD)
  await lane_setup(rig, 1, tx_table(), TX_OUTMAP, p=TX_P, lsr_t=TX_CHUNK, lsb_first=False, attach=False,
                   sel2=lct.SEL_LSR_EMPTY, crc=(1, 32))
  await rig.engine_cfg(1, 1, TX_SHIFTCFG)


def levels_from_trace(trace, plus_bit=0, minus_bit=1):
  """Per clock +1, -1, or 0 from the TX+ and TX- pads (uio bits), asserting that both are driven together."""
  out, driven = [], False
  for _, uio, oe in trace:
    both = (oe >> plus_bit) & (oe >> minus_bit) & 1
    if both:
      driven = True
    assert driven == bool(both) or not driven, "TX pads released after being driven"
    out.append(((uio >> plus_bit) & 1) - ((uio >> minus_bit) & 1) if driven else 0)
  return out


async def scn_m1553_bc(rig, messages, gap=180):
  """The bus controller sends each message (a list of (value, kind) words) back to back, the host queueing one
  FIFO word per 1553 word. Checks the pads with the standard-model decoder: every word valid, words of a message
  contiguous, the gap between messages at least 4.0 us (4.3.3.7)."""
  await rig.fresh()
  await tx_setup(rig)
  await rig.load(1, bc_prog(gap))
  words = []
  for msg in messages:
    for i, (v, kind) in enumerate(msg):
      words.append(fifo_word(v, kind, i == len(msg) - 1))
  preload = rig.fifo_depth - 1
  for w in words[:preload]:
    await rig.tx_put(1, w)
  await rig.start(1)
  t_start = rig.t
  # The engine takes one FIFO word per 1553 word time. The host writes one word per word time from the start,
  # so the FIFO holds between one and the depth minus one words whatever the SPI speed is.
  for j, w in enumerate(words[preload:]):
    if t_start + WORD_CLOCKS * j > rig.t:
      await rig.cycle(t_start + WORD_CLOCKS * j - rig.t)
    await rig.tx_put(1, w)
  total = sum(len(m) for m in messages)
  await rig.cycle((total + 1) * WORD_CLOCKS + len(messages) * (gap + 300) + 600)
  levels = levels_from_trace(rig.trace)
  decoded = decode_stream(levels)
  assert len(decoded) == total, decoded
  gaps = []
  n = 0
  for msg in messages:
    for i in range(len(msg)):
      w = decoded[n]
      assert w["valid"], w
      assert (w["value"], w["kind"]) == msg[i], (w, msg[i])
      if i > 0:
        assert w["ts"] == decoded[n - 1]["ts"] + WORD_CLOCKS, "words not contiguous"
      elif n > 0:
        g = w["mid"] - mid_parity_crossing(decoded[n - 1])
        assert g >= GAP_MIN, "intermessage gap %d clocks" % g
        gaps.append(g)
      n += 1
  assert await rig.err() == 0
  return {"words": [(w["kind"], w["value"]) for w in decoded], "gaps": gaps}


class RtModel:
  """A remote terminal on the bus controller's receiver: when the bus controller's transmission ends, the next entry
  of `replies` decides what follows. None: no status expected (nothing is sent); False: the terminal is silent;
  True: it sends a status word whose sync mid crossing is `response` clocks after the parity mid crossing of the
  command's last word (4.3.3.8)."""

  def __init__(self, rig, replies, rt=None, response=480):
    self.replies, self.rt, self.response = list(replies), RT_ADDR if rt is None else rt, response
    self.wave, self.prev, self.status_ts = Wave(), 0, []
    rig.drive_ui(RXP_UI_BIT, 0)
    rig.drive_ui(RXN_UI_BIT, 0)
    rig.devices.append(self)

  def step(self, rig):
    level = (rig.uio_out & 1) - ((rig.uio_out >> 1) & 1) if rig.uio_oe & 3 == 3 else 0
    if self.prev != 0 and level == 0:
      reply = self.replies.pop(0)
      if reply:
        ts = rig.t - 1 - HALF + self.response - 3 * HALF
        self.wave.add(ts, word_halves(status_word(self.rt), "C"))
        self.status_ts.append(ts)
      else:
        self.status_ts.append(None)
    self.prev = level
    v = self.wave.level(rig.t)
    rig.drive_ui(RXP_UI_BIT, int(v > 0))
    rig.drive_ui(RXN_UI_BIT, int(v < 0))


async def scn_m1553_bc_status(rig, messages, replies, response=480, gap=180):
  """The bus controller sends the messages (lists of (value, kind)) against an RtModel. replies, one per message:
  None (broadcast: no status expected), True (the terminal answers response clocks after the command), False (the
  terminal is silent). Checks that the controller reports each expected status (host record 1) or its absence
  (record 0), waits at least 14 us (4.3.3.9) after a command that got no status before it transmits again, and
  keeps the 4.0 us gap (4.3.3.7) after a status word."""
  await rig.fresh()
  await tx_setup(rig)
  await rig.load(1, bc_prog(gap))
  model = RtModel(rig, replies, response=response)
  words = []
  for msg, reply in zip(messages, replies):
    for i, (v, kind) in enumerate(msg):
      words.append(fifo_word(v, kind, i == len(msg) - 1, reply is not None))
  preload = rig.fifo_depth - 1
  for w in words[:preload]:
    await rig.tx_put(1, w)
  await rig.start(1)
  records = []
  for w in words[preload:]:
    records += await rig.rx_drain(1)
    await rig.tx_put_when_space(1, w)
  await rig.cycle(len(words) * WORD_CLOCKS + len(messages) * (NO_RESPONSE_TIMEOUT + WORD_CLOCKS) + 600)
  records += await rig.rx_drain(1)
  decoded = decode_stream(levels_from_trace(rig.trace))
  assert len(decoded) == len(words), decoded
  n, gaps = 0, []
  for k, msg in enumerate(messages):
    for i in range(len(msg)):
      w = decoded[n]
      assert w["valid"], w
      assert (w["value"], w["kind"]) == msg[i], (w, msg[i])
      if i > 0:
        assert w["ts"] == decoded[n - 1]["ts"] + WORD_CLOCKS, "words not contiguous"
      elif k > 0:
        if replies[k - 1] is None:
          g = w["mid"] - mid_parity_crossing(decoded[n - 1])
          assert g >= GAP_MIN, "intermessage gap %d clocks" % g
        elif replies[k - 1]:
          g = w["mid"] - (model.status_ts[k - 1] + WORD_CLOCKS - HALF)
          assert g >= GAP_MIN, "gap after the status word %d clocks" % g
        else:
          g = w["mid"] - mid_parity_crossing(decoded[n - 1])
          assert NO_RESPONSE_TIMEOUT <= g <= NO_RESPONSE_TIMEOUT + 60, "no-response wait %d clocks" % g
        gaps.append(g)
      n += 1
  assert records == [int(r) for r in replies if r is not None], records
  assert await rig.err() == 0
  return {"words": [(w["kind"], w["value"]) for w in decoded], "records": records, "gaps": gaps}


# ---- Receive: line-code table and the remote terminal firmware ----------------------------------------------
# Engine 0 / lane 0 receive. The engine finds each word's sync by sampling, then starts the lane, which decodes
# the 17 Manchester bits (P = 30 clocks per half bit, strobe 15 clocks after an edge, hard resynchronization on
# RXP edges), checks every bit has a mid-bit transition, and counts 17 bits with the counter (K = 16). The lane
# CRC unit (width 1, polynomial 1) is the parity: after 16 data bits and the parity bit it holds 1 for odd parity.
# Engine 0 turns each word into one token for engine 1, which does the message logic.

RX_F, RX_SP, RX_SN, RX_OK, RX_ERR = 0, 1, 2, 3, 4
RX_K = 16
RX_STROBE = 15


def rx_table():
  """sel0 = RXP, sel1 = RXN, sel2 = counter hit. State F waits for the first half of a bit (RXP high, RXN low is
  positive; the reverse is negative); SP and SN hold the first half and require the opposite level in the second
  half. A bit with no mid-bit transition, or an idle line, goes to ERR with the event flag. The 17th bit goes
  to OK with the event flag."""
  def rule(s, hit, b, a):
    if s in (RX_OK, RX_ERR):
      return s, 0, 0
    err = (RX_ERR, 0, 0, lct.CNT_HOLD, 1)
    if s == RX_F:
      if a and not b:
        return RX_SP, 0, 0
      if b and not a:
        return RX_SN, 0, 0
      return err
    want_a = 0 if s == RX_SP else 1
    if a == want_a and b == 1 - want_a:
      return (RX_OK if hit else RX_F), (1 if s == RX_SP else 0), 1, lct.CNT_INC, int(hit)
    return err
  return lct.build(5, rule)


RX_SHIFTCFG = (1 << 5) | (1 << 13)

TOKEN_VALID_CMD = 7  # A field: kind C (0), lstate OK (3), parity 1
TOKEN_VALID_DATA = 23  # kind D (1)

# Sample slots: sync half bits are sampled 15 clocks after their start, 30 clocks apart. The delay values below
# set where the first sample falls relative to the sync start (act: after the first activity is seen; word:
# after the lane event of the previous word) and when the lane starts.
ACT_PAD = 2
WORD_PAD = 3
LANE_PAD = 13

RX_ASM = """\
; 1553 receiver, engine 0. Lane 0: rx table (F, SP, SN, OK, ERR), P = 30, strobe at 15, hard resync on either RXP
; edge, sel1 = RXN, sel2 = counter hit, K = 16, LSR MSB first, CRC width 1 polynomial 1 (parity). Inputs: logical
; 0 = RXP, logical 1 = RXN. SHIFTCFG: OSR and ISR shift left. IRQ 1 is set by engine 1 while it transmits (the bus
; carries its own words back to the receiver, which must ignore them); IRQ 2 is set when engine 1 needs
; host data words, which this engine forwards from its TX FIFO to engine 1's.
; T holds the kind of the word being received (0 command/status sync, 1 data sync).
; Token to engine 1: bit 31 end of message, bits 22:17 A = kind (2) | lane state (3) | parity (1), 16:1 data, 0 parity.
  LANE disable
  LANE crcon
idle:
  JMP pin, act pin=0
  JMP pin, act pin=1
  JMP always, idle
act:
  SET t, 0
  WAIT 0, irq, 1, tmo
  JMP to, busy
  SET y, 0
  MOV isr, y
  LANE state, 0
  LANE clrevent
  LANE clrcnt
  LANE clrcrc delay=%(act_pad)d
sync:
  IN pins, 2 delay=27
  MOV y, isr
  JMP !y, noword
  IN pins, 2 delay=29
  IN pins, 2 delay=29
  IN pins, 2 delay=29
  IN pins, 2 delay=29
  IN pins, 2 delay=%(lane_pad)d
  LANE rx
  MOV y, isr
  ADD y, -0x56A
  JMP !y, kc
  ADD y, -0x52B
  JMP !y, kd
  LANE disable
  SET y, 0
  MOV isr, y
  IN null, 9
  SET x, 3
  IN x, 2
  IN null, 21
  PUSH other
  JMP always, errend
kc:
  SET t, 0
  JMP always, wordend
kd:
  SET t, 1
wordend:
  WAIT 1, lane, event
  LANE disable
  SET x, 0
  MOV isr, x
  IN null, 9
  MOV x, t
  IN x, 2
  MOV x, lstate
  IN x, 3
  MOV x, crc
  IN x, 1
  MOV x, lsr
  IN x, 17
  PUSH other
  MOV x, lstate
  ADD x, -3
  JMP !x, goon
  JMP always, errend
goon:
  SET y, 0
  MOV isr, y
  LANE state, 0
  LANE clrevent
  LANE clrcnt
  LANE clrcrc delay=%(word_pad)d
  JMP always, sync
noword:
  LANE disable
  SET y, 0
  MOV isr, y
  SET x, 1
  IN x, 1
  IN null, 31
  PUSH other
  JMP always, idle
errend:
  SET y, 0
  MOV isr, y
  SET x, 1
  IN x, 1
  IN null, 31
  PUSH other
quiet:
  SET x, 8
q1:
  JMP pin, quiet pin=0
  JMP pin, quiet pin=1
  JMP x--, q1 delay=28
  JMP always, idle
busy:
  SET t, 0
  WAIT 1, irq, 2, tmo
  JMP to, bdone
fwd:
  PULL
  MOV isr, osr
  OUT x, 1
  PUSH other
  JMP !x, fwd
bdone:
  WAIT 0, irq, 1
  JMP always, idle
"""


def rx_asm():
  return RX_ASM % {"act_pad": ACT_PAD, "lane_pad": LANE_PAD, "word_pad": WORD_PAD}


def rx_prog():
  return asm.assemble(rx_asm())


RT_ADDR = 7
RESP_PAD = 223  # JMP x-- loop passes between the end-of-message token and the start of the status word


def rt_summary(resp):
  """Message summary pushed to the host: end flag, response flag, mode, words still expected."""
  return ("  SET x, 1\n  IN x, 1\n  IN null, 14\n" + ("  SET x, 1\n  IN x, 1\n" if resp else "  IN null, 1\n")
          + "  MOV x, crc\n  IN x, 8\n  MOV x, t\n  IN x, 8\n  PUSH noblock\n")


def rt_status_build(word32):
  return ("  SET x, %d\n  IN x, 16\n  SET x, %d\n  IN x, 16\n  MOV osr, isr\n" % (word32 >> 16, word32 & 0xFFFF))


def rt_asm(rt=RT_ADDR, resp_pad=None, flags=None):
  """flags: status word flag bits (keywords of status_word) fixed in the firmware image."""
  resp_pad = RESP_PAD if resp_pad is None else resp_pad
  status = status_word(rt, **(flags or {}))
  ack = (1 << 31) | (1 << 30) | (status << 14)
  tx = (1 << 30) | (status << 14)
  head = """\
; 1553 remote terminal, engine 1: message logic and transmit. Tokens from engine 0 arrive in this engine's TX FIFO:
; bit 31 end of message, bits 22:17 A = kind (2) | lane state (3) | parity (1), bits 16:1 data, bit 0 parity bit.
; Valid command token A = 7, valid data token A = 23. T = data words still expected; CRC register = mode
; (0 receive, 1 broadcast receive, 2 transmit, 3 ignored, 4 error, 5 word count error). Every token is also pushed
; to the host's RX FIFO, then a summary word at the end of the message. Lane 1 as in the bus controller.
  SET pindirs, 3
  SET pins, 0
  LANE state, 0
  LANE clrevent
  LANE tx
top:
  PULL
  MOV isr, osr
  PUSH noblock
  OUT x, 1
  JMP !x, cw
  JMP always, top
cw:
  OUT null, 8
  OUT y, 6
  ADD y, -7
  JMP !y, cok
  JMP always, ignore
cok:
  OUT y, 5
  ADD y, -%(rt)d
  JMP !y, mine
  ADD y, %(rt31)d
  JMP !y, bc
  JMP always, ignore
mine:
  OUT x, 1
  JMP !x, mrx
  SET x, 2
  MOV crc, x
  SET t, 0
  JMP always, tokens
mrx:
  OUT null, 5
  OUT x, 5
  JMP !x, c32
  JMP always, setn
c32:
  SET x, 32
setn:
  MOV t, x
  SET x, 0
  MOV crc, x
  JMP always, tokens
bc:
  OUT x, 1
  JMP !x, brx
  JMP always, ignore
brx:
  OUT null, 5
  OUT x, 5
  JMP !x, c32b
  JMP always, setnb
c32b:
  SET x, 32
setnb:
  MOV t, x
  SET x, 1
  MOV crc, x
  JMP always, tokens
ignore:
  SET x, 3
  MOV crc, x
  SET t, 0
tokens:
  PULL
  MOV isr, osr
  PUSH noblock
  OUT x, 1
  JMP !x, tw
  JMP always, endmsg
tw:
  OUT null, 8
  OUT y, 6
  ADD y, -23
  JMP !y, tgood
  MOV x, crc
  ADD x, -3
  JMP !x, tokens
  ADD x, -1
  JMP !x, tokens
  SET x, 4
  MOV crc, x
  JMP always, tokens
tgood:
  MOV x, crc
  JMP !x, dec
  ADD x, -1
  JMP !x, dec
  ADD x, -1
  JMP !x, extra
  JMP always, tokens
dec:
  MOV x, t
  JMP !x, extra
  ADD x, -1
  MOV t, x
  JMP always, tokens
extra:
  SET x, 4
  MOV crc, x
  JMP always, tokens
endmsg:
  MOV x, crc
  JMP !x, e_rx
  ADD x, -1
  JMP !x, e_bc
  ADD x, -1
  JMP !x, resp_tx
  JMP always, e_none
e_rx:
  MOV x, t
  JMP !x, resp_ack
  JMP always, e_count
e_bc:
  MOV x, t
  JMP !x, e_none
e_count:
  SET x, 5
  MOV crc, x
e_none:
"""
  tail = """\
  JMP always, top
resp_ack:
%(sum1)s  IRQ set, 1
%(build_ack)s  JMP always, pad
resp_tx:
%(sum1)s  IRQ set, 2
  IRQ set, 1
%(build_tx)s
pad:
  SET x, %(pad)d
padl:
  JMP x--, padl
  JMP always, enc
"""
  text = head % {"rt": rt, "rt31": rt - 31} + rt_summary(False) + tail % {
    "sum1": rt_summary(True), "build_ack": rt_status_build(ack), "build_tx": rt_status_build(tx), "pad": resp_pad}
  return text + "word:\n  PULL\n" + ENCODER + """\
  MOV x, t
  JMP !x, word
  WAIT 1, lane, event
  LANE clrevent
  IRQ clear, 1
  IRQ clear, 2
  JMP always, top
"""


def rt_prog(rt=RT_ADDR, resp_pad=None, flags=None):
  return asm.assemble(rt_asm(rt, resp_pad, flags))


# ---- Bus controller model and remote terminal scenarios -----------------------------------------------------

def W(value, kind="D", **faults):
  """A word for the bus model; faults: bad_parity=True, bad_sync=[six levels], manchester_fault=bit index."""
  return dict(value=value, kind=kind, **faults)


def build_wave(messages, lead=300, ppm=0.0, dead=2.0):
  """Lay out messages on the bus. messages: list of dicts with words (from W) and gap (idle clocks after the last
  word, default 4800). Words of a message are contiguous. Returns the Wave and, per word, its start clock
  relative to the start of the wave."""
  wave, info, t = Wave(dead), [], float(lead)
  for msg in messages:
    for w in msg["words"]:
      halves = word_halves(w["value"], w["kind"], w.get("bad_parity", False), w.get("bad_sync"),
                           w.get("manchester_fault"))
      wave.add(t, halves, ppm)
      info.append(t)
      t += WORD_HALVES * HALF * (1 + ppm * 1e-6)
    t += msg.get("gap", 4800)
  return wave, info, t


class BusController:
  """Drives RXP and RXN from a Wave; begin() starts the wave. The terminal's own transmission is added to the
  bus level, as on a real bus where the receiver hears the terminal's transmitter."""

  def __init__(self, rig, wave):
    self.wave, self.t0 = wave, None
    rig.drive_ui(RXP_UI_BIT, 0)
    rig.drive_ui(RXN_UI_BIT, 0)
    rig.devices.append(self)

  def begin(self, rig):
    self.t0 = rig.t

  def step(self, rig):
    if self.t0 is not None:
      v = self.wave.level(rig.t - self.t0)
      if rig.uio_oe & 3 == 3:
        v += (rig.uio_out & 1) - ((rig.uio_out >> 1) & 1)
      rig.drive_ui(RXP_UI_BIT, int(v > 0))
      rig.drive_ui(RXN_UI_BIT, int(v < 0))


async def rt_setup(rig, rt=RT_ADDR, resp_pad=None, flags=None):
  await rig.owner(TXP_PAD, 1, 0)
  await rig.owner(TXN_PAD, 1, 1)
  await rig.insel(0, 0, RXP_PAD)
  await rig.insel(0, 1, RXN_PAD)
  await lane_setup(rig, 1, tx_table(), TX_OUTMAP, p=TX_P, lsr_t=TX_CHUNK, lsb_first=False, attach=False,
                   sel2=lct.SEL_LSR_EMPTY, crc=(1, 32))
  await rig.engine_cfg(1, 1, TX_SHIFTCFG)
  await rig.load(1, rt_prog(rt, resp_pad, flags))
  await lane_setup(rig, 0, rx_table(), TX_OUTMAP, p=HALF, s=RX_STROBE, sync=(SYNC_HARD, EDGE_EITHER, 1),
                   sel1=lct.SEL_PIN_B, sel2=lct.SEL_HIT, k=RX_K, pin_a=0, pin_b=1, lsr_t=17, lsb_first=False,
                   attach=False, crc=(1, 1))
  await rig.engine_cfg(0, 1, RX_SHIFTCFG)
  await rig.load(0, rx_prog())


async def run_rt(rig, messages, rt=RT_ADDR, tx_words=(), lead=300, ppm=0.0, dead=2.0, tail=6000, resp_pad=None,
                 flags=None):
  """Run the remote terminal against the bus controller model. tx_words are formatted FIFO words for engine 0
  (the data the terminal would send on a transmit command). Returns the wave info, the records popped from RX
  FIFO 1, and the levels on the TX pads."""
  await rig.fresh()
  await rt_setup(rig, rt, resp_pad, flags)
  wave, info, end = build_wave(messages, lead, ppm, dead)
  src = BusController(rig, wave)
  for w in tx_words[:rig.fifo_depth]:
    await rig.tx_put(0, w)
  schedule = []
  if len(tx_words) > rig.fifo_depth:
    k = 0
    for m in messages:
      k += len(m["words"])
      if expected_message(m["words"], rt, [0] * len(tx_words))[1] == MODE_TX:
        break
    first = info[k - 1] + WORD_CLOCKS + 1000
    schedule = [(first + WORD_CLOCKS * j, w) for j, w in enumerate(tx_words[rig.fifo_depth:])]
  await rig.start(1)
  await rig.start(0)
  src.begin(rig)
  records = []
  while rig.t - src.t0 < end + tail + WORD_CLOCKS * len(tx_words):
    if schedule and schedule[0][0] <= rig.t - src.t0:
      await rig.tx_put(0, schedule.pop(0)[1])
      continue
    await rig.cycle(100)
    while (await rig.status()) & RX1_NOT_EMPTY:  # the 2-byte status read polls faster than the FIFO fills
      records += await rig.read(FIFO_BASE + 0x10 + 4)
  return info, records, levels_from_trace(rig.trace[src.t0:]), src.t0


# Oracle for the terminal's behaviour, from MIL-STD-1553B 4.4.1.1 (word validation), 4.4.3 (remote terminal),
# 4.3.3.6 (message formats). The mode numbers are the firmware's reporting convention.
MODE_RX, MODE_BC, MODE_TX, MODE_IGNORED, MODE_ERROR, MODE_COUNT = 0, 1, 2, 3, 4, 5
END_TOKEN = 0x80000000


def token_a(kind_code, lstate, crc):
  return (kind_code << 4) | (lstate << 1) | crc


def bus_view(words):
  """The tokens the receiver must produce for the words of one message, and whether the message ends in the
  middle of a word. A token is (A field, data16 or None)."""
  toks = []
  for w in words:
    if w.get("bad_sync") is not None:
      toks.append((token_a(3, 0, 0), None))
      return toks, True
    kind_code = 0 if w["kind"] == "C" else 1
    if w.get("manchester_fault") is not None:
      toks.append((token_a(kind_code, RX_ERR, 0), None))
      return toks, True
    toks.append((token_a(kind_code, RX_OK, 0 if w.get("bad_parity") else 1), w["value"]))
  return toks, False


def expected_message(words, rt=RT_ADDR, tx_values=(), flags=None):
  """Returns (tokens, mode, remaining, respond, response_words): what 4.4.3 requires of a terminal with address
  rt that receives these words as one contiguous message."""
  toks, _ = bus_view(words)
  mode, n = MODE_IGNORED, 0
  a, data = toks[0]
  if a == TOKEN_VALID_CMD:
    addr, tr, count = (data >> 11) & 31, (data >> 10) & 1, (data & 31) or 32
    if addr == rt:
      mode, n = (MODE_TX, 0) if tr else (MODE_RX, count)
    elif addr == BROADCAST and not tr:
      mode, n = MODE_BC, count
  for a, data in toks[1:]:
    if a != TOKEN_VALID_DATA:
      mode = MODE_ERROR if mode in (MODE_RX, MODE_BC, MODE_TX) else mode
    elif mode in (MODE_RX, MODE_BC):
      mode, n = (MODE_ERROR, n) if n == 0 else (mode, n - 1)
    elif mode == MODE_TX:
      mode = MODE_ERROR
  if mode in (MODE_RX, MODE_BC) and n != 0:
    mode = MODE_COUNT
  respond = mode in (MODE_RX, MODE_TX)
  status = status_word(rt, **(flags or {}))
  response = []
  if respond:
    response = [("C", status)] + ([("D", v) for v in tx_values] if mode == MODE_TX else [])
  return toks, mode, n, respond, response


def split_records(records):
  """Records popped from RX FIFO 1 into messages: raw tokens up to the raw END token, then the summary."""
  out, cur, i = [], [], 0
  while i < len(records):
    r = records[i]
    if r == END_TOKEN:
      summary = records[i + 1] if i + 1 < len(records) else None
      out.append((cur, summary))
      cur = []
      i += 2
    else:
      cur.append(r)
      i += 1
  assert not cur, "records after the last end token: %r" % [hex(x) for x in cur]
  return out


def token_fields(r):
  return (r >> 17) & 63, (r >> 1) & 0xFFFF


MEASURED = {}  # response times (clocks) of the last remote terminal scenario; timing is checked, not compared


async def scn_m1553_rt(rig, messages, rt=RT_ADDR, tx_values=(), ppm=0.0, dead=2.0, lead=300, resp_pad=None, flags=None):
  """The bus controller model sends the messages; the terminal must report each word, decide as 4.4.3 requires,
  and respond within 4.0 to 12.0 us (4.3.3.8). tx_values are the data the host queues for a transmit command.
  Returns the host records and the words the terminal transmitted, per message."""
  tx_words = [fifo_word(v, "D", i == len(tx_values) - 1) for i, v in enumerate(tx_values)]
  info, records, levels, _ = await run_rt(rig, messages, rt, tx_words, lead, ppm, dead, resp_pad=resp_pad,
                                          flags=flags)
  assert await rig.err() == 0, await rig.err()
  starts, k = [], 0
  for m in messages:
    starts.append((info[k], info[k + len(m["words"]) - 1] + WORD_CLOCKS))
    k += len(m["words"])
  sent = decode_stream(levels)
  got = split_records(records)
  assert len(got) == len(messages), (len(got), len(messages))
  responses, times = [], []
  for i, m in enumerate(messages):
    toks, mode, n, respond, response = expected_message(m["words"], rt, tx_values, flags)
    raw, summary = got[i]
    assert len(raw) == len(toks), (i, [hex(r) for r in raw], toks)
    for r, (a, data) in zip(raw, toks):
      ra, rd = token_fields(r)
      if a is not None and (a & 0x30) == 0x30:
        assert (ra & 0x30) == 0x30, hex(r)
      elif (a >> 1) & 7 == RX_ERR:
        assert ra >> 1 & 7 == RX_ERR and ra >> 4 == a >> 4, hex(r)
      else:
        assert ra == a and rd == data, (hex(r), a, data)
    assert summary == (1 << 31) | (int(respond) << 16) | (mode << 8) | n, (i, hex(summary), mode, n, respond)
    lo, hi = starts[i][1], (starts[i + 1][0] if i + 1 < len(messages) else 1 << 30)
    words = [w for w in sent if lo <= w["ts"] - 0 < hi]
    assert [(w["kind"], w["value"]) for w in words] == response, (i, words, response)
    assert all(w["valid"] for w in words)
    if words:
      assert words[0]["ts"] >= lo
      for j in range(1, len(words)):
        assert words[j]["ts"] == words[j - 1]["ts"] + WORD_CLOCKS, "response words not contiguous"
      r_time = response_time({"ts": starts[i][1] - WORD_CLOCKS}, words[0])
      assert RESPONSE_MIN <= r_time <= RESPONSE_MAX, "response time %d clocks" % r_time
      times.append(r_time)
    responses.append([(w["kind"], w["value"]) for w in words])
  MEASURED["response_clocks"] = times
  return {"records": records, "responses": responses}
