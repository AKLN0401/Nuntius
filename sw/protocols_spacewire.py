"""SpaceWire data-strobe (DS) link, character level, as firmware: the chip transmits NULLs, FCTs, N-chars and
EOP/EEP with parity, and receives the same.

Same structure as protocols_sbus.py: firmware, external models, scenarios. Each scenario is `async def name(rig)`
and returns a dict of observables; the RTL test requires the same dict from the ISS. The character encoder, the
line model and the decoders are written from the description below, never from the firmware. Observables hold
decoded characters and intervals between pad edges, never absolute times (host access takes different numbers
of clocks on the ISS and the RTL).

Source of the description: ECSS-E-ST-50-12C (SpaceWire, 31 July 2008), clauses 5 (signals and encoding) and 7
(character formats), AS RECALLED. The standard was not open while this was written, so every value below is
unchecked against the document:
  signals   data D and strobe S; the strobe changes when D keeps its value from one bit to the next, so D xor S
            changes in every bit period and is the clock; both signals are low when the link starts
  data char parity bit P, data-control flag 0, eight data bits least significant first (10 bits)
  control   parity bit P, flag 1, two bits: FCT 00, EOP 01, EEP 10, ESC 11, in transmission order (4 bits)
  NULL      ESC followed by FCT (8 bits); sent whenever there is nothing else to send
  parity    odd: P makes the number of ones in {the data or control bits of the previous character, the flag of
            this character, P} odd, so every bit is covered once; the first character counts the previous
            bits as zero
  escape    ESC followed by anything but FCT is an escape error; a parity error ends decoding (link error)
  rate      starts at 10 Mbit/s; 2 to 200 Mbit/s afterwards; a link with no transition for 850 ns (+-?) is
            disconnected
  flow      an FCT grants the partner permission to send 8 N-chars; EOP and EEP end packets and consume credit
Not implemented: the link state machine (ErrorReset, Started, Connecting, Run), the timers (6.4 us, 12.8 us),
flow control credit (the host decides what to send), time-codes, disconnect detection, and the packet layers.

Choices that are this design's: transmit is engine 0 at 6 clocks per bit (10 Mbit/s) with D on uo[0] and S on
uo[1]; receive is lane 1 on ui[3] (D) and ui[4] (S), which samples every clock and returns the raw bit stream
(32 bits per word) for the host to split into characters, so the receiver itself checks nothing; the host
FIFO read takes about 900 clocks per word, so a burst is limited to the four words of the RX FIFO (128 bits)
at 10 Mbit/s, and continuous reception works below about 1 Mbit/s.
"""

import isa
import lct
from protocols import Prog, lane_setup
from protocols_serial import EdgeLog, Proc

BT = 6  # clocks per bit: 10 Mbit/s
SHIFTCFG0 = 1 << 13  # ISR shifts left: the character is assembled with its first bit lowest
MAX_GAP = 51  # clocks: 850 ns
CTRL = {"FCT": (0, 0), "EOP": (0, 1), "EEP": (1, 0), "ESC": (1, 1)}
CTRL_NAME = {v: k for k, v in CTRL.items()}


# ---- Oracles from the description --------------------------------------------------------------------

def xor_bits(bits):
  return sum(bits) & 1


def units(ch):
  return [("ESC",), ("FCT",)] if ch == ("NULL",) else [ch]


def sw_bits(chars, bad_parity=()):
  """Bits of a character list in transmission order. bad_parity: indexes of characters whose P is inverted."""
  bits, par = [], 0
  for k, ch in enumerate(chars):
    for j, u in enumerate(units(ch)):
      if u[0] == "N":
        flag, payload = 0, [(u[1] >> i) & 1 for i in range(8)]
      else:
        flag, payload = 1, list(CTRL[u[0]])
      p = 1 ^ par ^ flag ^ int(k in bad_parity and j == 0)
      bits += [p, flag] + payload
      par = xor_bits(payload)
  return bits


def sw_parse(bits):
  """Characters of a bit stream that starts at a character boundary; stops at the first link error."""
  items, par, i, esc = [], 0, 0, False
  while i + 2 <= len(bits):
    p, flag = bits[i], bits[i + 1]
    n = 4 if flag else 10
    if i + n > len(bits):
      break
    payload = bits[i + 2:i + n]
    if p != 1 ^ par ^ flag:
      items.append(("ERR", "parity"))
      return items
    par = xor_bits(payload)
    i += n
    if flag:
      name = CTRL_NAME[tuple(payload)]
      if esc:
        if name != "FCT":
          items.append(("ERR", "escape"))
          return items
        items.append(("NULL",))
        esc = False
      elif name == "ESC":
        esc = True
      else:
        items.append((name,))
    else:
      if esc:
        items.append(("ERR", "escape"))
        return items
      items.append(("N", sum(b << k for k, b in enumerate(payload))))
  return items


def ds_decode(edges_d, edges_s):
  """Bits and event intervals from the transitions of D and S: every bit is one transition of D or of S (a
  simultaneous change of both is a violation); its value is D after the transition."""
  ev = sorted([(t, 0, lv) for t, lv in edges_d] + [(t, 1, lv) for t, lv in edges_s])
  assert len({e[0] for e in ev}) == len(ev), "D and S changed in the same clock"
  bits = [lv if which == 0 else d for which, lv, d in _walk(ev)]
  gaps = [b[0] - a[0] for a, b in zip(ev, ev[1:])]
  return bits, gaps


def _walk(ev):
  d = 0
  for _, which, lv in ev:
    if which == 0:
      d = lv
    yield which, lv, d


def words_bits(words):
  return [(w >> i) & 1 for w in words for i in range(32)]


def tx_word(ch):
  """Host word for the transmit FIFO: N-char data, or 0x100 | the two control bits (first bit lowest)."""
  if ch[0] == "N":
    return ch[1]
  return 0x100 | CTRL[ch[0]][0] | (CTRL[ch[0]][1] << 1)


PACKET = [("FCT",), ("N", 0x01), ("N", 0xA5), ("N", 0x00), ("N", 0xFF), ("EOP",), ("N", 0x7E), ("EEP",)]
BURST = [("NULL",), ("FCT",), ("N", 0x12), ("N", 0xA5), ("N", 0x00), ("N", 0xFF), ("EOP",), ("NULL",)]


# ---- Line models -------------------------------------------------------------------------------------

class SpwSource:
  """Drives bits as data-strobe on ui_in[3] (D) and ui_in[4] (S), bt clocks per bit, then holds both."""

  def __init__(self, rig, bits, bt=BT, lead=600):
    self.bits, self.bt, self.lead = bits, bt, lead
    rig.drive_ui(3, 0)
    rig.drive_ui(4, 0)
    Proc(rig, self.run(rig))

  def run(self, rig):
    yield self.lead
    d = s = 0
    for b in self.bits:
      s ^= int(b == d)
      d = b
      rig.drive_ui(3, d)
      rig.drive_ui(4, s)
      yield self.bt


# ---- Firmware: transmit, engine 0 --------------------------------------------------------------------
# Engine 0 at DIV 1, SHIFTCFG 1 << 13. Logical pins 0 and 1 are D and S (uo[0], uo[1]); side-set drives both in the
# same clock. The program is a state machine in its code: one block per (D, S) value, each starting a bit by a SET
# with the side-set of that state, then fetching the next bit from the OSR and jumping to the block of the next
# state (D becomes the bit; S changes when the bit equals D). Both paths of the bit branch take the same number
# of ticks, so the bit time is n ticks (n >= 5), DIV 1: 6 clocks at 10 Mbit/s.
# Between characters the code (label chend) takes the next word from the TX FIFO, or sends a NULL when the FIFO is
# empty (PULL without blocking returns X = 0x200), and builds the bits of the character in the ISR:
#   word  0..0xFF   N-char with that data
#         0x100 | a | b << 1   control character, bits a then b: FCT 0x100, EOP 0x102, EEP 0x101, ESC 0x103
#         0x200   NULL (what the idle fill supplies), 8 bits: P, 1, 1, 1, 0, 1, 0, 0 with P = the parity register
# Lane 0 is the parity register: width 1, polynomial 1, so the CRC unit holds the exclusive-or of the bits fed.
# Each character's data or control bits (8 bits, upper bits zero) are loaded into the LSR after the register has
# been read and cleared, so the register always holds the previous character's parity when the next character
# is built. T holds the address of the block entry of the state the line is in, to resume there.

def set_label(p, dst, label, delay=0, side=None):
  return p._add("SET", isa.set_operand(dst, 0), delay, side, label)


def sw_tx_prog(n=BT):
  p = Prog()
  p.label("init").lane("crcon")
  p.lane("tx")
  p.lane("clrcrc")
  set_label(p, "t", "f00")
  p.jmp("always", "chend")
  for s in (0, 1):
    for d in (0, 1):
      name = "%d%d" % (d, s)
      nxt = [(b, s ^ int(b == d)) for b in (0, 1)]
      p.label("a" + name).mov("x", "none", "x")
      p.label("b" + name)
      set_label(p, "t", "f" + name, delay=n - 5, side=(d, s))
      p.jmp("x--", "c" + name)
      p.jmp("always", "chend")
      p.label("f" + name).mov("osr", "none", "isr")
      p.label("c" + name).out("y", 1)
      p.jmp("!y", "a%d%d" % nxt[0])
      p.jmp("always", "b%d%d" % nxt[1])
  p.label("chend").set("x", 0x200)
  p.pull(block=False)
  p.out("x", 8)
  p.out("y", 2)
  p.in_("x", 8)
  p.mov("x", "none", "crc")
  p.lane("clrcrc")
  p.mov("lsr", "none", "isr")
  p.jmp("!y", "dchar")
  p.add("y", -1)
  p.jmp("!y", "cchar")
  p.add("x", 0x2E)
  p.mov("isr", "none", "x")
  p.set("x", 7)
  p.jmp("always", "go")
  p.label("dchar").in_("null", 1)
  p.jmp("!x", "dp1")
  p.in_("null", 1)
  p.jmp("always", "dn")
  p.label("dp1").set("y", 1)
  p.in_("y", 1)
  p.label("dn").set("x", 9)
  p.jmp("always", "go")
  p.label("cchar").set("y", 1)
  p.in_("y", 1)
  p.jmp("!x", "cp0")
  p.in_("y", 1)
  p.jmp("always", "cn")
  p.label("cp0").in_("null", 1)
  p.label("cn").set("x", 3)
  p.label("go").mov("osr", "none", "t")
  p.out("pc", 8)
  return p


# ---- Firmware: receive, engine 1 ---------------------------------------------------------------------
# Lane 1 does the work: its table keeps the previous value of D xor S in its state and, in the clock D xor S
# changes, shifts D into the LSR (sampling every clock, P = 1). Attached to engine 1's RX FIFO, the lane pushes
# every 32 bits, the first bit received in bit 0. The engine only enables the lane.

def ds_rx_table():
  def rule(state, _s2, s, d):
    q = d ^ s
    if q != state:
      return q, d, 1
    return state, 0, 0

  return lct.build(2, rule)


def sw_rx_prog():
  p = Prog()
  p.lane("rx")
  p.label("idle").jmp("always", "idle")
  return p


# ---- Scenarios ---------------------------------------------------------------------------------------

async def spw_setup(rig, n=BT):
  await rig.owner(0, 0, 0)
  await rig.owner(1, 0, 1)
  await rig.insel(1, 0, 0)
  await rig.insel(1, 1, 1)
  await rig.engine_cfg(0, 1, SHIFTCFG0)
  await rig.engine_cfg(1, 1, 0)
  nrz = lct.nrz()
  await lane_setup(rig, 0, nrz.tx.table, nrz.outmap, p=1, lsr_t=8, lsb_first=True, crc=(1, 1), pin_a=6, pin_b=7)
  await lane_setup(rig, 1, ds_rx_table(), [(0, 0)] * 4, p=1, sel1=lct.SEL_PIN_B, lsr_t=32, lsb_first=True,
                   attach=True, pin_a=0, pin_b=1)
  await rig.load(0, sw_tx_prog(n).words())
  await rig.load(1, sw_rx_prog().words())
  await rig.start(0)
  await rig.start(1)


async def scn_spw_tx(rig, chars=PACKET, n=BT):
  """Transmit: the host pushes the characters; the chip fills with NULLs between them. The model decodes D and S
  from pads 0 and 1: parity, escape sequences, transitions, and the longest time without one."""
  ed = EdgeLog(rig, lambda r: r.pad_out(0))
  es = EdgeLog(rig, lambda r: r.pad_out(1))
  await spw_setup(rig, n)
  for ch in chars:
    await rig.tx_put_when_space(0, tx_word(ch))
  want = len(chars)
  for _ in range(2000):
    bits, gaps = ds_decode(ed.edges, es.edges)
    items = [i for i in sw_parse(bits) if i != ("NULL",)]
    if len(items) >= want:
      break
    await rig.cycle(120)
  await rig.cycle(200)
  bits, gaps = ds_decode(ed.edges, es.edges)
  items = sw_parse(bits)
  got = [i for i in items if i != ("NULL",)]
  assert not any(i[0] == "ERR" for i in items), items
  assert got == list(chars), (got, chars)
  assert items[0] == ("NULL",)
  assert max(gaps) <= MAX_GAP, max(gaps)
  assert await rig.err() == 0
  return {"chars": got, "min_interval": min(gaps)}


async def scn_spw_rx(rig, chars=BURST, bad_parity=(), bt=BT, burst=True):
  """Receive: the source model sends the characters (P inverted on those in bad_parity), padded with NULLs to
  whole words, and stops. The host decodes the words the chip captured. burst: the stream must fit the RX FIFO."""
  await spw_setup(rig)
  chars = list(chars)
  need = -(-len(sw_bits(chars)) // 32) * 32
  while len(sw_bits(chars)) < need:
    chars.append(("NULL",))
  bits = sw_bits(chars, bad_parity)
  nwords = len(bits) // 32
  assert nwords <= rig.fifo_depth or not burst, "burst longer than the RX FIFO"
  SpwSource(rig, bits, bt)
  words = []
  for _ in range(len(bits) * bt // 400 + 40):
    words += await rig.rx_drain(1)
    if len(words) == nwords:
      break
    await rig.cycle(400)
  assert len(words) == nwords, (len(words), nwords)
  assert await rig.err() == 0
  return {"words": len(words), "chars": sw_parse(words_bits(words))}
