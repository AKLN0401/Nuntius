"""NMRA Digital Command Control (DCC) as firmware: command station transmit (engine 0) and decoder receive
(engine 1), with the track model, packet encoder and decoder, and scenarios shared by the ISS tests
(test_protocols_dcc.py) and the RTL cocotb tests (test/test_protocols_dcc.py).

The track model, the packet builders and the packet parser (section "Standard") are written from NMRA S-9.1
(electrical, DRAFT of 2026-06-16, tables 2.1 and 2.2), S-9.2 (July 2004 edition) and S-9.2.1 (2025-01-24 edition),
not from the firmware. The firmware computes the error detection byte with the lane CRC unit set to width 8 and
polynomial 1: the register then rotates left one bit per input bit with the input XORed into bit 0, so after
each byte the register holds the XOR of the bytes so far (DShot uses the same register at width 4).
"""

import isa
import lct
from protocols import Prog, lane_setup

LSR_EMPTY = isa.LANE_FLAGS["lsr_empty"]
CLK_PER_US = 60

# ---- Standard ----------------------------------------------------------------------------------------------
# S-9.1 Table 2.1 (microseconds). Command station: one-bit half period 55..61 (nominal 58), the two halves of a
# one bit differ by at most 3 (t1d); a zero-bit half period is at least 95 (nominal 100), a stretched half up to
# 9900, a stretched zero bit at most 12000 in total (t0total), and the two halves of a non-stretched zero bit
# differ by at most 3 (t0d). Decoder: one-bit half period 52..64 (tr1), halves differing by at most 6 (tr1d);
# zero-bit half period 90..10000 (tr0).
T1_MIN, T1_NOM, T1_MAX, T1_DELTA = 55, 58, 61, 3
T0_MIN, T0_NOM, T0_STRETCH_MAX, T0_TOTAL_MAX, T0_DELTA = 95, 100, 9900, 12000, 3
TR1_MIN, TR1_MAX, TR1_DELTA = 52, 64, 6
TR0_MIN, TR0_MAX = 90, 10000
# S-9.2: a command station sends at least 14 preamble bits; a decoder accepts 10 or more complete one bits
# ("must not accept ... less than 10"); the packet end bit is a 1; the bitstream continues 26 us after it.
PREAMBLE_CS_MIN, PREAMBLE_DEC_MIN = 14, 10
# S-9.2.1 1.1: a packet has 3 to 6 data bytes (inclusive of the error byte).
PACKET_MIN_BYTES, PACKET_MAX_BYTES = 3, 6


def edc(data):
  """S-9.2 error detection byte: bitwise exclusive OR of the other bytes."""
  v = 0
  for b in data:
    v ^= b
  return v


def packet_bits(data, preamble=14):
  """Preamble ones, then per byte a 0 and its 8 bits (MSB first), then the end bit 1; data includes the EDC."""
  bits = [1] * preamble
  for b in data:
    bits += [0] + [(b >> i) & 1 for i in range(7, -1, -1)]
  return bits + [1]


# Packet builders (S-9.2 baseline, S-9.2.1 extended). Each returns the bytes without the error byte.
def addr_bytes(address):
  """1..127: one byte 0AAAAAAA. 192..10239 (S-9.2.1 2.3): two bytes, bits 7-6 of the first are 1, bit 5 is the
  most significant address bit; the primary byte is 11000000 to 11100111 (192 to 231)."""
  if 0 <= address <= 127:
    return [address]
  assert 128 <= address <= 10239, address
  return [0xC0 | (address >> 8), address & 0xFF]


def speed_baseline(address, forward, c, ssss):
  """S-9.2 baseline: address byte, 01DCSSSS."""
  return addr_bytes(address) + [0x40 | (int(forward) << 5) | (c << 4) | ssss]


def speed_128(address, forward, step):
  """S-9.2.1 2.3.2.1: advanced operation 001 11111, then D SSSSSSS (bit 7 direction)."""
  return addr_bytes(address) + [0x3F, (int(forward) << 7) | step]


def function_group_1(address, fl, f1_f4):
  """S-9.2.1 2.3.4: 100 FL F4 F3 F2 F1."""
  return addr_bytes(address) + [0x80 | (fl << 4) | f1_f4]


def function_group_2(address, high, f):
  """S-9.2.1 2.3.5: 101 S DDDD; S = 1 selects F5-F8, S = 0 selects F9-F12 (this mapping is from memory of the
  standard: the text layer of the PDF is garbled at that sentence)."""
  return addr_bytes(address) + [0xA0 | (int(high) << 4) | f]


IDLE = [0xFF, 0x00]          # S-9.2: 11111111 0 00000000 0 11111111 (error byte 0xFF)
RESET = [0x00, 0x00]


def parse_packet(data):
  """Interpret a packet (bytes including the error byte). Returns a dict."""
  assert PACKET_MIN_BYTES <= len(data) <= PACKET_MAX_BYTES, len(data)
  out = {"edc_ok": edc(data[:-1]) == data[-1]}
  a = data[0]
  body = data[1:-1]
  if a == 0xFF:
    out["kind"] = "idle"
    return out
  if a == 0:
    out["address"] = "broadcast"
  elif a <= 127:
    out["address"] = a
  elif 0xC0 <= a <= 0xE7:
    out["address"] = ((a & 0x3F) << 8) | body[0]
    body = body[1:]
  else:
    out["address"] = "reserved%02X" % a
  if not body:
    out["kind"] = "short"
    return out
  i = body[0]
  ccc = i >> 5
  if ccc == 0 and i == 0:
    out["kind"] = "reset"
  elif ccc == 0b010 or ccc == 0b011:
    out["kind"] = "speed"
    out["forward"] = bool(i & 0x20)
    out["c"] = (i >> 4) & 1
    out["ssss"] = i & 15
  elif ccc == 0b001 and i & 31 == 31 and len(body) == 2:
    out["kind"] = "speed128"
    out["forward"] = bool(body[1] & 0x80)
    out["step"] = body[1] & 0x7F
  elif ccc == 0b100:
    out["kind"] = "f1"
    out["fl"] = (i >> 4) & 1
    out["f"] = i & 15
  elif ccc == 0b101:
    out["kind"] = "f5_8" if i & 0x10 else "f9_12"
    out["f"] = i & 15
  else:
    out["kind"] = "other"
  return out


class TrackError(AssertionError):
  pass


def levels_of(trace, pad):
  out = []
  for uo, uio_out, uio_oe in trace:
    out.append((uo >> pad) & 1 if pad <= 6 else (uio_out >> (pad - 7)) & 1)
  return out


def half_periods(levels):
  """(start index, duration in clocks, level) of every complete half period (between two edges)."""
  edges = [i for i in range(1, len(levels)) if levels[i] != levels[i - 1]]
  return [(a, b - a, levels[a]) for a, b in zip(edges, edges[1:])]


def decode_track(trace, pad_a, pad_b, strict=True):
  """Command-station side check of the track pair (S-9.1 2.1, 2.2, Table 2.1) and S-9.2 packet parse.

  The two rails must have opposite levels in every cycle after the first edge. A bit is a pair of half
  periods that starts at a rising edge of rail A. Returns (packets, stats): packets as dicts with the bytes
  (error byte last), the count of preamble ones before the packet start bit, and stats with the set of
  one-bit half periods and zero-bit half periods in microseconds."""
  a, b = levels_of(trace, pad_a), levels_of(trace, pad_b)
  first = next(i for i in range(1, len(a)) if a[i] != a[i - 1])
  assert all(a[i] != b[i] for i in range(first, len(a))), "rails not complementary"
  hp = half_periods(a)
  hp = hp[[h[2] for h in hp].index(1):]
  bits, one_halves, zero_halves, times = [], set(), set(), []
  for (s1, d1, l1), (s2, d2, l2) in zip(hp[0::2], hp[1::2]):
    times.append((s1 / CLK_PER_US, (s2 + d2) / CLK_PER_US))
    h1, h2 = d1 / CLK_PER_US, d2 / CLK_PER_US
    if T1_MIN <= h1 <= T1_MAX:
      if strict and not (T1_MIN <= h2 <= T1_MAX and abs(h1 - h2) <= T1_DELTA):
        raise TrackError("one bit halves %.3f %.3f us" % (h1, h2))
      bits.append(1)
      one_halves.update((d1, d2))
    elif h1 >= T0_MIN:
      if strict:
        if h1 > T0_STRETCH_MAX or h2 > T0_STRETCH_MAX or not h2 >= T0_MIN or h1 + h2 > T0_TOTAL_MAX:
          raise TrackError("zero bit halves %.3f %.3f us" % (h1, h2))
        if abs(h1 - h2) > T0_DELTA and min(h1, h2) < T0_NOM + T0_DELTA:
          raise TrackError("zero bit halves differ %.3f %.3f us" % (h1, h2))
      bits.append(0)
      zero_halves.update((d1, d2))
    else:
      raise TrackError("half period %.3f us fits neither bit" % h1)
  packets, i, ones = [], 0, 0
  while i < len(bits):
    if bits[i] == 1:
      ones += 1
      i += 1
      continue
    # a 0 after the preamble is the packet start bit
    data, j = [], i
    start = i
    while True:
      if j + 9 >= len(bits):
        return packets, {"one": sorted(one_halves), "zero": sorted(zero_halves)}  # last packet incomplete
      assert bits[j] == 0, "byte start bit missing at bit %d" % j
      data.append(sum(bit << (7 - k) for k, bit in enumerate(bits[j + 1:j + 9])))
      sep = bits[j + 9] if j + 9 < len(bits) else None
      j += 9
      if sep == 1:
        break
      assert sep == 0
    packets.append({"bytes": tuple(data), "preamble": ones, "start_us": times[start][0], "end_us": times[j][1]})
    ones = 0
    i = j + 1
  return packets, {"one": sorted(one_halves), "zero": sorted(zero_halves)}


# ---- Command station firmware (engine 0, divider 60: one tick is 1 us) ---------------------------------------
# Logical pins 0 and 1 drive the two rails (pads 0 and 1): side=1,0 is rail A high, side=0,1 is rail B high.
# The loop below sends one bit per pass from OSR (threshold 8, so JMP !osre ends a byte). FIFO words per packet:
# a control word (bit 4 idle, bit 3 corrupt the error byte, bits 2:0 the number of data bytes n, 1 to 4) and,
# unless idle, the data bytes left-justified. With an empty FIFO the engine sends an idle packet, so the track
# never stops. Every bit is built from instructions whose delays add up to the half periods, so the edge
# spacing is exact: one bit 58 + 58 ticks, zero bit 100 + 100 ticks.
SHIFTCFG_TX = 8 | (1 << 5) | (1 << 13)  # OSR threshold 8, OSR and ISR shift left
SHIFTCFG_RX = 10 | (1 << 5) | (1 << 13)  # OSR threshold 10, OSR and ISR shift left
DCC_US = 60


def hold(p, ticks, side=None):
  """No-op instructions (MOV y, y) that take `ticks` ticks in total; side applies at the first."""
  while ticks > 0:
    n = min(ticks, 32)
    p.mov("y", "none", "y", delay=n - 1, side=side)
    side = None
    ticks -= n


def dcc_tx_prog():
  p = Prog()
  p.set("pindirs", 3)
  p.lane("crcon")
  p.lane("tx")
  p.jmp("always", "ol_entry", side=(1, 0))
  # one data bit: OSR bit to x, high half with the jump on the bit, low half ends with the loop test
  p.label("l_top").out("x", 1, side=(1, 0))
  p.jmp("!x", "l_zero")
  p.mov("y", "none", "y", delay=31)                   # ticks 2..57 of a one bit
  p.mov("y", "none", "y", delay=23)
  p.mov("y", "none", "y", side=(0, 1), delay=31)      # 58..89
  p.jmp("!osre", "l_top", delay=25)                   # 90..115
  p.label("l_ft").jmp("y--", "sb_next", side=(1, 0))  # next bit: tick 0 of a zero bit or the end bit
  p.label("ol_entry").set("y", 14, delay=30)          # end bit and preamble: 15 ones, y = 14
  p.label("ol_h2").mov("y", "none", "y", delay=25)
  p.mov("y", "none", "y", side=(0, 1), delay=31)
  p.jmp("y--", "ol_h1p", delay=25)
  # first zero bit of the packet (start bit): pull the packet, compute the error byte
  p.set("x", 0x12, side=(1, 0))                       # fallback control word: idle packet, 2 data bytes
  p.pull(block=False)
  p.out("null", 27)
  p.out("x", 1)                                       # idle flag
  p.mov("t", "none", "x")
  p.out("x", 1)                                       # corrupt flag
  p.mov("isr", "none", "x")
  p.out("y", 3)                                       # n
  p.mov("x", "none", "t")
  p.jmp("!x", "getd")
  p.set("x", 0xFF)
  p.mov("osr", "reverse", "x")                        # idle data 0xFF000000
  p.jmp("always", "join")
  p.label("getd").pull(delay=2)
  p.label("join").lane("clrcrc")
  p.mov("lsr", "none", "osr")
  p.wait(1, "lane", LSR_EMPTY)
  p.mov("x", "none", "isr")
  p.jmp("!x", "ok")
  p.mov("x", "invert", "crc")
  p.jmp("always", "edc")
  p.label("ok").mov("x", "none", "crc", delay=1)
  p.label("edc").mov("isr", "none", "x")
  p.in_("null", 24)                                   # isr = error byte in 31:24
  hold(p, 100 - 22)
  hold(p, 99, side=(0, 1))
  p.jmp("always", "l_top")
  p.label("ol_h1p").jmp("always", "ol_h2", side=(1, 0), delay=31)
  p.label("l_zero")
  p.mov("y", "none", "y", delay=31)
  p.mov("y", "none", "y", delay=31)
  p.mov("y", "none", "y", delay=31)
  p.mov("y", "none", "y", delay=1)                    # ticks 2..99
  p.mov("y", "none", "y", side=(0, 1), delay=31)      # 100..131
  p.mov("y", "none", "y", delay=31)
  p.mov("y", "none", "y", delay=31)
  p.jmp("!osre", "l_top", delay=3)                    # 196..199
  p.jmp("y--", "sb_next", side=(1, 0))                # copy of l_ft for a byte that ended with a zero bit
  p.set("y", 14, delay=29)
  p.jmp("always", "ol_h2")
  # later zero bits: the byte start bit; y = 0 means the error byte comes next
  p.label("sb_next").jmp("!y", "sb_err")
  p.mov("osr", "none", "osr")
  hold(p, 97)
  hold(p, 99, side=(0, 1))
  p.jmp("always", "l_top")
  p.label("sb_err").mov("osr", "none", "isr")
  hold(p, 97)
  hold(p, 99, side=(0, 1))
  p.jmp("always", "l_top")
  return p.words()


def tx_words(data, bad=False, idle=False):
  """Control word and data word for the transmit firmware (data bytes without the error byte, 1 to 4)."""
  assert 1 <= len(data) <= 4
  word = 0
  for i, b in enumerate(data):
    word |= b << (24 - 8 * i)
  return len(data) | (int(bad) << 3) | (int(idle) << 4), word


def packet_us(data):
  """Length of end bit + 14 preamble ones + packet, in us, at nominal timing (zero bit 200, one bit 116)."""
  bits = packet_bits(list(data) + [edc(data)], preamble=15)
  return sum(116 if b else 200 for b in bits)


MIN_SPACING_US = 5000  # S-9.2: end bit of a packet to the start bit of the next packet to the same decoder


async def scn_tx(rig, slots, tail_us=8500, owners=True):
  """Command station on pads 0 and 1. slots: (name, data bytes without the error byte, corrupt flag), or None for
  a slot the host leaves empty so the engine sends an idle packet. The checks use decode_track (complementary
  rails, S-9.1 half periods, S-9.2 preamble of at least 14 ones, packet structure, error byte) and parse_packet
  (S-9.2.1)."""
  code = lct.nrz()
  if owners:  # the crossbar cannot be written while an engine runs
    await rig.owner(0, 0, 0)
    await rig.owner(1, 0, 1)
  await lane_setup(rig, 0, code.tx.table, code.outmap, p=1, lsr_t=32, lsb_first=False, crc=(1, 8), pin_a=6, pin_b=7)
  await rig.engine_cfg(0, DCC_US, SHIFTCFG_TX)
  await rig.load(0, dcc_tx_prog())
  begin = [0]
  for sl in slots:
    begin.append(begin[-1] + packet_us(sl[1] if sl else IDLE))

  async def push(sl):
    c, d = tx_words(sl[1], bad=sl[2])
    await rig.tx_put(0, c)
    await rig.tx_put(0, d)
  if slots[0]:
    await push(slots[0])
  await rig.start(0)
  t0 = rig.t
  for k in range(1, len(slots)):
    if slots[k]:
      await rig.cycle(t0 + (begin[k - 1] + 3000) * CLK_PER_US - rig.t)
      await push(slots[k])
  await rig.cycle(t0 + (begin[-1] + tail_us) * CLK_PER_US - rig.t)
  got, stats = decode_track(rig.trace, 0, 1)
  assert await rig.err() == 0
  res = []
  for k, sl in enumerate(slots):
    pk = got[k]
    if sl is None:
      assert pk["bytes"] == (0xFF, 0x00, 0xFF), pk
      continue
    name, data, bad = sl
    want = list(data) + [edc(data)]
    if bad:
      want[-1] ^= 0xFF
    assert list(pk["bytes"]) == want, (name, pk, want)
    assert pk["preamble"] >= PREAMBLE_CS_MIN, (name, pk)
    parsed = parse_packet(pk["bytes"])
    assert parsed["edc_ok"] == (not bad), (name, parsed)
    res.append((name, pk["bytes"], pk["preamble"], parsed))
  assert got[len(slots)]["bytes"] == (0xFF, 0x00, 0xFF)  # idle fill after the last slot
  last = {}
  for pk in got:
    if pk["bytes"][0] == 0xFF:
      continue
    if pk["bytes"][0] in last:
      assert pk["start_us"] - last[pk["bytes"][0]] >= MIN_SPACING_US, (pk, last)
    last[pk["bytes"][0]] = pk["end_us"]
  assert stats["one"] == [58 * CLK_PER_US] and stats["zero"] == [100 * CLK_PER_US], stats
  return {"packets": res, "one_half_clocks": stats["one"], "zero_half_clocks": stats["zero"], "count": len(got)}


TX_BASELINE = (
  ("reset", RESET, False),
  ("speed forward", speed_baseline(3, True, 1, 0b0101), False),
  None,
  ("speed reverse", speed_baseline(127, False, 0, 0b0010), False),
)
TX_EXTENDED = (
  ("speed 128", speed_128(3, True, 0x55), False),
  ("function group 1", function_group_1(4, 1, 0b1010), False),
  ("function group 2", function_group_2(5, True, 0b0110), False),
  ("long address speed 128", speed_128(1234, False, 0x7F), False),
)
TX_STREAM = (
  ("speed", speed_baseline(3, True, 1, 0b0101), False),
  None,
  ("speed repeated", speed_baseline(3, True, 1, 0b0101), False),
  ("speed bad error byte", speed_baseline(6, True, 1, 0b0101), True),
)


# ---- Decoder firmware (engine 1, divider 1: one tick is one clock) -----------------------------------------------
# Input: logical pin 0 (one rail of the track pair through a comparator). A bit starts at a rising edge: a high
# half period, then a low half period. Each half is classified by windows of the WAIT timeout, counted from the edge:
# before W1_US a further edge is a short half (error), W1_US to W2_US is a one half, W2_US to W3_US is a gap (error),
# W3_US to W4_US is a zero half, later is a stuck line (error). The window edges are set by the constants below
# (measured with the scenarios, see scn_rx_limits) so that the accepted ranges include the decoder limits of S-9.1
# (one: 52 to 64 us, zero: 90 to 10000 us).
RX_W1 = 52 * 60 - 20
RX_STATUS_MATCH, RX_STATUS_BROADCAST, RX_STATUS_EDC, RX_STATUS_TIMING, RX_STATUS_LONG = 1, 2, 12, 14, 15


def half(p, tag, pol, w1=RX_W1, w3_len=26 * 60 - 28, w4_chunk=59458, w4_chunks=10):
  """One half period. Exits: jump to <tag>_one, <tag>_zero, e_short, e_gap, or e_stuck."""
  p.label(tag).set("t", w1)
  p.wait(pol, "pin", 0, tmo=True)
  p.jmp("to", tag + "_2")
  p.jmp("always", "e_short")
  p.label(tag + "_2").set("y", 11)
  p.label(tag + "_2l").set("t", 58)
  p.wait(pol, "pin", 0, tmo=True)
  p.jmp("to", tag + "_2n")
  p.jmp("always", tag + "_one")
  p.label(tag + "_2n").jmp("y--", tag + "_2l")
  p.set("t", w3_len)
  p.wait(pol, "pin", 0, tmo=True)
  p.jmp("to", tag + "_4")
  p.jmp("always", "e_gap")
  p.label(tag + "_4").set("y", w4_chunks - 1)
  p.label(tag + "_4l").set("t", w4_chunk)
  p.wait(pol, "pin", 0, tmo=True)
  p.jmp("to", tag + "_4n")
  p.jmp("always", tag + "_zero")
  p.label(tag + "_4n").jmp("y--", tag + "_4l")
  p.jmp("always", "e_stuck")


def status_word(p, code):
  """isr = code << 28 | y, and push it (y holds a byte count of 4 bits)."""
  p.in_("null", 32)
  p.set("x", code)
  p.in_("x", 4)
  p.in_("null", 24)
  p.in_("y", 4)
  p.push(block=False)


def dcc_rx_prog(address=3, long_address=False, w1=RX_W1):
  """Decoder for one programmed address: a short address (1 to 127, byte 0AAAAAAA) or a long address
  (the two address bytes as sent, 0xC000 to 0xE7FF, e.g. 0xC4D2 for 1234). Output words: an accepted packet gives its bytes right-justified in one word
  and then a status word (code 1: addressed, 2: broadcast, in bits 31:28, byte count in 3:0); a bad error byte,
  a timing violation, or a packet over 4 bytes gives one status word (codes 12, 14, 15). Packets for other
  addresses give no word. The address is the immediate of the SET in `match`; the host rewrites that word to change it."""
  p = Prog()
  p.lane("crcon")
  p.label("resync")
  p.set("x", 0)
  p.mov("lstate", "none", "x")
  p.mov("osr", "none", "osr")
  p.wait(0, "pin", 0)
  p.wait(1, "pin", 0)
  half(p, "hh", 0, w1)
  p.label("hh_one").set("x", 1)
  p.jmp("always", "ll")
  p.label("hh_zero").set("x", 0)
  half(p, "ll", 1, w1)
  p.label("ll_one").set("y", 1)
  p.jmp("always", "bit")
  p.label("ll_zero").set("y", 0)
  p.label("bit").jmp("x!=y", "e_mixed")
  p.mov("y", "none", "lstate")
  p.jmp("!y", "pre")
  p.jmp("!osre", "inbyte")
  p.jmp("!x", "next_byte")
  # end bit: check the error byte, then the address
  p.lane("clrcrc")
  p.mov("t", "none", "y")                  # a running lane resets its state register, so keep the byte count
  p.mov("lsr", "none", "isr")
  p.lane("tx")
  p.wait(1, "lane", LSR_EMPTY)
  p.lane("disable")
  p.mov("x", "none", "crc")
  p.jmp("!x", "edc_ok")
  status_word(p, RX_STATUS_EDC)
  p.jmp("always", "done")
  p.label("edc_ok").mov("osr", "reverse", "isr")
  p.set("x", 3 if not long_address else 4)
  p.jmp("x!=y", "k4")
  p.out("null", 16)
  p.jmp("always", "cmp")
  p.label("k4").set("x", 4)
  p.jmp("x!=y", "done")                    # 5 to 7 byte counts cannot occur (next_byte stops at 4)
  p.out("null", 24 if not long_address else 16)
  p.label("cmp").mov("x", "reverse", "osr")
  p.label("match").set("y", address)
  p.jmp("x!=y", "other")
  p.push(block=False)
  p.mov("y", "none", "t")
  status_word(p, RX_STATUS_MATCH)
  p.jmp("always", "done")
  p.label("other")
  if not long_address:
    p.jmp("!x", "bcast")
  p.jmp("always", "done")
  if not long_address:
    p.label("bcast").push(block=False)
    p.mov("y", "none", "t")
    status_word(p, RX_STATUS_BROADCAST)
  p.label("done").set("x", 0)
  p.mov("lstate", "none", "x")
  p.mov("osr", "none", "osr")
  p.jmp("always", "hh")
  # bits inside a byte: shift in, count in the OSR (it starts at 2 of a 10-bit threshold)
  p.label("inbyte").in_("x", 1)
  p.out("null", 1)
  p.jmp("always", "hh")
  p.label("next_byte").set("x", 4)
  p.jmp("x!=y", "more")
  status_word(p, RX_STATUS_LONG)
  p.jmp("always", "resync")
  p.label("more").add("y", 1)
  p.mov("lstate", "none", "y")
  p.mov("osr", "none", "osr")
  p.out("null", 2)
  p.jmp("always", "hh")
  # preamble: count the ones in the OSR (threshold 10); the first zero after ten ones is the start bit
  p.label("pre").jmp("!x", "pre0")
  p.out("null", 1)
  p.jmp("always", "hh")
  p.label("pre0").jmp("!osre", "pre_short")
  p.set("x", 1)
  p.mov("lstate", "none", "x")
  p.mov("osr", "none", "osr")
  p.out("null", 2)
  p.in_("null", 32)
  p.jmp("always", "hh")
  p.label("pre_short").mov("osr", "none", "osr")
  p.jmp("always", "hh")
  # timing errors
  for tag in ("e_short", "e_gap", "e_stuck", "e_mixed"):
    p.label(tag)
    p.mov("y", "none", "lstate")
    status_word(p, RX_STATUS_TIMING)
    p.jmp("always", "resync")
  return p.words()


# ---- Track source and reference decoder (decoder side of S-9.1 and S-9.2) -------------------------------------
def wire_halves(data, preamble=14, one=(58, 58), zero=(100, 100), edits=None):
  """Half periods in us of a packet (data includes the error byte) as a list, one pair per bit. edits maps a
  bit index (counted from the first preamble bit) to the (first, second) half periods of that bit."""
  edits = edits or {}
  out = []
  for i, bit in enumerate(packet_bits(data, preamble)):
    out += list(edits.get(i, one if bit else zero))
  return out


def halves_to_segments(halves, lead_us=30):
  """(level, clocks): the line idles high for lead_us, then each half alternates starting low-to-high is not
  needed: the first half is the high half of the first bit."""
  segs = [(0, lead_us * CLK_PER_US)]
  level = 1
  for h in halves:
    segs.append((level, int(round(h * CLK_PER_US))))
    level ^= 1
  segs.append((level, 58 * CLK_PER_US))  # the next bit's rising edge ends the last low half
  segs.append((level ^ 1, 400 * CLK_PER_US))
  return segs


class WireSource:
  def __init__(self, rig, segs, pad_bit=3):
    self.segs, self.t0, self.k, self.bit = segs, None, 0, pad_bit
    self.ends, total = [], 0
    for _, d in segs:
      total += d
      self.ends.append(total)
    rig.drive_ui(pad_bit, 0)
    rig.devices.append(self)

  def begin(self, rig):
    self.t0 = rig.t

  @property
  def length(self):
    return self.ends[-1]

  def step(self, rig):
    if self.t0 is None:
      return
    el = rig.t - self.t0
    while self.k < len(self.segs) - 1 and el >= self.ends[self.k]:
      self.k += 1
    rig.drive_ui(self.bit, self.segs[self.k][0])


def ref_decoder(halves, address, long_address=False):
  """Words a decoder must report for a stream of half periods (us), written from S-9.1 table 2.1 (tr1: 52..64,
  tr0: 90..10000) and S-9.2 (at least 10 preamble ones, 0 start bit, bytes separated by 0, end bit 1, error byte
  the XOR). Bit pairs start at a rising edge. After a violation the decoder skips the bit (and the next one when
  the early edge was in the second half) and starts the preamble count again. Status words: (code << 28) | bytes."""
  def cls(h):
    if TR1_MIN <= h <= TR1_MAX:
      return 1
    if TR0_MIN <= h <= TR0_MAX:
      return 0
    return None
  words = []
  i, ones, data, k, cur = 0, 0, [], 0, []
  skip = 0
  n = len(halves) - len(halves) % 2
  while i + 1 < n:
    h1, h2 = halves[i], halves[i + 1]
    i += 2
    if skip:
      skip -= 1
      continue
    c1, c2 = cls(h1), cls(h2)
    if c1 is None or c2 is None or c1 != c2 or (c1 == 1 and abs(h1 - h2) > TR1_DELTA):
      words.append((RX_STATUS_TIMING << 28) | k)
      if c1 is not None and c2 is None and h2 < TR1_MIN:
        skip = 1
      ones, data, k, cur = 0, [], 0, []
      continue
    bit = c1
    if k == 0:
      if bit:
        ones += 1
      elif ones >= PREAMBLE_DEC_MIN:
        k, cur, data = 1, [], []
      else:
        ones = 0
      continue
    if len(cur) < 8:
      cur.append(bit)
      continue
    data.append(sum(b << (7 - j) for j, b in enumerate(cur)))
    cur = []
    if bit == 0:
      if k == 4:
        words.append((RX_STATUS_LONG << 28) | k)
        ones, data, k = 0, [], 0
      else:
        k += 1
      continue
    # end bit
    word = 0
    for b in data:
      word = (word << 8) | b
    if edc(data) != 0:
      words.append((RX_STATUS_EDC << 28) | k)
    elif long_address:
      if k == 4 and (data[0] << 8 | data[1]) == address:
        words += [word, (RX_STATUS_MATCH << 28) | k]
    elif data[0] == address and k in (3, 4):
      words += [word, (RX_STATUS_MATCH << 28) | k]
    elif data[0] == 0 and k in (3, 4):
      words += [word, (RX_STATUS_BROADCAST << 28) | k]
    ones, data, k = 0, [], 0
  return words


async def run_rx(rig, halves, address, long_address=False, w1=RX_W1, tail_us=300):
  await rig.fresh()
  code = lct.nrz()
  await rig.insel(1, 0, 0)
  await lane_setup(rig, 1, code.tx.table, code.outmap, p=1, lsr_t=32, lsb_first=False, crc=(1, 8), pin_a=6, pin_b=7)
  await rig.engine_cfg(1, 1, SHIFTCFG_RX)
  await rig.load(1, dcc_rx_prog(address, long_address, w1))
  src = WireSource(rig, halves_to_segments(halves))
  await rig.start(1)
  src.begin(rig)
  words = []
  step = 60 * 1000
  for _ in range(src.length // step + 2):
    await rig.cycle(step)
    words += await rig.rx_drain(1)
  assert await rig.err() == 0
  return words


def rx_stream(items):
  """items: list of dicts {data, preamble, one, zero, edits}; the data includes the error byte."""
  halves = []
  for it in items:
    halves += wire_halves(it["data"], it.get("preamble", 14), it.get("one", (58, 58)), it.get("zero", (100, 100)),
                          it.get("edits"))
  return halves


def with_edc(data):
  return list(data) + [edc(data)]


RX_ITEMS = (
  {"data": with_edc(speed_baseline(3, True, 1, 0b0101))},
  {"data": with_edc(speed_baseline(5, True, 1, 0b0101))},
  {"data": with_edc(RESET)},
  {"data": with_edc(speed_128(3, False, 0x55))},
  {"data": with_edc(function_group_1(3, 1, 0b1111)), "preamble": 10},
)


async def scn_rx_packets(rig, items=RX_ITEMS, address=3, long_address=False):
  halves = rx_stream(items)
  words = await run_rx(rig, halves, address, long_address)
  want = ref_decoder(halves, address, long_address)
  assert words == want, ([hex(w) for w in words], [hex(w) for w in want])
  return {"words": words}


def probe_stream(values, one_run=25):
  """A run of ones with, between runs of `one_run` ones, a bit whose two halves are each v us (v in values)."""
  halves = []
  for v in values:
    halves += [58, 58] * one_run + [v, v]
  halves += [58, 58] * one_run
  return halves


async def rx_rejects(rig, values, address=3):
  """Number of probe bits (each a bit with both halves v us) reported as a timing violation, in order."""
  words = await run_rx(rig, probe_stream(values), address)
  assert all(w >> 28 in (RX_STATUS_TIMING, RX_STATUS_EDC) for w in words), [hex(w) for w in words]
  return sum(w >> 28 == RX_STATUS_TIMING for w in words)


RX_NEG_DATA = with_edc(speed_baseline(127, True, 1, 0b0011))
RX_NEG_ITEMS = (
  {"data": RX_NEG_DATA[:-1] + [RX_NEG_DATA[-1] ^ 0x10]},          # bad error byte
  {"data": RX_NEG_DATA, "preamble": 9},                             # fewer than 10 preamble ones
  {"data": RX_NEG_DATA, "edits": {5: (70, 70)}},                    # one bit in the gap between 64 and 90 us
  {"data": RX_NEG_DATA, "edits": {20: (45, 45)}},                   # one bit shorter than 52 us
  {"data": RX_NEG_DATA, "edits": {16: (85, 85)}},                   # zero bit shorter than 90 us
  {"data": RX_NEG_DATA, "edits": {14: (100, 1000)}},                # stretched zero start bit: accepted
  {"data": RX_NEG_DATA},
)


async def scn_rx_negative(rig, items=RX_NEG_ITEMS):
  """Decoder at address 127: a bad error byte, a short preamble, and bits outside the S-9.1 decoder limits are
  rejected (an error status or no word); a stretched zero half and a good packet are accepted."""
  return await scn_rx_packets(rig, items, address=127)


RX_TOL_ITEMS = (
  {"data": with_edc(speed_baseline(3, True, 1, 0b0101)), "one": (52.5, 52.5)},
  {"data": with_edc(speed_baseline(3, True, 1, 0b0101)), "one": (63.5, 63.5)},
  {"data": with_edc(speed_baseline(3, True, 1, 0b0101)), "zero": (90.5, 90.5)},
)
RX_TOL_PROBES = (51.0, 65.0, 75.0, 88.0)


async def scn_rx_tolerance(rig, items=RX_TOL_ITEMS, probes=RX_TOL_PROBES):
  """Decoder at address 3 with all one bits at 52.5 us, at 63.5 us, and all zero bits at 90.5 us (inside the
  tr1 and tr0 limits: accepted), then single bits at 51, 65, 75 and 88 us (outside: each reported)."""
  r = await scn_rx_packets(rig, items)
  rejects = await rx_rejects(rig, probes)
  assert rejects == len(probes), rejects
  return {"words": r["words"], "rejects": rejects}


class Loopback:
  """Rail A (pad 0) fed back to ui_in[3] one clock later."""

  def __init__(self, rig):
    rig.drive_ui(3, 0)
    rig.devices.append(self)

  def step(self, rig):
    rig.drive_ui(3, rig.pad_out(0))


LOOP_SLOTS = (
  ("addressed", speed_baseline(3, True, 1, 0b0101), False),
  ("other address", speed_baseline(5, False, 0, 0b0010), False),
  ("bad error byte", speed_baseline(3, False, 0, 0b0100), True),
)


async def scn_loopback(rig, slots=LOOP_SLOTS, address=3):
  """Engine 0 transmits and engine 1 decodes the transmitted rail (pad 0 to ui_in[3]); the decoder's words must
  equal those of the reference decoder run on the half periods measured on the pad."""
  code = lct.nrz()
  await rig.owner(0, 0, 0)
  await rig.owner(1, 0, 1)
  await rig.insel(1, 0, 0)
  await lane_setup(rig, 1, code.tx.table, code.outmap, p=1, lsr_t=32, lsb_first=False, crc=(1, 8), pin_a=6, pin_b=7)
  await rig.engine_cfg(1, 1, SHIFTCFG_RX)
  await rig.load(1, dcc_rx_prog(address))
  Loopback(rig)
  await rig.start(1)
  words = []

  async def drain():
    nonlocal words
    words += await rig.rx_drain(1)
  # drain while the transmit scenario runs: wrap rig.cycle, draining only inside long waits because the RTL
  # rig's SPI transactions also step rig.cycle and a drain there would nest one transaction inside another
  orig = rig.cycle

  async def cycle(n=1):
    while n > 30000:
      await orig(30000)
      n -= 30000
      await drain()
    await orig(n)
  rig.cycle = cycle
  res = await scn_tx(rig, slots, tail_us=8500, owners=False)
  rig.cycle = orig
  await drain()
  a = levels_of(rig.trace, 0)
  hp = half_periods(a)
  hp = hp[[h[2] for h in hp].index(1):]
  halves = [d / CLK_PER_US for _, d, _ in hp]
  want = ref_decoder(halves, address)
  assert words == want, ([hex(w) for w in words], [hex(w) for w in want])
  assert await rig.err() == 0
  return {"tx": res, "words": words}
