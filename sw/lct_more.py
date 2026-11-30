"""More line-code tables: open-drain CAN stuffing and HDLC NRZI with zero insertion and flag detection.
Each is certified with the checks of lct.py (round trip, run length, liveness).

Run: python3 lct_more.py    (exit status 1 if any proof fails)
"""

import sys

import lct
from lct import CNT_CLEAR, CNT_INC, CNT_ONE, SEL_HIT, Code, Side, build


def can_stuff_od():
  """CAN NRZ with stuffing, for an open-drain pad. The line level is the bit (1 recessive, released).
  The transmitter emits symbol 1 - bit, so symbol 0 is recessive: a lane's output symbol is 0 after
  reset, so the idle line before the first start-of-frame is recessive. The receiver is lct.can_stuff's."""
  start = 2

  def tx(last, _s2, hit, b):
    if last == start:
      return b, 1 - b, 1, CNT_ONE
    if hit:
      return 1 - last, last, 0, CNT_ONE
    if b == last:
      return b, 1 - b, 1, CNT_INC
    return b, 1 - b, 1, CNT_ONE

  return Code("can_stuff_od", Side(build(3, tx), start, sel1=SEL_HIT, k=5), lct.can_stuff().rx,
              outmap=[(1, 0), (0, 0), (1, 0), (1, 0)], symbol_cycles=60,
              note="CAN 1 Mbit/s open drain, symbol 0 = released; stuff after 5 equal bits, SOF to CRC")


def hdlc_nrzi():
  """HDLC/SDLC: NRZI (0 toggles the line) with a 0 inserted after five 1s. TX state = line level, counter
  counts 1s, K = 5. RX state = line level (0, 1) or level + 2 after a flag or abort. After five 1s, a
  transition is a stuffed 0 (dropped); no transition is the sixth 1 of a flag, reported as the decoded
  bit 1 with the event flag. In a flag state a transition is the flag's final 0 (dropped), and no
  transition is a further 1 (abort or idle), reported again. Flags themselves are not stuffed: the
  firmware clears the counter while it sends them."""
  def tx(level, _s2, hit, b):
    if hit:
      return 1 - level, 1 - level, 0, CNT_CLEAR
    if b == 1:
      return level, level, 1, CNT_INC
    return 1 - level, 1 - level, 1, CNT_CLEAR

  def rx(state, _s2, hit, a):
    level, flag = state & 1, state >> 1
    if flag:
      if a != level:
        return a, 0, 0, CNT_CLEAR
      return state, 1, 1, CNT_CLEAR, 1
    if hit:
      if a != level:
        return a, 0, 0, CNT_CLEAR
      return 2 + level, 1, 1, CNT_CLEAR, 1
    if a == level:
      return level, 1, 1, CNT_INC
    return a, 0, 1, CNT_CLEAR

  return Code("hdlc_nrzi", Side(build(2, tx), 0, sel1=SEL_HIT, k=5), Side(build(4, rx), 0, sel1=SEL_HIT, k=5),
              outmap=[(0, 0), (1, 0), (0, 0), (0, 0)], symbol_cycles=60,
              note="HDLC 1 Mbit/s NRZI, stuff after 5 ones; RX reports flag and abort as events")


LIBRARY = [can_stuff_od, hdlc_nrzi]
FLAG = [0, 1, 1, 1, 1, 1, 1, 0]


def nrzi(bits, level):
  out = []
  for b in bits:
    level = level if b else 1 - level
    out.append(level)
  return out


def tx_line(code, data):
  """Line levels the transmitter table produces for data bits, as an NRZI HDLC stream."""
  tx = code.tx
  state, count, levels, i = tx.start, 0, [], 0
  while i < len(data):
    state, count, sym, adv, _, _ = tx.step(state, count, data[i])
    levels.append(code.outmap[sym][0])
    i += adv
  return levels, state, count


def flag_check(max_len=12):
  """Receiver flag semantics for every data prefix up to max_len bits: no event before a flag, the event on
  the flag's sixth 1 (decoded as a bit), the flag's final 0 dropped, then data decodes again. Also an
  abort: a seventh 1 raises the event again."""
  code = hdlc_nrzi()
  rx = code.rx
  checked = 0
  for n in range(max_len + 1):
    for v in range(1 << n):
      data = [(v >> i) & 1 for i in range(n)]
      levels, state, count = tx_line(code, data + FLAG[:1])
      stream = levels + nrzi(FLAG[1:] + [1, 0, 1, 1], levels[-1])
      s, c, events, bits = rx.start, 0, [], []
      for k, a in enumerate(stream):
        s, c, sym, adv, ev, _ = rx.step(s, c, a, tx=False)
        if ev:
          events.append(k)
        if adv:
          bits.append(sym & 1)
      flag_at = len(levels) + 5
      assert events == [flag_at], (data, events)
      assert bits[:n] == data, (data, bits)
      assert bits[n:] == [0, 1, 1, 1, 1, 1, 1, 1, 0, 1, 1], (data, bits)
      checked += 1
  return checked


def main():
  failed = False
  for make in LIBRARY:
    code = make()
    cert = lct.certify(code)
    print(lct.report(code, cert))
    failed |= not (cert["round_trip"].ok and cert["liveness"].ok)
  print("hdlc flag detection: %d data prefixes checked" % flag_check())
  return 1 if failed else 0


if __name__ == "__main__":
  sys.exit(main())
