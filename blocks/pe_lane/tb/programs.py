"""Protocol-like LCT programs and CRC known-answer data shared by test_model.py and gen_vectors.py.

A program is a dict: lctcfg, outmap, table {index: entry}, init_state.
Pin A is logical pin 0, pin B is logical pin 1. OUTMAP symbol 0 drives A low, symbol 1 drives A high
(output enabled, B low).
"""


def ent(ns, out, adv, cnt, ev):
  return (ns << 6) | (out << 4) | (adv << 3) | (cnt << 1) | ev


def idx(state, sel2, sel1, sel0):
  return (state << 3) | (sel2 << 2) | (sel1 << 1) | sel0


OUTMAP_LINE = 4 | (5 << 3)


def lctcfg(src1=0, src2=0, k=0, a=0, b=1):
  return a | (b << 4) | (src1 << 8) | (src2 << 10) | (k << 16)


def uart_tx():
  # sel1 = LSR empty, sel2 = counter hit; counter counts 8 data bits (K = 7)
  t = {}
  for hit in (0, 1):
    for sel0 in (0, 1):
      t[idx(0, hit, 0, sel0)] = ent(2, 0, 0, 0, 0)
      t[idx(0, hit, 1, sel0)] = ent(0, 1, 0, 0, 0)
      t[idx(2, hit, 0, sel0)] = (ent(2, sel0, 1, 1, 0) if hit == 0 else ent(3, sel0, 1, 2, 0))
      t[idx(2, hit, 1, sel0)] = ent(0, 1, 0, 0, 0)
      for emp in (0, 1):
        t[idx(3, hit, emp, sel0)] = ent(0, 1, 0, 0, 0)
  return {"lctcfg": lctcfg(3, 2, 7), "outmap": OUTMAP_LINE, "table": t, "init_state": 0}


def uart_rx():
  # sel2 = counter hit; start bit is sampled low, 8 data bits, stop bit high else event
  t = {}
  for hit in (0, 1):
    for sel0 in (0, 1):
      t[idx(0, hit, 0, sel0)] = ent(0, 0, 0, 0, 0) if sel0 else ent(1, 0, 0, 0, 0)
      t[idx(1, hit, 0, sel0)] = (ent(1, sel0, 1, 1, 0) if hit == 0 else ent(2, sel0, 1, 2, 0))
      t[idx(2, hit, 0, sel0)] = ent(0, 0, 0, 0, 0) if sel0 else ent(0, 0, 0, 0, 1)
  return {"lctcfg": lctcfg(0, 2, 7), "outmap": OUTMAP_LINE, "table": t, "init_state": 0}


def nrzi_states(limit):
  return 2 * (limit + 1)


def nrzi_tx(limit):
  t = {}
  for ones in range(limit + 1):
    for lvl in (0, 1):
      s = ones * 2 + lvl
      for sel0 in (0, 1):
        t[idx(s, 0, 1, sel0)] = ent(s, lvl, 0, 0, 0)
        if ones == limit:
          t[idx(s, 0, 0, sel0)] = ent(1 - lvl, 1 - lvl, 0, 0, 0)
        elif sel0:
          t[idx(s, 0, 0, sel0)] = ent((ones + 1) * 2 + lvl, lvl, 1, 0, 0)
        else:
          t[idx(s, 0, 0, sel0)] = ent(1 - lvl, 1 - lvl, 1, 0, 0)
  return {"lctcfg": lctcfg(3, 0, 0), "outmap": OUTMAP_LINE, "table": t, "init_state": 1}


def nrzi_rx(limit):
  t = {}
  for ones in range(limit + 1):
    for lvl in (0, 1):
      s = ones * 2 + lvl
      for sel0 in (0, 1):
        bit = int(sel0 == lvl)
        if ones == limit:
          t[idx(s, 0, 0, sel0)] = ent(sel0, 0, 0, 0, bit)
        elif bit:
          t[idx(s, 0, 0, sel0)] = ent((ones + 1) * 2 + sel0, 1, 1, 0, 0)
        else:
          t[idx(s, 0, 0, sel0)] = ent(sel0, 0, 1, 0, 0)
  return {"lctcfg": lctcfg(0, 0, 0), "outmap": OUTMAP_LINE, "table": t, "init_state": 1}


def manchester_tx():
  t = {}
  for sel0 in (0, 1):
    t[idx(0, 0, 1, sel0)] = ent(0, 1, 0, 0, 0)
    t[idx(0, 0, 0, sel0)] = ent(1, 1 - sel0, 0, 0, 0)
    t[idx(1, 0, 0, sel0)] = ent(0, sel0, 1, 0, 0)
    t[idx(1, 0, 1, sel0)] = ent(0, 1, 0, 0, 0)
  return {"lctcfg": lctcfg(3, 0, 0), "outmap": OUTMAP_LINE, "table": t, "init_state": 0}


def manchester_rx():
  t = {idx(0, 0, 0, 0): ent(0, 0, 1, 0, 0), idx(0, 0, 0, 1): ent(0, 1, 1, 0, 0)}
  return {"lctcfg": lctcfg(0, 0, 0), "outmap": OUTMAP_LINE, "table": t, "init_state": 0}


def crc_stream_rx():
  # state 0, every step shifts pin A into the LSR (and the CRC when feed is on)
  t = {idx(0, 0, 0, 0): ent(0, 0, 1, 0, 0), idx(0, 0, 0, 1): ent(0, 1, 1, 0, 0)}
  return {"lctcfg": lctcfg(0, 0, 0), "outmap": OUTMAP_LINE, "table": t, "init_state": 0}


def crc_stream_tx():
  # every tick shifts one LSR bit out and drives it
  t = {idx(0, 0, 0, 0): ent(0, 0, 1, 0, 0), idx(0, 0, 0, 1): ent(0, 1, 1, 0, 0)}
  return {"lctcfg": lctcfg(0, 0, 0), "outmap": OUTMAP_LINE, "table": t, "init_state": 0}


def reflect(v, w):
  r = 0
  for k in range(w):
    if (v >> k) & 1:
      r |= 1 << (w - 1 - k)
  return r


# name, W, poly, init, refin, refout, xorout, check value for "123456789"
KAT = [
    ("crc5_usb", 5, 0x05, 0x1F, True, True, 0x1F, 0x19),
    ("crc15_can", 15, 0x4599, 0x0000, False, False, 0x0000, 0x059E),
    ("crc16_usb", 16, 0x8005, 0xFFFF, True, True, 0xFFFF, 0xB4C8),
    ("crc32_eth", 32, 0x04C11DB7, 0xFFFFFFFF, True, True, 0xFFFFFFFF, 0xCBF43926),
]


def kat_bits(case):
  _, w, poly, init, refin, refout, xorout, check = case
  bits = []
  for byte in b"123456789":
    for k in range(8):
      bits.append((byte >> k) & 1 if refin else (byte >> (7 - k)) & 1)
  return bits


def kat_final(case, raw):
  _, w, poly, init, refin, refout, xorout, check = case
  v = reflect(raw, w) if refout else raw
  return v ^ xorout


def kat_reference(case):
  """Independent bitwise reference, used only to validate the table of check values."""
  _, w, poly, init, refin, refout, xorout, check = case
  mask = (1 << w) - 1
  crc = init
  for byte in b"123456789":
    if refin:
      byte = reflect(byte, 8)
    for k in range(7, -1, -1):
      fb = ((byte >> k) & 1) ^ ((crc >> (w - 1)) & 1)
      crc = (crc << 1) & mask
      if fb:
        crc ^= poly
  if refout:
    crc = reflect(crc, w)
  return crc ^ xorout
