"""M3: certified fault injection. Faulty line-code tables made by minimal mutations of certified clean tables,
the certifier labels (lct.py plus the rule checkers below), and runners that transmit through a faulty table.

A fault is a transmit table (and K) mutated from a clean table; the receive table stays the clean one, so the
certifier compares the faulty transmitter with the receiver a conforming device implements.

Labelling rule (`classify`)
  Certifier properties that can fail: round trip (RT), run-length bound above the clean value (RL),
  liveness (LV). Rule checkers (stuffing bound, mid-bit transition) are independent searches that return the
  input sequence reaching the violation. A fault names one cause:
    - a failed rule checker (RT and RL are then the receiver-visible consequence, not separate causes);
    - otherwise the single failed certifier property, where RT alongside LV or RL is that property's consequence.
  A fault with no failed property ("breaks nothing") or with two causes is rejected.

Placement: the transmit LCT has no free counter when K counts the stuffing run, so "the Nth stuff opportunity" is
placed by extra state bits (a count of stuffs done, at most 8 states, the chip default). Manchester has a free
counter: K selects the bit index. A K change applies to every stuff opportunity and cannot be placed.
"""

import os
import re
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))

import isa  # noqa: E402
import lct  # noqa: E402
import lct_more  # noqa: E402
import protocols as pr  # noqa: E402
import protocols_lane as pl  # noqa: E402
from lct import CNT_CLEAR, CNT_HOLD, CNT_INC, CNT_ONE, SEL_HIT, Code, Side, build  # noqa: E402


# ---- faulty tables -------------------------------------------------------------------------------

def usb_tx_table(kind, n):
  """USB NRZI TX. State = 2 * phase + level. Phases 0..n-1 count stuffs done; at the n-th stuff:
  drop     the stuff is skipped and the data bit is sent in its place (counter restarts at that bit);
  extra    after the stuff, one more 0 (transition) is inserted before the next data bit (phase 2);
  flip     after the stuff, the first data 1 is sent as a transition (a 0) and the level follows it: one decoded bit flips;
  stuff1   the stuff symbol repeats the level (a 1) instead of toggling, at every stuff (no phases).
  Phase 3 is done: clean behaviour."""
  armed, done = 2, 3

  def st(level, ph):
    return 2 * ph + level

  def rule(state, _s2, hit, b):
    level, ph = state & 1, state >> 1
    if kind == "stuff1":
      if hit:
        return level, level, 0, CNT_CLEAR
    elif ph == armed and kind == "extra":
      return st(1 - level, done), 1 - level, 0, CNT_CLEAR
    elif ph == armed and kind == "flip" and b == 0:
      return st(1 - level, armed), 1 - level, 1, CNT_CLEAR
    elif ph == armed and kind == "flip":
      return st(1 - level, done), 1 - level, 1, CNT_INC
    elif hit:
      if ph == n - 1 and kind == "drop":
        if b:
          return st(level, done), level, 1, CNT_ONE
        return st(1 - level, done), 1 - level, 1, CNT_CLEAR
      if ph == n - 1:
        return st(1 - level, armed), 1 - level, 0, CNT_CLEAR
      return st(1 - level, min(ph + 1, done)), 1 - level, 0, CNT_CLEAR
    if b:
      return state, level, 1, CNT_INC
    return st(1 - level, ph), 1 - level, 1, CNT_CLEAR

  return build(8, rule)


def can_tx_table(n):
  """CAN open-drain TX with the n-th stuff dropped: the data bit is sent in its place and the counter restarts.
  State = base[phase] + last bit; the start state stays 2 (the firmware sets it)."""
  start = 2
  base = (0, 4, 6)

  def rule(state, _s2, hit, b):
    if state == start:
      return b, 1 - b, 1, CNT_ONE
    ph = 0 if state < 2 else 1 if 4 <= state < 6 else 2
    last = state - base[ph]

    def st(bit, p):
      return base[p] + bit
    if hit:
      if ph == n - 1:
        return st(b, 2), 1 - b, 1, CNT_ONE
      return st(1 - last, min(ph + 1, 2)), last, 0, CNT_ONE
    if b == last:
      return st(b, ph), 1 - b, 1, CNT_INC
    return st(b, ph), 1 - b, 1, CNT_ONE

  return build(7, rule)


def manchester_tx_table(kind):
  """Manchester TX with the counter selecting the bit (hit when the bit index equals K).
  first_half   the first half of that bit repeats the bit instead of its complement (no mid-bit transition);
  second_half  the second half is the complement of the bit (no mid-bit transition);
  swap         both halves swapped for that bit (a valid cell of the opposite polarity)."""
  def rule(state, _s2, hit, b):
    if state == 0:
      if hit and kind in ("first_half", "swap"):
        return (1 if kind == "first_half" else 2), b, 0, CNT_HOLD
      return 1, 1 - b, 0, CNT_HOLD
    if state == 2:
      return 0, 1 - b, 1, CNT_INC
    if hit and kind == "second_half":
      return 0, 1 - b, 1, CNT_INC
    return 0, b, 1, CNT_INC

  return build(3, rule)


# ---- faults ----------------------------------------------------------------------------------------

class Fault:
  def __init__(self, fid, family, desc, mechanism, placement, clean, tx_table=None, k=None, rules=(), engine=None):
    self.id, self.family, self.desc = fid, family, desc
    self.mechanism, self.placement = mechanism, placement
    self.clean, self.tx_table, self.k = clean, tx_table, k
    self.rules = rules  # names of rule checkers that apply
    self.engine = engine  # engine-level parameters (EOP), no table

  def code(self):
    c = self.clean
    table = c.tx.table if self.tx_table is None else self.tx_table
    k = c.tx.k if self.k is None else self.k
    tx = Side(table, c.tx.start, sel1=c.tx.sels[0], sel2=c.tx.sels[1], k=k, states=c.tx.mask + 1)
    return Code(c.name + ":" + self.id, tx, c.rx, c.outmap, c.symbol_cycles, self.desc)


def manchester_faulty(kind, bit):
  c = lct.manchester()
  tx = Side(manchester_tx_table(kind), 0, sel1=SEL_HIT, k=bit)
  return tx.table, tx.k


def make_catalogue():
  usb, can, man = lct.usb_nrzi(), lct_more.can_stuff_od(), lct.manchester()
  man_bit = 20
  mt = {kind: manchester_tx_table(kind) for kind in ("first_half", "second_half", "swap")}
  man_sel = Side(mt["swap"], 0, sel1=SEL_HIT, k=man_bit)
  man_clean = Code("manchester", Side(man.tx.table, 0, sel1=SEL_HIT, k=man_bit), man.rx, man.outmap,
                   man.symbol_cycles, man.note)
  usb_rule, can_rule, man_rule = "stuff_bound", "stuff_bound", "mid_bit"
  return [
    Fault("usb_drop_stuff", "usb", "drop the 2nd stuff bit", "table: phase counts stuffs", "2nd stuff opportunity",
          usb, usb_tx_table("drop", 2), rules=(usb_rule,)),
    Fault("usb_extra_stuff", "usb", "insert one extra 0 after the 2nd stuff bit", "table: phase counts stuffs",
          "after the 2nd stuff opportunity", usb, usb_tx_table("extra", 2), rules=(usb_rule,)),
    Fault("usb_stuff_after_5", "usb", "stuff after five 1s", "K register 6 -> 5", "every stuff (not placeable)",
          usb, k=5, rules=(usb_rule,)),
    Fault("usb_stuff_after_7", "usb", "stuff after seven 1s", "K register 6 -> 7", "every stuff (not placeable)",
          usb, k=7, rules=(usb_rule,)),
    Fault("usb_flip_symbol", "usb", "invert one line symbol (one decoded bit flips)", "table: phase counts stuffs",
          "first symbol after the 2nd stuff", usb, usb_tx_table("flip", 2), rules=(usb_rule,)),
    Fault("usb_stuff_wrong_value", "usb", "stuff bit is a 1 (no transition)", "table: stuff entry", "every stuff",
          usb, usb_tx_table("stuff1", 0), rules=(usb_rule,)),
    Fault("usb_stuff_k0", "usb", "K = 0: a stuff after every stuff", "K register 6 -> 0", "all", usb, k=0,
          rules=(usb_rule,)),
    Fault("usb_eop_short", "usb", "EOP of one bit time (SE0 40 clocks instead of 80)", "engine: SE0 delay chain",
          "the EOP", usb, engine={"se0": 40}),
    Fault("usb_eop_long", "usb", "EOP of three bit times (SE0 120 clocks)", "engine: SE0 delay chain", "the EOP",
          usb, engine={"se0": 120}),
    Fault("can_drop_stuff", "can", "drop the 2nd stuff bit", "table: phase counts stuffs", "2nd stuff opportunity",
          can, can_tx_table(2), rules=(can_rule,)),
    Fault("can_stuff_after_4", "can", "stuff after four equal bits", "K register 5 -> 4", "every stuff (not placeable)",
          can, k=4, rules=(can_rule,)),
    Fault("can_stuff_after_6", "can", "stuff after six equal bits", "K register 5 -> 6", "every stuff (not placeable)",
          can, k=6, rules=(can_rule,)),
    Fault("man_first_half", "manchester", "flip the first half of bit %d" % man_bit, "table + counter K = bit",
          "bit index K", man_clean, mt["first_half"], rules=(man_rule,)),
    Fault("man_second_half", "manchester", "flip the second half of bit %d" % man_bit, "table + counter K = bit",
          "bit index K", man_clean, mt["second_half"], rules=(man_rule,)),
    Fault("man_swap_polarity", "manchester", "opposite polarity for bit %d" % man_bit, "table + counter K = bit",
          "bit index K", man_clean, mt["swap"], rules=(man_rule,)),
  ]


def candidate_rejects():
  """Mutations that the labelling must reject: one breaks nothing, one has two causes."""
  usb = lct.usb_nrzi()
  dead = list(usb.tx.table)
  dead[lct.index(1, 1, 0, 1)] ^= 0x40  # sel2 = 1 never occurs: sel2 is SEL_ZERO
  def two(state, _s2, hit, b):
    level = state & 1
    if hit:
      return level, level, 0, CNT_CLEAR  # no transition and no data consumed
    return (level, level, 1, CNT_INC) if b else (1 - level, 1 - level, 1, CNT_CLEAR)
  return [
    Fault("usb_unreachable_entry", "usb", "change a table entry that no input reaches", "table", "n/a", usb, dead,
          rules=("stuff_bound",)),
    Fault("usb_k_unchanged", "usb", "K written with the clean value", "K register 6 -> 6", "n/a", usb, k=6,
          rules=("stuff_bound",)),
    Fault("usb_wrong_stuff_k0", "usb", "K = 0 and the stuff has no transition", "table + K register", "all", usb,
          build(2, two), k=0, rules=("stuff_bound",)),
  ]


# ---- rule checkers ----------------------------------------------------------------------------------

def _walk(code, visit_key, step_fn, start_ctx):
  """Breadth-first search over TX nodes (state, counter, pending bit) and a context; step_fn(ctx, level, adv)
  returns (new context, violation text or None). Returns the first violation with the input bits that reach it."""
  tx = code.tx
  start = ((tx.start, 0, None), start_ctx)
  parent = {start: None}
  todo = [start]
  head = 0
  while head < len(todo):
    cur = todo[head]
    head += 1
    (s, c, pend), ctx = cur
    for b in ((0, 1) if pend is None else (pend,)):
      n, c2, sym, adv, _, _ = tx.step(s, c, b, tx=True)
      level = code.outmap[sym][0]
      ctx2, bad = step_fn(ctx, level, adv)
      nxt = ((n, c2, None if adv else b), ctx2)
      if bad:
        bits, node = [b] if adv else [], cur
        while parent[node] is not None:
          node, took = parent[node]
          if took is not None:
            bits.append(took)
        return {"ok": False, "detail": bad, "bits": bits[::-1]}
      if nxt not in parent:
        parent[nxt] = (cur, b if adv else None)
        todo.append(nxt)
  return {"ok": True, "detail": "holds"}


def stuff_bound(code, bound):
  """No more than `bound` consecutive equal line symbols."""
  def step(ctx, level, adv):
    last, run = ctx
    run = run + 1 if level == last else 1
    return (level, min(run, bound + 1)), ("%d equal symbols" % run if run > bound else None)
  return _walk(code, None, step, (None, 0))


def mid_bit(code, _bound=None):
  """The two symbols of every Manchester bit differ (first symbol has adv 0, second adv 1)."""
  def step(ctx, level, adv):
    if ctx is not None and level == ctx:
      return None, "bit with no mid-bit transition"
    return (level if adv == 0 else None), None
  return _walk(code, None, step, None)


RULES = {
  "stuff_bound": ("stuffing rule: run of equal symbols at most the standard bound (USB 7.1.9, CAN stuffing)", stuff_bound),
  "mid_bit": ("Manchester: a transition in the middle of every bit", mid_bit),
}


# ---- labelling --------------------------------------------------------------------------------------

def clean_run(fault):
  return lct.run_length(fault.clean).values["run"]


def label(fault):
  code, clean = fault.code(), fault.clean
  rt, rl, lv = lct.round_trip(code), lct.run_length(code), lct.liveness(code)
  clean_rl, clean_lv = lct.run_length(clean), lct.liveness(clean)
  bound = clean_rl.values["run"]
  fails = []
  if not rt.ok:
    fails.append("round_trip")
  new_run = rl.values["run"] if rl.ok else None
  if not rl.ok or new_run > bound:
    fails.append("run_length")
  if not lv.ok:
    fails.append("liveness")
  rules = []
  for name in fault.rules:
    text, fn = RULES[name]
    r = fn(code, bound)
    if not r["ok"]:
      rules.append((name, text, r))
  causes = [r[0] for r in rules]
  if "liveness" in fails:
    causes.append("liveness")
  if "run_length" in fails and not rules:
    causes.append("run_length")
  if not causes and fails:
    causes = ["round_trip"]
  accepted = len(fails) + len(rules) > 0 and len(causes) == 1
  out = {"id": fault.id, "fails": fails, "run": new_run, "clean_run": bound, "rules": rules, "causes": causes,
         "accepted": accepted, "rt": rt, "lv": lv,
         "burst": lv.values.get("burst") if lv.ok else None, "overhead": lv.values.get("overhead") if lv.ok else None,
         "clean_burst": clean_lv.values["burst"], "clean_overhead": clean_lv.values["overhead"]}
  if fault.engine:
    out.update(fails=[], rules=[("eop", "EOP width", {"detail": "SE0 %d clocks" % fault.engine["se0"]})],
               causes=["eop"], accepted=True, run=bound)
  elif accepted:
    out["reason"] = "cause %s" % causes[0]
  elif not fails and not rules:
    out["reason"] = "breaks nothing"
  else:
    out["reason"] = "causes %s" % ", ".join(causes)
  return out


def describe(fault, lab):
  parts = []
  rt = lab["rt"]
  if not rt.ok:
    parts.append("round trip FAILS: %s; (input bit, symbol) trace %s" % (rt.detail, rt.trace))
  else:
    parts.append("round trip holds")
  parts.append("run bound %s (clean %d)" % (lab["run"] if lab["run"] else "unbounded", lab["clean_run"]))
  parts.append("liveness %s" % ("holds; burst %s (clean %s), overhead %s (clean %s)" % (
    lab["burst"], lab["clean_burst"], lab["overhead"], lab["clean_overhead"]) if lab["lv"].ok else "FAILS: " + lab["lv"].detail))
  for _, text, r in lab["rules"]:
    parts.append("RULE %s violated: %s, input bits %s" % (text, r["detail"], r.get("bits")))
  return "; ".join(parts)


# ---- bit-level references -----------------------------------------------------------------------------

def usb_stream(data, k=6):
  """Independent reference: bits LSB first, a 0 after k 1s. Returns (data bits, stuffed bits, stuff positions)."""
  bits = [(b >> i) & 1 for b in data for i in range(8)]
  out, pos, ones = [], [], 0
  for b in bits:
    out.append(b)
    ones = ones + 1 if b else 0
    if ones == k:
      pos.append(len(out))
      out.append(0)
      ones = 0
  return bits, out, pos


def can_stream(bits, k=5):
  out, pos, last, run = [], [], None, 0
  for b in bits:
    out.append(b)
    run = run + 1 if b == last else 1
    last = b
    if run == k:
      pos.append(len(out))
      out.append(1 - b)
      last, run = 1 - b, 1
  return out, pos


# ---- USB runner and decoder ---------------------------------------------------------------------------

PAYLOAD = (0x00, 0xFF, 0xFF, 0x7E, 0x01, 0x80, 0xFC, 0x55)


def usb_packet(payload=PAYLOAD):
  crc = pr.usb_crc16(payload)
  return [0x80, 0xC3] + list(payload) + [crc & 0xFF, crc >> 8]


def usb_tx_prog_eop(p, se0):
  """usb_tx_prog with the SE0 time set: the engine runs at DIV 2, each set instruction holds delay + 1 steps."""
  prog = pr.Prog()
  lsr_empty = isa.LANE_FLAGS["lsr_empty"]

  def load_byte(imm):
    prog.set("x", imm)
    prog.mov("osr", "none", "x")
    prog.mov("lsr", "none", "osr")

  def wait_empty():
    prog.wait(1, "lane", lsr_empty)

  prog.pull()
  prog.out("y", 32)
  prog.add("y", -1)
  load_byte(0x80)
  prog.lane("tx")
  wait_empty()
  load_byte(0xC3)
  wait_empty()
  prog.set("x", 0xFFFF)
  prog.mov("crc", "none", "x")
  prog.lane("crcon")
  prog.label("data").pull()
  for k in range(4):
    prog.mov("lsr", "none", "osr")
    wait_empty()
    if k < 3:
      prog.out("null", 8)
  prog.jmp("y--", "data")
  prog.lane("crcoff")
  prog.mov("osr", "reverse", "crc")
  prog.out("null", 16)
  prog.out("x", 16)
  prog.mov("osr", "invert", "x")
  prog.mov("lsr", "none", "osr")
  wait_empty()
  prog.out("null", 8)
  prog.mov("lsr", "none", "osr")
  wait_empty()
  prog.set("x", 0, delay=p // 2 - 2)
  prog.lane("disable")
  prog.set("pindirs", 0b11)
  steps = se0 // 2 - 1
  while steps > 0:
    chunk = min(steps, 32)
    prog.set("pins", 0b00, delay=chunk - 1)
    steps -= chunk
  prog.set("pins", 0b10, delay=p // 2 - 1)
  prog.set("pindirs", 0)
  prog.label("end").jmp("always", "end")
  return prog.words()


async def usb_run(rig, table, k, payload=PAYLOAD, se0=80, cycles=None):
  """Transmit one DATA0 packet through the given TX table; returns the pad trace."""
  await rig.owner(7, 0, 0)
  await rig.owner(8, 0, 1)
  await pr.lane_setup(rig, 0, table, pr.USB_OUTMAP, p=pr.USB_P, sel1=SEL_HIT, k=k, lsr_t=8, crc=(0x8005, 16))
  await rig.engine_cfg(0, 2)
  await rig.load(0, usb_tx_prog_eop(pr.USB_P, se0))
  words = [int.from_bytes(bytes(payload[i:i + 4]), "little") for i in range(0, len(payload), 4)]
  await rig.tx_put(0, len(payload) // 4)
  for w in words:
    await rig.tx_put(0, w)
  await rig.start(0)
  if cycles is None:
    await rig.run_until(lambda: rig.t > 40 and rig.uio_oe == 0 and any(o for _, _, o in rig.trace),
                        200 * pr.USB_P * (len(payload) + 6))
    await rig.cycle(pr.USB_P * 3 + se0)
  else:
    await rig.cycle(cycles)
  return rig.trace


def usb_analyze(trace, payload=PAYLOAD, p=pr.USB_P):
  """Independent receive of the pad trace. Returns stuff_error (stuffed-bit index) or None, the decoded data bits,
  the decoded bytes, the CRC verdict, and the EOP widths."""
  out = {"stuff_error": None, "bits": None, "data": None, "crc_ok": None, "se0": None, "j": None}
  try:
    data, extra, se0, j = pr.usb_decode(trace, p)
  except AssertionError as e:
    msg = str(e)
    if not msg.startswith("stuff bit missing"):
      out["error"] = msg
      return out
    cycle = int(re.search(r"cycle (\d+)", msg).group(1))
    t0 = next(i for i, (_, o, oe) in enumerate(trace) if (oe & 3) == 3)
    out["stuff_error"] = (cycle - t0 - p // 2) // p - 1  # symbol 0 of the decoder is the idle J before the sync
    return out
  out["data"], out["extra"], out["se0"], out["j"] = data, extra, se0, j
  out["bits"] = [(b >> i) & 1 for b in data for i in range(8)]
  body = data[2:-2]
  crc = pr.usb_crc16(body)
  out["crc_ok"] = len(data) > 4 and data[-2:] == [crc & 0xFF, crc >> 8]
  return out


def usb_sample_symbols(trace, p=pr.USB_P):
  """Pad states sampled mid-bit from the first driven cycle: ('J'|'K'|'SE0', ...) for the first n symbols."""
  t0 = next(i for i, (_, o, oe) in enumerate(trace) if (oe & 3) == 3)
  names = {pr.USB_J: "J", pr.USB_K: "K", pr.USB_SE0: "SE0"}
  out = []
  for k in range(0, 2000):
    i = t0 + k * p + p // 2
    if i >= len(trace) or (trace[i][2] & 3) != 3:
      break
    out.append(names[((trace[i][1] >> 0) & 1, (trace[i][1] >> 1) & 1)])
  return out


# ---- CAN runner and decoder ------------------------------------------------------------------------------

CAN_FRAME = (0x000, (0, 0, 0, 0, 0, 0, 0, 0))


async def can_run(rig, code, frame=CAN_FRAME, extra_bits=40):
  ident, data = frame
  line, _ = pl.can_line_bits(ident, data)
  bus = pl.CanBus(rig, True)
  await rig.owner(7, 0, 0)
  await rig.insel(0, 0, 5)
  await pr.lane_setup(rig, 0, code.tx.table, code.outmap, p=pl.CAN_P, sel1=SEL_HIT, k=code.tx.k, lsr_t=1,
                      crc=(pl.CAN_CRC_POLY, 15))
  await rig.lane_cfg(0, pr.LANE_OUTMAP, pl.CAN_OUTMAP)
  await rig.engine_cfg(0, 2, pl.SHIFTCFG_CAN)
  await rig.load(0, pl.can_tx_prog())
  body = pl.can_body_bits(ident, data)
  await pl.feed(rig, [len(body)] + pl.words_msb_first(body))
  await rig.cycle((len(line) + extra_bits) * pl.CAN_P)
  return rig.trace, bus


def can_analyze(trace, p=pl.CAN_P, pad=0):
  """Independent bit-by-bit receive from the first start of frame. Returns raw bits, the raw index of a stuff
  error or None, and the parsed frame when it completes."""
  def low(i):
    _, out, oe = trace[i]
    return bool((oe >> pad) & 1) and not (out >> pad) & 1
  sof = next(i for i in range(len(trace)) if low(i))
  dec, raw = pl.CanFrameDecoder(), []
  res = {"raw": raw, "stuff_error": None, "frame": None, "sof": sof}
  for k in range(400):
    i = sof + k * p + p // 2
    if i >= len(trace):
      break
    bit = 0 if low(i) else 1
    raw.append(bit)
    event = dec.feed(bit)
    if dec.error:
      res["stuff_error"] = k
      return res
    if event == "delim":
      res["frame"] = dec.frame()
      return res
  return res


# ---- Manchester runner ---------------------------------------------------------------------------------

MAN_P = 6
MAN_PAYLOAD = (0xDE, 0xAD, 0xBE, 0xEF)


def man_frame(payload=MAN_PAYLOAD):
  import zlib
  fcs = zlib.crc32(bytes(payload))
  return [0x55] * 7 + [0xD5] + list(payload) + [(fcs >> (8 * i)) & 0xFF for i in range(4)]


async def manchester_run(rig, table, bit, p=MAN_P):
  frame = man_frame()
  await rig.owner(7, 0, 0)
  await pr.lane_setup(rig, 0, table, lct.manchester().outmap, p=p, sel1=SEL_HIT, k=bit, lsr_t=32, attach=True)
  await rig.engine_cfg(0, 1)
  await rig.load(0, pr.manchester_tx_prog())
  for i in range(0, len(frame), 4):
    await rig.tx_put(0, int.from_bytes(bytes(frame[i:i + 4]), "little"))
  await rig.start(0)
  await rig.run_until(lambda: any(o for _, _, o in rig.trace) and rig.uio_oe == 0, 40 * p * len(frame))
  return rig.trace


def man_analyze(trace, nbits, p=MAN_P):
  """Violation index (bit with no mid-bit transition) or None, and the decoded bits (second half of each cell)."""
  t0 = next(i for i in range(len(trace)) if trace[i][2] & 1)
  bits, bad = [], None
  for n in range(nbits):
    first = (trace[t0 + p * (1 + 2 * n) + p // 2][1]) & 1
    second = (trace[t0 + p * (2 + 2 * n) + p // 2][1]) & 1
    if first == second and bad is None:
      bad = n
    bits.append(second)
  return bad, bits


# ---- waveform signature and sigrok --------------------------------------------------------------------

def signature(trace, mask):
  """Run-length encoding of (out, oe) on the pads in mask, from the first to the last cycle with any pad driven."""
  idx = [i for i, (_, _, oe) in enumerate(trace) if oe & mask]
  runs = []
  for i in range(idx[0], idx[-1] + 1):
    _, out, oe = trace[i]
    s = (out & mask, oe & mask)
    if runs and runs[-1][0] == s:
      runs[-1][1] += 1
    else:
      runs.append([s, 1])
  return [(s, n) for s, n in runs]


def write_vcd(path, trace, channels, scale=(1, 1), tail_ns=5000):
  """VCD of derived channels. channels: name -> function(out, oe) -> 0/1. Timestamps are 20 ns per cycle times
  scale; a dummy channel 'o7' toggles once after the last edge so that a decoder flushes its final item."""
  names = list(channels) + ["o7"]
  last, lines = None, []
  for i, (_, out, oe) in enumerate(trace):
    cur = {n: f(out, oe) for n, f in channels.items()}
    if last is None or cur != last:
      t = i * 20000 * scale[0] // scale[1]
      lines.append("#%d" % t)
      lines += ["%d%s" % (cur[n], n) for n in channels if last is None or cur[n] != last[n]]
      if last is None:
        lines.append("0o7")
      last = cur
  lines.append("#%d" % ((len(trace) * 20000 + tail_ns * 1000) * scale[0] // scale[1]))
  lines.append("1o7")
  with open(path, "w") as f:
    f.write("$timescale 1ps $end\n$scope module tb $end\n")
    for n in names:
      f.write("$var wire 1 %s %s $end\n" % (n, n))
    f.write("$upscope $end\n$enddefinitions $end\n" + "\n".join(lines) + "\n")


USB_CHANNELS = {"dp": lambda out, oe: out & 1 & oe & 1, "dm": lambda out, oe: ((out >> 1) & 1) | (1 - ((oe >> 1) & 1))}
CAN_CHANNELS = {"can": lambda out, oe: 1 - ((oe & 1) & (1 - (out & 1)))}


def sigrok(vcd, decoder, annotations, downsample=1000):
  import subprocess
  args = ["sigrok-cli", "-I", "vcd:downsample=%d" % downsample, "-i", vcd, "-P", decoder, "-A", annotations]
  p = subprocess.run(args, capture_output=True, text=True)
  return [l for l in p.stdout.splitlines() if l.strip()], p.stderr


# ---- running a fault and the verdict of the independent decoders ---------------------------------------------

MASKS = {"usb": 3, "can": 1, "manchester": 1}
MAN_BIT = 20


def by_id(fid):
  return next(f for f in make_catalogue() if f.id == fid)


async def run_fault(rig, fault):
  """Pad trace of the fault on the given rig (fault None: the clean table is not selectable here; use run_clean)."""
  code = fault.code()
  if fault.family == "usb":
    se0 = fault.engine["se0"] if fault.engine else 80
    cycles = 24 * pr.USB_P if fault.id == "usb_stuff_k0" else None
    return await usb_run(rig, code.tx.table, code.tx.k, se0=se0, cycles=cycles)
  if fault.family == "can":
    return (await can_run(rig, code))[0]
  return await manchester_run(rig, code.tx.table, code.tx.k)


async def run_clean(rig, family):
  if family == "usb":
    c = lct.usb_nrzi()
    return await usb_run(rig, c.tx.table, c.tx.k)
  if family == "can":
    return (await can_run(rig, lct_more.can_stuff_od()))[0]
  return await manchester_run(rig, lct.manchester().tx.table, MAN_BIT)


def clean_verdict(family, trace):
  """Assert that the clean table decodes without any violation; returns a short description."""
  if family == "usb":
    a = usb_analyze(trace)
    assert a["stuff_error"] is None and a["crc_ok"] and a["data"] == usb_packet() and a["se0"] == 80, a
    return "packet and CRC16 decode, SE0 80 clocks"
  if family == "can":
    a = can_analyze(trace)
    line, _ = pl.can_line_bits(*CAN_FRAME)
    assert a["stuff_error"] is None and a["frame"]["crc_ok"] and a["raw"] == line, a
    return "frame, stuffing and CRC15 decode"
  frame = man_frame()
  bad, bits = man_analyze(trace, 8 * len(frame))
  assert bad is None and bits == [(b >> j) & 1 for b in frame for j in range(8)]
  return "frame decodes, every bit has a mid-bit transition"


def verdict(fault, trace):
  """Assert that the independent decoder reports the violation the label names, at the named position."""
  fid = fault.id
  if fault.family == "usb":
    bits, _, pos = usb_stream(usb_packet(), 6)
    if fid == "usb_stuff_k0":
      syms = usb_sample_symbols(trace)[1:21]
      assert len(syms) == 20 and all(x != y for x, y in zip(syms, syms[1:])), syms
      return "line toggles every symbol for 20 symbols, no data consumed"
    a = usb_analyze(trace)
    if fid == "usb_drop_stuff":
      assert a["stuff_error"] == pos[1], a
      return "stuff bit missing at symbol %d (2nd stuff of the packet)" % pos[1]
    if fid in ("usb_stuff_after_7", "usb_stuff_wrong_value"):
      assert a["stuff_error"] == pos[0], a
      return "stuff bit missing at symbol %d (1st stuff)" % pos[0]
    if fid == "usb_extra_stuff":
      m = pos[1] - 1
      want = bits[:m] + [0] + bits[m:]
      assert a["bits"] == want[:len(a["bits"])] and not a["crc_ok"], a
      return "extra 0 decoded at data bit %d, CRC16 fails" % m
    if fid == "usb_stuff_after_5":
      want = usb_stream(usb_packet(), 5)[1]
      assert a["bits"] == want[:len(a["bits"])] and not a["crc_ok"], a
      first = next(i for i, (x, y) in enumerate(zip(a["bits"], bits)) if x != y)
      return "extra 0 decoded from data bit %d, CRC16 fails" % first
    if fid == "usb_flip_symbol":
      m = pos[1] - 1
      want = list(bits)
      want[m] ^= 1
      assert a["bits"] == want and not a["crc_ok"], a
      return "data bit %d flipped, CRC16 fails" % m
    assert a["crc_ok"] and a["stuff_error"] is None and not 75 <= a["se0"] <= 90, a
    return "EOP SE0 %d clocks outside 75..90 (2 bit times), data intact" % a["se0"]
  if fault.family == "can":
    line, _ = pl.can_line_bits(*CAN_FRAME)
    _, pos = can_stream(pl.can_body_bits(*CAN_FRAME))
    a = can_analyze(trace)
    if fid == "can_drop_stuff":
      assert a["stuff_error"] == pos[1], a["stuff_error"]
      return "stuff error at bit %d (2nd stuff)" % pos[1]
    if fid == "can_stuff_after_6":
      assert a["stuff_error"] == pos[0], a["stuff_error"]
      return "stuff error at bit %d (1st stuff)" % pos[0]
    assert a["stuff_error"] is None and (a["frame"] is None or not a["frame"]["crc_ok"]), a
    return "no stuff error; frame misparsed, CRC15 fails"
  frame = man_frame()
  ref = [(b >> j) & 1 for b in frame for j in range(8)]
  bad, bits = man_analyze(trace, 8 * len(frame))
  if fid == "man_swap_polarity":
    assert bad is None and [i for i in range(len(ref)) if bits[i] != ref[i]] == [MAN_BIT]
    return "bit %d decoded inverted, all cells valid" % MAN_BIT
  assert bad == MAN_BIT, bad
  return "no mid-bit transition at bit %d" % MAN_BIT
