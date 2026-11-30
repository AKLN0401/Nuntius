"""Disassembler for the Nuntius instruction set: the inverse of asm.py.

Usage: python3 disasm.py words.txt     one hex instruction word per line (asm.py output is accepted)

render(words, names) returns assembler text; names maps an address to a label name, and every
other jump target gets the label L<addr>.
"""

import sys

import isa


def inverse(table):
  return {v: k for k, v in table.items()}


JMP_CONDS = inverse(isa.JMP_CONDS)
WAIT_SRCS = inverse(isa.WAIT_SRCS)
LANE_FLAGS = inverse(isa.LANE_FLAGS)
IN_SRCS = inverse(isa.IN_SRCS)
OUT_DSTS = inverse(isa.OUT_DSTS)
MOV_REGS = inverse(isa.MOV_REGS)
SET_DSTS = inverse(isa.SET_DSTS)
ADD_DSTS = inverse(isa.ADD_DSTS)
LANE_OPS = inverse(isa.LANE_OPS)
IRQ_OPS = inverse(isa.IRQ_OPS)


def shift_count(operand):
  n = operand & 31
  return 32 if n == 0 else n


def operands(op, x, label_of):
  f = isa.field
  if op == "JMP":
    text = "%s, %s" % (JMP_CONDS[f(x, 11, 8)], label_of(f(x, 7, 0)))
    if f(x, 14, 12):
      text += " pin=%d" % f(x, 14, 12)
    return text
  if op == "WAIT":
    src = WAIT_SRCS[f(x, 17, 16)]
    idx = f(x, 15, 13)
    text = "%d, %s, %s" % (f(x, 18, 18), src, LANE_FLAGS[idx] if src == "lane" else idx)
    return text + (", tmo" if f(x, 12, 12) else "")
  if op == "IN":
    return "%s, %d" % (IN_SRCS[f(x, 18, 16)], shift_count(x))
  if op == "OUT":
    return "%s, %d" % (OUT_DSTS[f(x, 18, 16)], shift_count(x))
  if op == "PUSH":
    return " ".join(k for k, on in [("iffull", f(x, 18, 18)), ("noblock", not f(x, 17, 17)), ("other", f(x, 16, 16))] if on)
  if op == "PULL":
    return " ".join(k for k, on in [("ifempty", f(x, 18, 18)), ("noblock", not f(x, 17, 17))] if on)
  if op == "MOV":
    prefix = {0: "", 1: "~", 2: "::"}[f(x, 14, 13)]
    return "%s, %s%s" % (MOV_REGS[f(x, 18, 15)], prefix, MOV_REGS[f(x, 12, 9)])
  if op == "SET":
    return "%s, %d" % (SET_DSTS[f(x, 18, 16)], f(x, 15, 0))
  if op == "ADD":
    imm = f(x, 15, 0)
    return "%s, %d" % (ADD_DSTS[f(x, 18, 18)], imm - 0x10000 if imm & 0x8000 else imm)
  if op == "LANE":
    name, arg = LANE_OPS[f(x, 18, 15)], f(x, 3, 0)
    return "%s, %d" % (name, arg) if name == "state" or arg else name
  if op == "IRQ":
    return "%s, %d" % (IRQ_OPS[f(x, 18, 17)], f(x, 2, 0))
  raise ValueError(op)


def render(words, names=None):
  names = dict(names or {})
  for word in words:
    opnum, _, _, x = isa.decode(word)
    if isa.OPNAMES[opnum] == "JMP":
      names.setdefault(x & 0xFF, "L%d" % (x & 0xFF))

  lines = []
  for addr, word in enumerate(words):
    opnum, delay, side, x = isa.decode(word)
    op = isa.OPNAMES[opnum]
    text = op + " " + operands(op, x, lambda a: names[a])
    text = text.rstrip()
    if delay:
      text += " delay=%d" % delay
    if side & 0b100:
      text += " side=%d,%d" % (side & 1, (side >> 1) & 1)
    label = names.get(addr)
    lines.append(("%s: " % label if label else "  ") + text)
  return "\n".join(lines) + "\n"


if __name__ == "__main__":
  words = []
  for line in open(sys.argv[1]):
    line = line.split(";")[0].strip()
    if line:
      words.append(int(line.split()[-1], 16))
  sys.stdout.write(render(words))
