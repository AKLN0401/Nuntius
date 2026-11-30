"""Text assembler for the Nuntius instruction set (spec.md R14-R15).

Usage: python3 asm.py program.asm      prints one instruction word per line, in hex, with its address

Syntax, one instruction per line:
  [label:] MNEMONIC operand, operand ... [delay=N] [side=S0,S1]
  ; comment to end of line

  SET dst, imm            dst: pins pindirs x y t
  ADD dst, simm           dst: x y
  JMP cond, label         cond: always !x x-- !y y-- x!=y pin !osre to event; pin=N picks the pin for cond pin
  WAIT pol, src, idx [, tmo]   src: pin irq lane; lane idx: event lsr_empty cnt_hit underrun, else a number
  IN src, n               src: pins x y null time
  OUT dst, n              dst: pins pindirs x y null pc
  PUSH [iffull] [noblock] [other]
  PULL [ifempty] [noblock]
  MOV dst, src            src may be written ~src (invert) or ::src (bit-reverse)
  LANE op [, arg]         op: disable tx rx state clrcnt clrevent crcon crcoff clrcrc clrunder
  IRQ op, idx             op: set clear wait

Numbers accept 0x and 0b prefixes. Instruction addresses start at 0.
"""

import re
import sys

import isa
from protocols import Prog


def number(token):
  return int(token, 0)


def split_line(line):
  line = line.split(";")[0].strip()
  m = re.match(r"(\w+):(?!:)", line)
  if not m:
    return None, line
  return m.group(1), line[m.end():].strip()


def assemble(text):
  return parse(text).words()


def parse(text):
  """The program as a Prog, whose labels give the address of each label."""
  prog = Prog()
  for lineno, raw in enumerate(text.splitlines(), 1):
    label, line = split_line(raw)
    if not line and not label:
      continue
    mnemonic, _, rest = line.partition(" ")
    rest = re.sub(r"side=(\d),(\d)", r"side=\1\2", rest)
    args = rest.replace(",", " ").split()
    kw = {}
    positional = []
    for a in args:
      if re.match(r"\w+=", a):
        k, v = a.split("=", 1)
        if k not in ("delay", "side", "pin"):
          raise SystemExit("line %d: unknown keyword %r" % (lineno, k))
        kw[k] = v
      else:
        positional.append(a)
    op = mnemonic.upper()
    a = positional
    try:
      if label:
        prog.label(label)
      if not line:
        continue
      delay = isa.check(number(kw.get("delay", "0")), 0, 31, "delay")
      side = None
      if "side" in kw:
        side = (isa.check(int(kw["side"][0]), 0, 1, "side s0"), isa.check(int(kw["side"][1]), 0, 1, "side s1"))
      common = {"delay": delay, "side": side}
      if op == "SET":
        prog.set(a[0], number(a[1]), **common)
      elif op == "ADD":
        prog.add(a[0], number(a[1]), **common)
      elif op == "JMP":
        prog.jmp(a[0], a[1], pin=number(kw.get("pin", "0")), **common)
      elif op == "WAIT":
        src = a[1]
        idx = isa.LANE_FLAGS[a[2]] if src == "lane" and a[2] in isa.LANE_FLAGS else number(a[2])
        prog.wait(number(a[0]), src, idx, tmo="tmo" in a[3:], **common)
      elif op == "IN":
        prog.in_(a[0], number(a[1]), **common)
      elif op == "OUT":
        prog.out(a[0], number(a[1]), **common)
      elif op == "PUSH":
        prog.push(iffull="iffull" in a, block="noblock" not in a, other="other" in a, **common)
      elif op == "PULL":
        prog.pull(ifempty="ifempty" in a, block="noblock" not in a, **common)
      elif op == "MOV":
        src, mov_op = a[1], "none"
        if src.startswith("~"):
          src, mov_op = src[1:], "invert"
        elif src.startswith("::"):
          src, mov_op = src[2:], "reverse"
        prog.mov(a[0], mov_op, src, **common)
      elif op == "LANE":
        prog.lane(a[0], number(a[1]) if len(a) > 1 else 0, **common)
      elif op == "IRQ":
        prog.irq(a[0], number(a[1]), **common)
      else:
        raise ValueError("unknown mnemonic " + mnemonic)
    except (KeyError, IndexError, ValueError) as e:
      raise SystemExit("line %d: %r: %s %s" % (lineno, raw.strip(), type(e).__name__, e))
  return prog


if __name__ == "__main__":
  for addr, word in enumerate(assemble(open(sys.argv[1]).read())):
    print("%03d: %08x" % (addr, word))
