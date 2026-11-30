"""Nuntius instruction set: the single source for encoding and decoding (spec.md R14-R15).

The assembler, the ISS, and the generated documentation import this module; nothing else
defines opcode numbers or field positions.
"""

OP_SHIFT = 27
DELAY_SHIFT = 22
SIDE_SHIFT = 19
OPERAND_MASK = (1 << 19) - 1

OPCODES = {
  "JMP": 0,
  "WAIT": 1,
  "IN": 2,
  "OUT": 3,
  "PUSH": 4,
  "PULL": 5,
  "MOV": 6,
  "SET": 7,
  "ADD": 8,
  "LANE": 9,
  "IRQ": 10,
}
OPNAMES = {v: k for k, v in OPCODES.items()}

JMP_CONDS = {
  "always": 0, "!x": 1, "x--": 2, "!y": 3, "y--": 4, "x!=y": 5,
  "pin": 6, "!osre": 7, "to": 8, "event": 9,
}
WAIT_SRCS = {"pin": 0, "irq": 1, "lane": 2}
LANE_FLAGS = {"event": 0, "lsr_empty": 1, "cnt_hit": 2, "underrun": 3}
IN_SRCS = {"pins": 0, "x": 1, "y": 2, "null": 3, "time": 4}
OUT_DSTS = {"pins": 0, "pindirs": 1, "x": 2, "y": 3, "null": 4, "pc": 5}
MOV_OPS = {"none": 0, "invert": 1, "reverse": 2}
MOV_REGS = {
  "x": 0, "y": 1, "isr": 2, "osr": 3, "pins": 4, "pindirs": 5, "t": 6,
  "crc": 7, "time": 8, "status": 9, "lstate": 10, "lsr": 11,
}
MOV_SRC_ONLY = {8, 9}
SET_DSTS = {"pins": 0, "pindirs": 1, "x": 2, "y": 3, "t": 4}
ADD_DSTS = {"x": 0, "y": 1}
LANE_OPS = {
  "disable": 0, "tx": 1, "rx": 2, "state": 3, "clrcnt": 4, "clrevent": 5,
  "crcon": 6, "crcoff": 7, "clrcrc": 8, "clrunder": 9,
}
IRQ_OPS = {"set": 0, "clear": 1, "wait": 2}


def check(value, lo, hi, name):
  if not lo <= value <= hi:
    raise ValueError("%s %r outside %d..%d" % (name, value, lo, hi))
  return value


def field(word, hi, lo):
  return (word >> lo) & ((1 << (hi - lo + 1)) - 1)


def encode(op, operand, delay=0, side=None):
  """side is None or a pair (s0, s1) for logical side pins 0 and 1."""
  check(delay, 0, 31, "delay")
  assert 0 <= operand <= OPERAND_MASK, operand
  side_bits = 0
  if side is not None:
    s0, s1 = check(side[0], 0, 1, "side s0"), check(side[1], 0, 1, "side s1")
    side_bits = 0b100 | (s1 << 1) | s0
  return (OPCODES[op] << OP_SHIFT) | (delay << DELAY_SHIFT) | (side_bits << SIDE_SHIFT) | operand


def decode(word):
  """Split an instruction word into (opcode number, delay, side bits, operand)."""
  return field(word, 31, 27), field(word, 26, 22), field(word, 21, 19), word & OPERAND_MASK


def jmp(cond, addr, pin=0):
  check(addr, 0, 255, "jump address")
  check(pin, 0, 7, "jmp pin")
  return (pin << 12) | (JMP_CONDS[cond] << 8) | addr


def wait(pol, src, idx, tmo=False):
  check(pol, 0, 1, "wait polarity")
  check(idx, 0, 3 if src == "lane" else 7, "wait idx")
  return (pol << 18) | (WAIT_SRCS[src] << 16) | (idx << 13) | (int(tmo) << 12)


def shift_operand(code, n):
  check(n, 1, 32, "shift count")
  return (code << 16) | (n & 31)


def push(iffull=False, block=True, other=False):
  return (int(iffull) << 18) | (int(block) << 17) | (int(other) << 16)


def pull(ifempty=False, block=True):
  return (int(ifempty) << 18) | (int(block) << 17)


def mov(dst, op, src):
  if MOV_REGS[dst] in MOV_SRC_ONLY:
    raise ValueError("%s is a MOV source only" % dst)
  return (MOV_REGS[dst] << 15) | (MOV_OPS[op] << 13) | (MOV_REGS[src] << 9)


def set_operand(dst, imm):
  check(imm, 0, 0xFFFF, "SET immediate")
  return (SET_DSTS[dst] << 16) | (imm & 0xFFFF)


def add_operand(dst, simm):
  check(simm, -0x8000, 0x7FFF, "ADD immediate")
  return (ADD_DSTS[dst] << 18) | (simm & 0xFFFF)


def lane(op, arg=0):
  check(arg, 0, 15, "lane arg")
  return (LANE_OPS[op] << 15) | arg


def irq(op, idx):
  check(idx, 0, 7, "irq idx")
  return (IRQ_OPS[op] << 17) | idx
