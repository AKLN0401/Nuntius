"""Vector line format shared by gen_vectors.py and cov_check.py.

Columns (hex, whitespace separated): cfg16 mark <inputs in IN_NAMES order> <outputs in OUT_NAMES order>.
cfg16 is 1 for LctStates 16 and 0 for LctStates 8; mark is a coverage tag (CRC check point) that the DUT never sees.
"""
from model import IN_NAMES, IN_WIDTHS, OUT_NAMES, OUT_WIDTHS

COLS = ["cfg16", "mark"] + IN_NAMES + OUT_NAMES


def fmt(cfg16, mark, i, o):
  vals = [cfg16, mark] + [i[n] for n in IN_NAMES] + [o[n] for n in OUT_NAMES]
  return " ".join("%x" % v for v in vals)


def parse(line):
  toks = line.split()
  assert len(toks) == len(COLS), line
  vals = []
  for t in toks:
    vals.append(int(t.replace("x", "0").replace("z", "0"), 16))
  d = dict(zip(COLS, vals))
  i = dict((n, d[n]) for n in IN_NAMES)
  o = dict((n, d[n]) for n in OUT_NAMES)
  return d["cfg16"], d["mark"], i, o


def _unpack(v, names, widths):
  d = {}
  for n, w in reversed(list(zip(names, widths))):
    d[n] = v & ((1 << w) - 1)
    v >>= w
  return d


def parse_trace(line):
  """Trace line from the bench: cfg16 mark inputs outputs, the last two as concatenated hex."""
  toks = [int(t.lower().replace("x", "0").replace("z", "0"), 16) for t in line.split()]
  cfg16, mark, iv, ov = toks
  return (cfg16, mark, _unpack(iv, IN_NAMES, IN_WIDTHS), _unpack(ov, OUT_NAMES, OUT_WIDTHS))
