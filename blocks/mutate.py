#!/usr/bin/env python3
"""Mutation testing of the block RTL against the block benches.

Each mutant changes one operator, condition, or constant in one RTL file. It runs against the
bench of the block that owns the file (and, with --top, against the pe_top lockstep bench at the
chip default FifoDepth 4, LctStates 8), reusing vectors generated once from the reference model.

  python3 mutate.py [--blocks pe_fifo,pe_lane] [--max N] [--jobs J] [--top] [--seed S] [--only-ids file]

Results: mutants/results.tsv (id, block, file, line, operator, original, mutant, verdict) and a
summary on stdout. Verdicts: killed (mismatch or bench check failure), timeout, survived, invalid
(does not compile).
"""
import argparse
import os
import random
import re
import shutil
import subprocess
import sys
import time
from multiprocessing import Pool

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(HERE)
BLOCKS = ["pe_sync2", "pe_fifo", "pe_crossbar", "pe_chipregs", "pe_imem", "pe_host_spi",
          "pe_engine", "pe_lane"]
WORK = os.path.join(HERE, "mutants")

# (name, regex on code text, replacement); bracketed text (widths, indices) is never mutated.
BINOPS = [
  ("eq-ne", r"==", "!="),
  ("ne-eq", r"!=", "=="),
  ("land-lor", r"&&", "||"),
  ("lor-land", r"\|\|", "&&"),
  ("and-or", r"(?<![&|~^])&(?![&=])", "|"),
  ("or-and", r"(?<![&|~^])\|(?![|=])", "&"),
  ("add-sub", r"(?<=[\w)\]] )\+(?= [\w('])", "-"),
  ("sub-add", r"(?<=[\w)\]] )-(?= [\w('])", "+"),
  ("lt-le", r"(?<=[\w)\]] )<(?= [\w('])", "<="),
  ("gt-ge", r"(?<=[\w)\]] )>(?= [\w('])", ">="),
  ("ge-gt", r"(?<=[\w)\]] )>=(?= [\w('])", ">"),
  ("b0-b1", r"1'b0", "1'b1"),
  ("b1-b0", r"1'b1", "1'b0"),
  ("fill0-fill1", r"(?<![\w'])'0", "'1"),
  ("fill1-fill0", r"(?<![\w'])'1", "'0"),
]


def code_spans(line):
  """Character ranges of a line that are code outside comments, strings, and [...] brackets."""
  cut = line.find("//")
  text = line if cut < 0 else line[:cut]
  spans, depth, start = [], 0, 0
  for i, ch in enumerate(text):
    if ch == "[":
      if depth == 0:
        spans.append((start, i))
      depth += 1
    elif ch == "]":
      depth -= 1
      if depth == 0:
        start = i + 1
  if depth == 0:
    spans.append((start, len(text)))
  return spans


def skip_line(s):
  t = s.strip()
  return (not t or t.startswith("//") or t.startswith("module") or t.startswith("parameter")
          or t.startswith("localparam") or t.startswith("input") or t.startswith("output")
          or t.startswith("`") or t.startswith("import") or t.startswith("typedef")
          or t.startswith("logic") or t.startswith("for (") or "genvar" in t)


def matching_paren(s, i):
  depth = 0
  for j in range(i, len(s)):
    if s[j] == "(":
      depth += 1
    elif s[j] == ")":
      depth -= 1
      if depth == 0:
        return j
  return -1


def sites(path):
  """All single-point mutations of one file: (line_no, op, col, old, new)."""
  out = []
  in_block_comment = False
  for n, line in enumerate(open(path).read().split("\n"), 1):
    if "/*" in line:
      in_block_comment = True
    if in_block_comment:
      if "*/" in line:
        in_block_comment = False
      continue
    if skip_line(line):
      continue
    for lo, hi in code_spans(line):
      seg = line[lo:hi]
      for name, pat, rep in BINOPS:
        for m in re.finditer(pat, seg):
          if name in ("lt-le", "gt-ge") and seg[m.end():m.end() + 1] == "=":
            continue
          out.append((n, name, lo + m.start(), m.group(0), rep))
      for m in re.finditer(r"\bif \(", seg):
        p = lo + m.end() - 1
        q = matching_paren(line, p)
        if q > 0:
          cond = line[p:q + 1]
          out.append((n, "if-neg", p, cond, "(!" + cond + ")"))
  return out


def apply(path, line_no, col, old, new):
  lines = open(path).read().split("\n")
  s = lines[line_no - 1]
  assert s[col:col + len(old)] == old, (path, line_no, col, old)
  lines[line_no - 1] = s[:col] + new + s[col + len(old):]
  return "\n".join(lines)


def sh(cmd, cwd, timeout):
  try:
    r = subprocess.run(cmd, cwd=cwd, shell=True, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                       timeout=timeout, text=True)
    return r.returncode, r.stdout
  except subprocess.TimeoutExpired:
    return None, ""


def block_commands(bdir):
  """Commands of `make sim` after the vector generation line."""
  out = subprocess.run("make -n sim", cwd=bdir, shell=True, stdout=subprocess.PIPE, text=True).stdout
  cmds = [c for c in out.strip().split("\n") if c.strip()]
  assert "gen_vectors.py" in cmds[0], cmds[0]
  return cmds[1:]


TOP_RUN = ("iverilog -g2012 -DSIM -P'tb_tt_um_akln0401_nuntius.FIFO_DEPTH=4' "
           "-P'tb_tt_um_akln0401_nuntius.LCT_STATES=8' -o tb/sim.vvp -s tb_tt_um_akln0401_nuntius {srcs}"
           " && cd tb && vvp -n sim.vvp +SEED=20261122 > run.log 2>&1;"
           " grep -q '^MISMATCHES 0$' run.log && [ \"$(grep '^CYCLES' run.log | tail -1)\" = \"$(grep '^CYCLES' gen.log | tail -1)\" ]")


def top_srcs(tree):
  bt = os.path.join(tree, "blocks", "pe_top")
  out = subprocess.run("make -n sim", cwd=bt, shell=True, stdout=subprocess.PIPE, text=True).stdout
  m = re.search(r'run_sim\.sh \S+ "([^"]*)"', out)
  return m.group(1)


def setup_tree(i, blocks, top):
  """Worker copy of blocks/ plus the SRAM model and stub, with vectors generated once per bench."""
  tree = os.path.join(WORK, "w%d" % i)
  if os.path.exists(tree):
    shutil.rmtree(tree)
  os.makedirs(os.path.join(tree, "test"))
  os.makedirs(os.path.join(tree, "src"))
  shutil.copytree(os.path.join(HERE), os.path.join(tree, "blocks"),
                  ignore=shutil.ignore_patterns("mutants", "*.vvp", "vectors.txt", "*.log", "dut_trace.txt",
                                                "__pycache__"))
  shutil.copytree(os.path.join(REPO, "test", "sram_model"), os.path.join(tree, "test", "sram_model"))
  shutil.copytree(os.path.join(REPO, "sw"), os.path.join(tree, "sw"),
                  ignore=shutil.ignore_patterns("__pycache__"))
  shutil.copy(os.path.join(REPO, "src", "RM_IHPSG13_1P_256x32_c2_bm_bist.v"), os.path.join(tree, "src"))
  return tree


def baseline(tree, blocks, top):
  """Generate vectors, run the unmutated benches, and record runtimes."""
  info = {}
  for b in blocks:
    bdir = os.path.join(tree, "blocks", b)
    rc, out = sh("make sim", bdir, 3600)
    if rc != 0:
      sys.exit("baseline %s fails:\n%s" % (b, out[-2000:]))
    gen = subprocess.run("cd tb && python3 gen_vectors.py", cwd=bdir, shell=True, stdout=subprocess.PIPE,
                         text=True).stdout
    open(os.path.join(bdir, "tb", "gen_only.log"), "w").write(gen)
    t0 = time.time()
    st, out = run_block(tree, b)
    assert st == "pass", (b, out[-2000:])
    info[b] = time.time() - t0
  if top:
    bt = os.path.join(tree, "blocks", "pe_top")
    rc, out = sh("cd tb && FIFO_DEPTH=4 LCT_STATES=8 python3 gen_vectors.py > gen.log 2>&1", bt, 3600)
    assert rc == 0, out
    t0 = time.time()
    rc, out = sh(TOP_RUN.format(srcs=top_srcs(tree)), bt, 7200)
    assert rc == 0, out
    info["pe_top"] = time.time() - t0
  return info


def run_block(tree, b, timeout=3600):
  """Run the bench commands one at a time. Returns (status, output): status 'pass', 'fail',
  'timeout', or 'invalid' (the iverilog build failed)."""
  bdir = os.path.join(tree, "blocks", b)
  shutil.copy(os.path.join(bdir, "tb", "gen_only.log"), os.path.join(bdir, "tb", "sim.log"))
  log = ""
  for c in block_commands(bdir):
    rc, out = sh("(" + c + ")", bdir, timeout)
    log += out
    if rc is None:
      return "timeout", log
    if rc != 0:
      return ("invalid" if c.lstrip().startswith("iverilog") else "fail"), log
  return "pass", log


def owner(relpath):
  return relpath.split("/")[0]


def worker(args):
  idx, m, tree, times, top = args
  mid, rel, line_no, op, col, old, new = m
  path = os.path.join(tree, "blocks", rel)
  orig = open(path).read()
  mutated = apply(path, line_no, col, old, new)
  open(path, "w").write(mutated)
  b = owner(rel)
  try:
    st, out = run_block(tree, b, timeout=max(60, 5 * times[b]))
    verdict = {"pass": "survived", "fail": "killed", "timeout": "timeout", "invalid": "invalid"}[st]
    top_verdict = ""
    if top and verdict == "survived":
      bt = os.path.join(tree, "blocks", "pe_top")
      rc, out = sh(TOP_RUN.format(srcs=top_srcs(tree)), bt, max(300, 5 * times["pe_top"]))
      top_verdict = "timeout" if rc is None else ("survived" if rc == 0 else "killed")
  finally:
    open(path, "w").write(orig)
  return (mid, b, rel, line_no, op, old, new, verdict, top_verdict)


def main():
  ap = argparse.ArgumentParser()
  ap.add_argument("--blocks", default=",".join(BLOCKS))
  ap.add_argument("--max", type=int, default=0, help="mutants per block, sampled (0 = all)")
  ap.add_argument("--jobs", type=int, default=max(1, (os.cpu_count() or 2) // 2))
  ap.add_argument("--seed", type=int, default=20261123)
  ap.add_argument("--top", action="store_true", help="also run block-bench survivors on the pe_top bench")
  ap.add_argument("--only-ids", help="file with mutant ids to run (one per line)")
  ap.add_argument("--list", action="store_true", help="print the mutants and exit")
  a = ap.parse_args()
  blocks = a.blocks.split(",")
  rng = random.Random(a.seed)

  muts = []
  for b in blocks:
    bm = []
    for f in sorted(os.listdir(os.path.join(HERE, b, "rtl"))):
      if not f.endswith(".sv"):
        continue
      rel = "%s/rtl/%s" % (b, f)
      for (n, op, col, old, new) in sites(os.path.join(HERE, rel)):
        bm.append(("%s:%d:%d:%s" % (rel, n, col, op), rel, n, op, col, old, new))
    if a.max and len(bm) > a.max:
      bm = sorted(rng.sample(bm, a.max))
    muts += bm
  if a.only_ids:
    keep = set(l.strip() for l in open(a.only_ids) if l.strip())
    muts = [m for m in muts if m[0] in keep]
  if a.list:
    for m in muts:
      print("%s\t%s -> %s" % (m[0], m[5], m[6]))
    print("TOTAL", len(muts))
    return

  os.makedirs(WORK, exist_ok=True)
  trees = [setup_tree(i, blocks, a.top) for i in range(a.jobs)]
  print("baseline in %d worker trees" % a.jobs, flush=True)
  times = baseline(trees[0], blocks, a.top)
  for t in trees[1:]:
    for b in blocks + (["pe_top"] if a.top else []):
      src = os.path.join(trees[0], "blocks", b, "tb")
      dst = os.path.join(t, "blocks", b, "tb")
      for f in os.listdir(src):
        if f in ("vectors.txt", "gen_only.log", "gen.log") or f.endswith(".txt"):
          shutil.copy(os.path.join(src, f), os.path.join(dst, f))
  print("baseline seconds:", {k: round(v, 1) for k, v in times.items()}, flush=True)
  print("MUTANTS", len(muts), flush=True)

  results = []
  res_path = os.path.join(WORK, "results.tsv")
  with open(res_path, "w") as fh:
    fh.write("id\tblock\tfile\tline\top\toriginal\tmutant\tverdict\ttop_verdict\n")
    # Each worker owns one tree; mutants are dealt round-robin so trees are never shared.
    batches = [[(i, m, trees[k], times, a.top) for i, m in enumerate(muts) if i % a.jobs == k]
               for k in range(a.jobs)]
    with Pool(a.jobs) as pool:
      for r in pool.imap_unordered(run_batch, batches):
        for row in r:
          results.append(row)
          fh.write("\t".join(str(x) for x in row) + "\n")
          fh.flush()

  print("\nblock           mutants killed timeout survived invalid  score  top-killed")
  for b in blocks:
    rs = [r for r in results if r[1] == b]
    k = sum(r[7] == "killed" for r in rs)
    t = sum(r[7] == "timeout" for r in rs)
    s = sum(r[7] == "survived" for r in rs)
    v = sum(r[7] == "invalid" for r in rs)
    tk = sum(r[8] in ("killed", "timeout") for r in rs)
    valid = k + t + s
    print("%-15s %7d %6d %7d %8d %7d %5.1f%%  %d" % (b, len(rs), k, t, s, v,
                                                    100.0 * (k + t) / valid if valid else 0, tk))
  print("results:", res_path)


def run_batch(batch):
  out = []
  for job in batch:
    r = worker(job)
    print("%s\t%s%s" % (r[0], r[7], ("\t(top: %s)" % r[8]) if r[8] else ""), flush=True)
    out.append(r)
  return out


if __name__ == "__main__":
  main()
