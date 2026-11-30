#!/usr/bin/env python3
# Writes vectors_<cfg>.txt per configuration. Columns (hex, one line per cycle):
#   rst_n push push_data pop | head full empty level
# Inputs are applied away from the clock edge; expected outputs are the pre-edge values.
import os
import random
import sys

from model import Model

SEED = int(os.environ.get("SEED", "1"))
CONFIGS = [("d2w8", 2, 8), ("d2w32", 2, 32), ("d4w32", 4, 32), ("d4w8", 4, 8)]
RANDOM_CYCLES = 6000
# meta_<cfg>.txt, one decimal per line: cycles, level_0..level_Depth, then per level
# push_only pop_only both idle, then BENCH_NAMED. The bench recounts all of these.
BENCH_NAMED = ["push_full_no_pop", "push_full_with_pop", "pop_empty_no_push",
               "pop_empty_with_push", "reset_nonempty", "reset_full",
               "reset_with_push_nonempty", "wrap_3xDepth"]


class Gen:
  def __init__(self, name, depth, width):
    self.name, self.depth, self.width = name, depth, width
    self.rng = random.Random("%d-%s" % (SEED, name))
    self.m = Model(depth, width)
    self.lines = []
    self.cov = {}
    self.accepted = 0
    self.wrap_hits = 0
    self.random_cycles = 0
    for lv in range(depth + 1):
      self.cov["level_%d" % lv] = 0
      for op in ("push_only", "pop_only", "both", "idle"):
        self.cov["%s_at_%d" % (op, lv)] = 0
    for k in ("push_full_no_pop", "push_full_with_pop", "pop_empty_no_push",
              "pop_empty_with_push", "reset_nonempty", "reset_full",
              "reset_with_push_nonempty", "wrap_3xDepth"):
      self.cov[k] = 0

  def fresh(self):
    while True:
      d = self.rng.getrandbits(self.width)
      if d != 0 and d not in self.m.q:
        return d

  def cyc(self, push=0, pop=0, rst_n=1, data=None):
    if data is None:
      if push and self.rng.random() < 0.8:
        data = self.fresh()
      else:
        data = self.rng.getrandbits(self.width)
    q = self.m.q
    lv = len(q)
    if not rst_n:
      if lv:
        self.cov["reset_nonempty"] += 1
        if push and pop:
          self.cov["reset_with_push_nonempty"] += 1
      if lv == self.depth:
        self.cov["reset_full"] += 1
      self.accepted = 0
    else:
      self.cov["level_%d" % lv] += 1
      visible = True
      if push and lv == self.depth and data in q:
        visible = False
      if push and lv == 0 and data == 0:
        visible = False
      if visible:
        op = ("idle", "pop_only", "push_only", "both")[2 * push + pop]
        self.cov["%s_at_%d" % (op, lv)] += 1
        if lv == self.depth and push:
          self.cov["push_full_with_pop" if pop else "push_full_no_pop"] += 1
        if lv == 0 and pop:
          self.cov["pop_empty_with_push" if push else "pop_empty_no_push"] += 1
      if push and lv < self.depth:
        self.accepted += 1
        if self.accepted == 3 * self.depth:
          self.cov["wrap_3xDepth"] += 1
    out = self.m.step({"rst_n": rst_n, "push": push, "push_data": data, "pop": pop})
    self.lines.append("%x %x %x %x %x %x %x %x" % (
      rst_n, push, data, pop, out["head"], out["full"], out["empty"], out["level"]))

  def reset(self, n=1):
    for _ in range(n):
      self.cyc(rst_n=0, push=self.rng.getrandbits(1), pop=self.rng.getrandbits(1))

  def directed(self):
    D = self.depth
    self.reset(2)
    self.cyc(pop=1)
    self.cyc()
    self.cyc(push=1, pop=1, data=self.fresh())
    self.cyc(pop=1)
    self.cyc(pop=1)
    for _ in range(D):
      self.cyc(push=1)
    self.cyc(push=1)
    self.cyc(push=1, pop=1)
    self.cyc()
    self.cyc(push=1)
    self.cyc(pop=1)
    while self.m.q:
      self.cyc(pop=1)
    self.cyc(push=1)
    self.cyc(push=1, pop=1)
    self.cyc(pop=1)
    for _ in range(5 * D):
      self.cyc(push=1, pop=1)
      self.cyc(push=1)
      self.cyc(pop=1)
    for lv in range(D + 1):
      self.reset()
      for _ in range(lv):
        self.cyc(push=1)
      self.cyc()
      self.cyc(push=1, pop=1)
      self.cyc(push=1)
      self.cyc(pop=1)
      self.reset(1 + lv % 2)
      self.cyc()
    for _ in range(D):
      self.cyc(push=1)
    self.reset()
    self.cyc()

  def randomized(self):
    mixes = [(0.5, 0.5), (0.8, 0.3), (0.3, 0.8), (0.9, 0.9), (0.2, 0.2), (1.0, 0.5), (0.5, 1.0)]
    n = 0
    while n < RANDOM_CYCLES:
      pp, qp = self.rng.choice(mixes)
      for _ in range(self.rng.randint(150, 500)):
        r_p = 0.01 if self.m.q else 0.002
        if self.rng.random() < r_p:
          self.reset(self.rng.randint(1, 2))
        else:
          self.cyc(push=int(self.rng.random() < pp), pop=int(self.rng.random() < qp))
        n += 1
        self.random_cycles += 1


def main():
  print("SEED %d" % SEED)
  gaps = 0
  for i, (name, depth, width) in enumerate(CONFIGS):
    g = Gen(name, depth, width)
    g.directed()
    g.randomized()
    with open("vectors_%s.txt" % name, "w") as f:
      f.write("\n".join(g.lines) + "\n")
    meta = [len(g.lines)]
    meta += [g.cov["level_%d" % lv] for lv in range(depth + 1)]
    for lv in range(depth + 1):
      meta += [g.cov["%s_at_%d" % (op, lv)] for op in ("push_only", "pop_only", "both", "idle")]
    meta += [g.cov[k] for k in BENCH_NAMED]
    with open("meta_%s.txt" % name, "w") as f:
      f.write("\n".join(str(v) for v in meta) + "\n")
    print("CONFIG %s depth %d width %d cycles %d" % (name, depth, width, len(g.lines)))
    g.cov["random_cycles_5000"] = g.random_cycles if g.random_cycles >= 5000 else 0
    for k, v in g.cov.items():
      print("COVER %s.%s %d" % (name, k, v))
      if v == 0:
        gaps += 1
  if gaps:
    print("COVERAGE GAPS %d" % gaps)
    sys.exit(1)


main()
