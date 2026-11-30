"""Mutation check: each mutant of rtl/pe_fifo.sv must make `make sim` report MISMATCHES > 0.

Run from the block directory: python3 mutate.py
"""

import pathlib
import re
import subprocess
import sys

MUTANTS = {
  "push_while_full": ("assign push_ok = push & ~full;", "assign push_ok = push;"),
  "pop_while_empty": ("assign pop_ok  = pop & ~empty;", "assign pop_ok  = pop;"),
  "wr_ptr_off_by_one": ("assign wr_ptr = rd_ptr_q + level_q[PtrW-1:0];",
                        "assign wr_ptr = rd_ptr_q + level_q[PtrW-1:0] + PtrW'(1);"),
  "head_not_gated": ("assign head = empty ? '0 : mem_q[rd_ptr_q];", "assign head = mem_q[rd_ptr_q];"),
  "reset_keeps_level": ("      level_q  <= '0;", "      level_q  <= level_q;"),
  "rd_ptr_stuck": ("assign rd_ptr_d = rd_ptr_q + PtrW'(pop_ok);", "assign rd_ptr_d = rd_ptr_q;"),
  "push_pop_level": ("    if (push_ok & ~pop_ok)      level_d = level_q + LevelW'(1);",
                     "    if (push_ok)                level_d = level_q + LevelW'(1);"),
  "sync_reset": ("  always_ff @(posedge clk or negedge rst_n) begin\n    if (!rst_n) begin\n      rd_ptr_q",
                 "  always_ff @(posedge clk) begin\n    if (!rst_n) begin\n      rd_ptr_q"),
}

src = pathlib.Path("rtl/pe_fifo.sv").read_text()
survivors = []
for name, (old, new) in MUTANTS.items():
  assert src.count(old) == 1, name
  d = pathlib.Path("mutants") / name
  d.mkdir(parents=True, exist_ok=True)
  (d / "pe_fifo.sv").write_text(src.replace(old, new))
  subprocess.run(["make", "RTL=" + str(d), "sim"], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
  m = re.search(r"^MISMATCHES (\d+)$", pathlib.Path("tb/sim.log").read_text(), re.M)
  count = int(m.group(1)) if m else -1
  print("%-20s MISMATCHES %s" % (name, count if count >= 0 else "none (bench did not finish)"))
  if count == 0:
    survivors.append(name)

subprocess.run(["make", "sim"], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
print("SURVIVORS %d %s" % (len(survivors), " ".join(survivors)))
sys.exit(1 if survivors else 0)
