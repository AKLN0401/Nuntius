# Sign-off results

Result logs behind the numbers in the top-level README and `docs/verification.md`. Local paths are stripped. "Run 11" is the local LibreLane 3.1 run of the current floorplan (resizer setup margin 5.0 ns, CI source-file order).

| Claim | File | Run |
|---|---|---|
| Block benches: 0 mismatches, 0 coverage gaps | `block_benches.txt` | 2026-11-22/23; RTL logic unchanged since (pe_top's bench log predates the rename to Nuntius) |
| Mutation: 741 of 741 behaviour-changing mutants killed | `mutation_block.tsv` (780 mutants: 740 killed, 36 survived, 4 invalid), `mutation_top_survivors.tsv` (block survivors on the top-level bench: 1 more killed, 35 survived; each reviewed in `docs/verification.md`) | 2026-11-23 |
| Formal proofs | `formal.txt` | 2026-11-29 rerun |
| RTL coverage: line 96.1 %, branch 93.6 %, toggle 77.4 % | `coverage.txt` | 2026-11-29 |
| eqy: 551 of 552 partitions proved, 0 disproved | `eqy_run11.log` (eqy ends `DONE (FAIL, rc=2)` because one partition is unproved, not disproved) | run 11 netlist |
| Slow-corner SDF gate-level simulation: 29 of 29 | `sdf_slow_run11.txt` | run 11 netlist, `nom_slow_1p08V_125C` |
| Timing, DRC, LVS, antenna, IR drop | `librelane_run11_metrics.json` | run 11 |

The formal (`blocks/pe_{fifo,host_spi,lane}/formal/run.sh`) and equivalence (`signoff/eqy/run.sh`) scripts run inside LibreLane's Nix shell; set `LIBRELANE` to a LibreLane checkout first.

Formal covers are run as refutations of `assert(!goal)`, so a reached cover reports FAIL with the step at which it was reached; proofs report PASS.
