# pe_imem: instruction memory wrapper

## Overview

Wraps one `RM_IHPSG13_1P_256x32_c2_bm_bist` SRAM macro (256 words × 32 bits) as an engine's instruction memory (chip spec R12). It ties off the macro's built-in self-test (BIST) port, the bit mask, and the delay select, and presents a plain synchronous single-port memory. Synthesis maps the macro as a black box (`src/RM_IHPSG13_1P_256x32_c2_bm_bist.v`, skipped when `SIM` is defined); simulation uses the IHP behavioural model in `JANESTREET/test/sram_model/`.

## Parameters

None (the macro fixes depth 256 and width 32).

## Interface

| Port | Direction | Width | Description |
|---|---|---|---|
| clk | input | 1 | Clock |
| en | input | 1 | Access this cycle |
| we | input | 1 | With `en`: write `wdata` to `addr`; without `we`: read `addr` |
| addr | input | 8 | Word address |
| wdata | input | 32 | Write data |
| rdata | output | 32 | Read data register of the macro |

## Timing contract

- Clock `clk`. There is no reset port: the macro has none. `rdata` and the contents are undefined (X in simulation) until written or read.
- Contract kind: cycle-visible, read latency 1. A read (`en` 1, `we` 0) in cycle n shows `mem[addr]` on `rdata` from cycle n+1 until the next read. A write (`en` 1, `we` 1) updates `mem[addr]` at the end of cycle n and leaves `rdata` unchanged. `en` 0 leaves the contents and `rdata` unchanged.

## Functional behaviour

R1. The macro's port A is driven as: `A_CLK = clk`, `A_MEN = en`, `A_WEN = en & we`, `A_REN = en & ~we`, `A_ADDR = addr`, `A_DIN = wdata`, `A_BM` all ones, `A_DLY = 1`, `rdata = A_DOUT`.
R2. BIST inputs are tied inactive: `A_BIST_EN = 0`, and `A_BIST_CLK`, `A_BIST_MEN`, `A_BIST_WEN`, `A_BIST_REN`, `A_BIST_ADDR`, `A_BIST_DIN`, `A_BIST_BM` all 0.
R3. The instance name is `u_sram` (the flow's macro placement refers to it by hierarchical name).

## Corner cases

- Read of a never-written address returns X in simulation.
- Write then read of the same address in consecutive cycles returns the new data.
- `en` 0 for many cycles holds `rdata`.

## Verification notes

- Directed: write every address with a distinct pattern, read all back; read latency exactly 1; `rdata` hold across idle cycles and across writes; back-to-back write-read and read-read of different addresses.
- Seeded random sequences of reads, writes, and idles against a dictionary model, at least 5,000 cycles; unwritten reads expected X (compare with `!==` against an X-filled expectation only for written addresses; skip unwritten).
- Simulation compiles with `-DSIM` and the two model files from `../../test/sram_model/`; lint uses the black box stub with `src` stub file.

## Open questions

## Decisions

- D: Write does not update `rdata` (`A_REN` is low during a write). — rationale: the engine reloads its fetch address after any host access (chip R12), so write-through is not needed and holding `rdata` is the simpler contract.
