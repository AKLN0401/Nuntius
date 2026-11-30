# Nuntius: chip-level RTL plan, optimized for PPA (draft 2)

Companion to `spec.md`. Covers partitioning, storage, and the power, performance, and area (PPA) budget at chip level. Each block gets its own plan once its block spec is clarified.

## PPA priorities

Area and physical risk first, then timing, then power.
- Area decides what fits in 8x4 tiles; on CMOS5L, every SRAM macro also costs a power-grid alignment and a routing obstruction, so the macro count is a risk budget as well as an area budget.
- Timing must close at 60 MHz at the slow corner after place and route.
- Power is not a judged criterion at this scale. It gets only the measures that are free or also save area: memory enables and enable-gated registers.

## Measured cell and macro costs (IHP CMOS5L, from the PDK LEF and Liberty files)

| Item | Area (µm²) | Per bit (µm²) |
|---|---|---|
| `sg13cmos5l_dfrbpq_1` (reset flop) | 49.0 | 49.0 |
| `sg13cmos5l_mux2_1` / `mux4_1` | 18.1 / 38.1 | — |
| Flop-based memory bit (flop, write mux, share of read mux) | — | about 80 (estimate) |
| `RM_IHPSG13_1P_256x32_c2_bm_bist` | 416.64 × 118.78 = 49,490 | 6.0 |
| `RM_IHPSG13_1P_64x16_c2` | 236.8 × 64.36 = 15,240 | 14.9 |

- `RM_IHPSG13_1P_256x32_c2_bm_bist` slow corner (1.08 V, 125 °C): clock-to-output about 5.1 ns; address setup below 0 ns.
- Die: 1724.16 × 710.64 µm = 1.225 mm² (`tech/ihp-sg13cmos5l/tile_sizes.yaml` in TinyTapeout/tt-support-tools).
- Sources: `sg13cmos5l_stdcell.lef`; `sg13g2_sram/lef` and `lib` (the CMOS5L SRAM directory links to them).

## CMOS5L SRAM constraints (from Ken Pettit's walkthrough and the TT CMOS5L SRAM example)

- The tile's power grid is a single layer of vertical Metal4 stripes. The macro's supply pins (`VDD!`, `VDDARRAY!`, `VSS!`) are vertical Metal4 columns, so a macro is powered only if grid stripes land exactly on its columns; otherwise it floats. Working designs use a custom LibreLane step (`Project.ExtendPowerStripes`) or a custom `pdn_cfg.tcl`, plus `PDN_MACRO_CONNECTIONS`, fixed macro placement, and pitch-matched `FP_PDN_*` values.
- The tile routes on Metal2–Metal4 only, so no signal crosses a macro.
- The approach is unproven in silicon; the TT example calls it experimental.
- References:
  - https://github.com/kdp1965/ihp-um-janestreet-prism/blob/main/site/ihp_sram_macro.html (walkthrough);
  - https://github.com/ttcodebot/ttihp-cmos5l-sram-example (example with the custom step).

## Storage plan (decided 2026-11-21: two macros)

| Storage | Bits | Implementation | Area (µm²) |
|---|---|---|---|
| Instruction memory, 2 engines × 256 × 32 | 16,384 | one `RM_IHPSG13_1P_256x32_c2_bm_bist` per engine | 99,000 |
| LCT tables, 2 lanes × 128 entries × 10 bits | 2,560 | flops | 205,000 |
| FIFOs, 2 engines × 2 directions × 4 × 32 | 1,024 | flops (simultaneous read and write) | 82,000 |
| Architectural and configuration registers | about 1,000 | flops | 49,000 |

- Two macros instead of six: half the power alignments and routing obstructions. Program memory grows to 256 instructions of 32 bits per engine, eight times PIO's 32 shared instructions, for about 8,000 µm² more than four 64x16 macros.
- LCT tables in flops have no read latency, so a step completes in the cycle of its tick and the timer period may be 1.
- LCT entries stay 10 bits (designer decision 2026-11-21): counter hold and an explicit event bit are worth about 41,000 µm² (3 % of the die).
- Each lane has its own 32-bit shift register attached to the FIFOs (about 80 flops per lane), so engine and lane never share OSR or ISR.
- Macro BIST ports are tied off (`A_BIST_EN = 0`); the byte mask `A_BM` is tied to all ones.

## Area budget

| Block | Area (µm², est.) | Basis |
|---|---|---|
| SRAM macros (2) | 99,000 | measured macro size |
| LCT tables (flops) | 205,000 | 2,560 bits at about 80 µm² |
| Engines, logic and registers (2) | 70,000 | about 230 flops each plus decode, condition, and shift logic |
| Lanes, logic and registers (2) | 48,000 | about 250 flops each (LSR 38, CRC 32 + polynomial 32, timer 48, LCT control) |
| FIFOs | 82,000 | flops |
| Crossbar | 20,000 | about 200 configuration flops plus pad muxes |
| Host interface, timestamp, synchronizers | 20,000 | about 150 flops |
| Total | about 544,000 | about 44 % of the 1.225 mm² die |

- Standard cells (about 445,000 µm²) at the template's 60 % placement density need about 740,000 µm²; with the macros and their halos the design uses about 69 % of the die area.
- Gate: total at most 50 % of the die after synthesis.
- Cut order if over budget: LCT states 16 → 8 (−102,000 µm²); FIFO depth 4 → 2 (−41,000 µm²); second lane removed.

## Floorplan notes

- Each 256x32 macro is 416.64 µm wide by 118.78 µm high. Place both along the bottom edge, away from the TT pins on the top edge, with each engine's fetch and decode logic directly above its macro.
- Macro x positions are chosen so that the Metal4 grid pitch lands on the macro's supply columns; the custom PDN step handles stripes that need extending.
- `FP_MACRO_HORIZONTAL_HALO` about 2 µm, and `ROUTING_OBSTRUCTIONS` over each macro on Metal2–Metal4, as in the walkthrough.

## Timing plan (60 MHz, 16.67 ns)

Critical paths and their budgets at the slow corner:

| Path | Budget |
|---|---|
| Instruction SRAM clock-to-output (5.1 ns) → decode → condition evaluation → next-PC mux → SRAM address (setup below 0 ns) | 5.1 + about 8 ns logic, leaving about 3 ns slack |
| LCT table read (flop mux 128:1 × 10) → next-state register, LSR shift enable, and LSR autoload | about 4 ns |
| Crossbar input mux (13:1) → WAIT condition → stall | starts from the synchronizer flop |
| Host SPI | synchronized, slow (SCK ≤ clk/8), not critical |

Fetch without a pipeline bubble:
- The SRAM address port is fed from `pc_d`, so the macro's internal address register acts as the PC register.
- The instruction for `pc_q` appears one cycle later with no branch penalty, which keeps the ISA one instruction per cycle and the static timing model simple.
- While an engine stalls or counts delay cycles, `pc_d = pc_q` and the read enable is low, so the output holds and the macro draws no read power.

Fallback if fetch timing fails:
- Register the instruction word, giving a fixed one-cycle branch penalty.
- The ISA stays deterministic and the ISS models the penalty.
- This is decided by the first synthesis trial, before RTL freeze.

Synthesis target: 13 ns clock period (a 20 % margin over 16.67 ns) for trial runs. The TT `config.json` uses the real 16.67 ns.

## Power measures (only those that also help area or come free)

- SRAM read enable is active only when the PC changes. Halted engines make no fetch accesses; host accesses happen only while halted (non-normative: power is not checked in simulation).
- Configuration registers and LCT tables are enable-gated flops that toggle only on host writes.
- No clock-gating cells: LibreLane does not insert them by default, and the rules forbid gating clocks in block RTL.
- Report: the OpenROAD power estimate from the final run, quoted in the write-up.

## RTL partitioning (files in `src/`, one module per file)

| Module | Contents |
|---|---|
| `tt_um_akln0401_nuntius` | Top: reset synchronizer, pad mapping, instantiation |
| `pe_pkg` | Opcodes, enums, configuration structs |
| `pe_sync2` | Two-flop synchronizer |
| `pe_host_spi` | SPI target, command decoder, address map, status |
| `pe_engine` | Sequencer: fetch from SRAM, decode, X, Y, T, OSR, ISR, divider, delay, side-set |
| `pe_lane` | Bit timer and DPLL, LCT table and step logic, output map, CRC |
| `pe_fifo` | Flop FIFO, parameterized depth |
| `pe_crossbar` | Logical-to-pad mapping |
| `pe_imem` | Wrapper: `RM_IHPSG13_1P_256x32_c2_bm_bist` in synthesis, behavioural model in simulation |

Build order follows the schedule: `pe_sync2`, `pe_fifo`, `pe_host_spi`, `pe_imem`, `pe_engine` (UART, SPI, and I2C from firmware), then `pe_lane`, then `pe_crossbar`.

## Gates before RTL depends on them

1. The designer runs synthesis and the flow locally. Match the LibreLane version of the TT IHP action (3.1.0.dev4, the workspace checkout `../librelane`), or run the flow in GitHub Actions.
2. Put one `RM_IHPSG13_1P_256x32_c2_bm_bist` into the TT template with the custom PDN step and pass precheck before the engine RTL is written around it.
3. Synthesis trial of `pe_engine` plus one `pe_lane` at 13 ns. Measured area replaces the estimates above; fetch-path slack decides between bubble-free fetch and the registered fallback.

## Spec changes this plan requires

Applied in `spec.md` draft 2: `ImemDepth` 256, `InstrW` 32, 10-bit LCT entries in flops, lane shift registers, PUSH to the other engine, timer period P ≥ 1.
