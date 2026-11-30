# pe_engine: cycle-exact sequencer

## Overview

One of Nuntius's two engines (chip spec `../../spec.md`, R5, R8, R10–R19, R28). It fetches 32-bit instructions from its own 256-word SRAM instruction memory (`pe_imem`, instantiated inside as `u_imem`), executes one instruction per divider tick, and drives its logical output pins, its own TX and RX FIFOs, the other engine's TX FIFO, its lane's control inputs, and the shared IRQ flags. The host reads and writes its registers and instruction memory through word-level ports. Everything outside one engine (FIFOs, lane, crossbar, IRQ storage, error register, timestamp, lane-override merge) lies outside and reaches the engine through the ports below as start-of-cycle values.

The normative instruction semantics are chip spec R10–R19 and R14–R15 (instruction format, opcode table, reserved codes). Where the chip spec is silent, the `Engine` class of the instruction-set simulator `../../sw/iss.py` (methods `cycle`, `tick`, `execute`, `op_*`, `shift_in`, `try_autopull`) and `Chip.write_engine_reg`, `Chip.read_engine_reg`, `Chip.step` (the engine part) define the behaviour; this spec restates only what the block boundary adds.

## Parameters

None (ImemDepth 256 and InstrW 32 are fixed by the macro).

## Interface

| Port | Direction | Width | Description |
|---|---|---|---|
| clk | input | 1 | Clock |
| rst_n | input | 1 | Asynchronous active-low reset |
| **Host register port** (page `0x4000 + 0x100·e`) | | | |
| reg_we | input | 1 | Write `reg_wdata` to the register at `reg_off` this cycle |
| reg_off | input | 8 | Byte offset; bits [1:0] ignored |
| reg_wdata | input | 32 | Write data |
| reg_rdata | output | 32 | Read data for `reg_off`, combinational from stored state (R3) |
| **Host instruction-memory port** | | | |
| imem_we | input | 1 | Write `imem_wdata` to instruction `imem_idx` this cycle |
| imem_re | input | 1 | Read instruction `imem_idx` this cycle |
| imem_idx | input | 8 | Instruction index |
| imem_wdata | input | 32 | Write data |
| imem_rdata | output | 32 | Read data, valid in the cycle after `imem_re` (R4) |
| **Status and errors** (one-cycle pulses unless stated) | | | |
| running | output | 1 | Engine running (flop output, CTRL bit 0) |
| running_end | output | 1 | Value `running` will have at the end of this cycle ignoring host strobes: `running` & ~(stepping & tick) (R10); combinational from flops only. The top level gates LCT, lane-register, and crossbar writes with it |
| err_imem_wr_run | output | 1 | Host instruction write while running |
| err_cfg | output | 1 | `cfg_err` cause (R2) |
| err_illegal | output | 1 | Illegal instruction executed (chip R15) |
| err_bad_div | output | 1 | DIV written with 0 |
| err_fifo_own | output | 1 | Engine FIFO transfer against a lane-owned FIFO (chip R16, R19) |
| err_rx_overflow | output | 1 | Non-blocking PUSH (own) dropped |
| err_tx_overflow | output | 1 | Non-blocking PUSH other dropped |
| **Pins** | | | |
| lin | input | 8 | Synchronized logical input pins |
| out_val | output | 8 | Engine-held logical output values (flops; the lane override is merged outside) |
| out_oe | output | 8 | Engine-held logical output enables (flops) |
| **Own TX FIFO** | | | |
| tx_empty | input | 1 | Start of cycle |
| tx_head | input | 32 | Head word |
| tx_pop | output | 1 | Pop this cycle (PULL or autopull) |
| **Own RX FIFO** | | | |
| rx_full | input | 1 | Start of cycle |
| rx_push | output | 1 | Push `rx_data` this cycle (PUSH own or autopush) |
| rx_data | output | 32 | Word pushed |
| **Other engine's TX FIFO** | | | |
| otx_full | input | 1 | Start of cycle |
| otx_push | output | 1 | Push `otx_data` this cycle (PUSH other accepted; 0 when `otx_full`) |
| otx_data | output | 32 | Word pushed |
| levels | input | 16 | FIFO levels for MOV src 9: {RX1, TX1, RX0, TX0}, 4 bits each |
| **Lane** | | | |
| lane_flags | input | 4 | {underrun, counter hit, LSR empty, event} |
| lane_state | input | 4 | LCT state |
| lane_lsr | input | 32 | LSR |
| lane_crc | input | 32 | CRC register as stored |
| lane_tx_owned | input | 1 | Lane owns the own TX FIFO (TX with attach) |
| lane_rx_owned | input | 1 | Lane owns the own RX FIFO (RX with attach) |
| lane_op_valid | output | 1 | A LANE instruction (op 0–9) executes this cycle |
| lane_op_code | output | 4 | LANE op |
| lane_op_arg | output | 4 | LANE argument (`operand[3:0]`) |
| halt_dis | output | 1 | Host halt disables the lane this cycle (R2) |
| mov_we_lsr | output | 1 | MOV dst 11 this cycle |
| mov_we_crc | output | 1 | MOV dst 7 this cycle |
| mov_we_state | output | 1 | MOV dst 10 this cycle |
| mov_wdata | output | 32 | MOV value after its op (none, invert, bit-reverse) |
| **Shared** | | | |
| irq | input | 8 | IRQ flags, start of cycle |
| irq_set | output | 8 | Flags this engine sets this cycle |
| irq_clr | output | 8 | Flags this engine clears this cycle |
| timestamp | input | 32 | Timestamp, start of cycle |

## Timing contract

- Clock `clk`; reset `rst_n` asynchronous active-low. Reset state: halted, not stepping, no halt pending, PC 0, DIV 1, SHIFTCFG 0, divider counter 0, delay count 0, effects-done 0, X, Y, T, TO 0, OSR 0 with count 32, ISR 0 with count 0, `out_val` and `out_oe` 0. Instruction memory contents are undefined.
- Contract kind: cycle-visible against the ISS `Engine`. One ISS `Engine.cycle` corresponds to one clock cycle with the same start-of-cycle inputs; every output above is compared every cycle except `imem_rdata` (R11) and `rx_data`/`otx_data` (R12); `reg_rdata` is compared at the offset presented that cycle, and PC through a hierarchical reference (Verification notes).
- Host strobe mapping: a host write strobe (`reg_we` or `imem_we`) in cycle w corresponds to an ISS `host_write` applied after cycle w, so its effect is visible from cycle w + 1. A read strobe in cycle r returns state at the start of cycle r.
- Precondition: host strobes (`reg_we`, `imem_we`, `imem_re`) are at least 4 cycles apart, never two in one cycle; behaviour on violation is undefined and the bench asserts the precondition. The SPI host port guarantees at least 64.
- Chip R10's commit cycle c is strobe cycle w + 1: after a run strobe in w the first tick is in w + DIV; after a halt strobe in w, `running` reads 0 from w + 2.
- Compare points: all outputs are sampled just before the clock edge that ends cycle n. Flop outputs (`running`, `out_val`, `out_oe`) equal the ISS state before step n; combinational outputs equal the effects of ISS step n (pops, pushes, IRQ sets and clears, lane ops, errors) for the same start-of-cycle inputs. Errors raised by a host write strobe in w belong to cycle w.

## Functional behaviour

R1. Divider and ticks (chip R10): while running, the divider counter counts cycles; a tick occurs in a cycle whose counter equals DIV − 1 (DIV 0 acts as 1), and the counter then wraps to 0. While halted it does not count. A tick executes per ISS `Engine.tick`: a pending delay tick decrements the delay count; otherwise the instruction at PC executes (chip R14–R19), with side-set and IRQ op 2's set only on its first tick (effects-done flag, chip R18). After the tick of a single step, the engine halts at the end of that cycle (running 0, stepping 0, delay count 0) without disabling the lane.
R2. CTRL write (offset 0x00, `reg_wdata[2:0]`), strobe in cycle w:
  - 0: nothing. Not exactly one bit set, or step (4) while running: `err_cfg` pulses in w, nothing else.
  - Run (1) while halted: running ← 1 and divider counter ← 0 at the end of w. Run while running: nothing.
  - Halt (2) while running: in cycle w + 1 the engine operates normally (it may tick); at the end of w + 1, if it is still running, running ← 0, stepping ← 0, delay count ← 0, and `halt_dis` is 1 in w + 1. If a step completes in w + 1, the halt has no further effect and `halt_dis` stays 0. Halt while halted: nothing.
  - Step (4) while halted: running ← 1, stepping ← 1, divider counter ← 0 at the end of w.
R3. Other register writes, strobe in cycle w, all ignored with `err_cfg` in w while running (any offset other than 0x00, including debug and reserved offsets). While halted: PC (0x04) ← `reg_wdata[7:0]`, effects-done ← 0, delay count ← 0; DIV (0x08) ← `reg_wdata[15:0]`, with `err_bad_div` in w if that is 0; SHIFTCFG (0x0C) ← `reg_wdata & 0x7F7F`; other offsets ignored. Reads: 0x00 {31'b0, running}; 0x04 PC; 0x08 DIV as written; 0x0C SHIFTCFG; 0x20 X; 0x24 Y; 0x28 T; 0x2C OSR; 0x30 ISR; 0x34 {TO at bit 12, OSR count at [11:6], ISR count at [5:0]}; all other offsets 0.
R4. Instruction memory host port: an `imem_we` strobe while running is ignored and pulses `err_imem_wr_run`; while halted it writes the SRAM. An `imem_re` strobe while running makes `imem_rdata` 0 in the next cycle; while halted it reads the SRAM, and `imem_rdata` shows the word in the next cycle.
R5. Fetch (chip R12): whenever an instruction executes (not a delay tick), the SRAM output holds the instruction at PC; there is no extra tick on a taken jump, on starting from halt, or after a single step. To achieve this the SRAM address follows the next-PC value while running, and in the cycle after any host instruction-memory access or PC write the engine reads the SRAM at PC (fetch reload). The SRAM is not accessed while halted except for host accesses and the reload.
R6. Start-of-cycle view: every condition, FIFO decision, and read uses the input ports and the engine's registers as they are at the start of the cycle (ISS `Ctx`). FIFO push and pop outputs assert in the executing tick's cycle with their data; `tx_head` is the word a pop takes. At most one `tx_pop` per tick (chip R16).
R7. Lane outputs: `lane_op_valid` with `lane_op_code` and `lane_op_arg` assert in the cycle a LANE op 0–9 executes; an illegal LANE op (10–15) asserts nothing but `err_illegal`. MOV to dst 7, 10, 11 asserts the matching `mov_we_*` with `mov_wdata`. All are 0 in other cycles. When none is asserted, `lane_op_code`, `lane_op_arg`, and `mov_wdata` are don't-care for the lane but must be 0 (so the bench can compare them).
R8. IRQ outputs: `irq_set` and `irq_clr` carry the IRQ op's index as a one-hot bit in the executing tick's cycle (op 0 set, op 1 clear, op 2 set on its first tick only), 0 otherwise. Reads of IRQ flags (WAIT src 1, IRQ op 2 completion) use the `irq` input.
R9. Error pulses assert in the cycle of their cause and are otherwise 0; several may assert in one cycle.

R10. Host gating (clarify B1): `reg_we`, `imem_we`, and every CTRL decision test `running_end` = `running` & ~(stepping & tick in this cycle). The pending-halt term is omitted because the 4-cycle precondition makes it unobservable. A strobe accepted in w applies after w's tick: for example, a run strobe in the cycle a single step completes leaves the engine running with stepping 0, delay count 0, and divider counter 0, and a PC write in such a cycle overrides the tick's PC update. `imem_re` and `reg_rdata` use start-of-cycle `running`.
R11. `imem_rdata` is compared only in the cycle after an `imem_re`: 0 if `running` was 1 at the strobe, else the stored word. It is don't-care in other cycles; the bench reads only words it has written.
R12. `rx_data` and `otx_data` are don't-care unless `rx_push` or `otx_push` is 1. `lane_op_code` and `lane_op_arg` are 0 unless `lane_op_valid`; `mov_wdata` is 0 unless a `mov_we_*` is asserted (R7).
R13. Reset and SRAM: SRAM `en` is a function of flops only; reset leaves a fetch reload pending (a read at PC 0 during reset is harmless), so the first cycle after reset release reads the SRAM at PC 0 at the latest. Contents survive reset physically but are not relied on: the bench prefills all 256 words before the first run. Every output is a known value whenever no instruction executes, whatever the SRAM output holds (decode results are gated by an execute qualifier).
R14. SRAM port: while running, `en` 1 every cycle with `addr` the next PC and `we` 0 (the macro output always holds the instruction at PC). Otherwise `en` is 1 only for an accepted host access or the reload cycle. A host access has priority over the fetch read in its cycle (possible only in the cycle a single step completes); the dropped fetch read is repaired by the fetch reload in the next cycle (R5).
R15. `halt_dis` and a same-cycle `lane_op_valid` or `mov_we_*` may assert together; the lane ends disabled and the other effects still apply (ISS order: the engine's op, then the halt's disable). A halt landing before a pending single step has ticked (DIV > 1) also disables the lane and clears stepping, because the engine is still running at the end of w + 1.
R16. An illegal code changes no register other than the PC advance, the delay, effects-done, and the side-set, and raises `err_illegal` (no X decrement, autopull, TO clear, or jump).
R17. OUT with autopull against a lane-owned TX FIFO shifts the existing OSR contents, does not clear or reload the OSR, and pulses `err_fifo_own` once in the cycle.

## Corner cases

- Chip spec Corner cases for the engine (WAIT with tmo and T = 0, JMP X-- with X = 0, OUT with n beyond the remaining bits, same-cycle SET/OUT/MOV to a logical pin and side-set).
- Halt during a stall, during delay ticks, and in the same cycle as a tick (R2); halt during IRQ op 2's stall, then run: the set is not repeated (effects-done).
- Step on a stalling instruction: stays in progress with PC unchanged; step on an instruction with delay: the delay ticks are discarded.
- PC write while a stall is in progress: effects-done and delay cleared.
- Autopull and autopush against a lane-owned FIFO: skip, `err_fifo_own`, no stall (chip R16; see also R17).
- PUSH and PULL against an owned FIFO; PUSH other when the other TX FIFO is full, blocking and non-blocking.
- DIV 0 written: `err_bad_div`, acts as 1, reads back 0.
- Every reserved code (chip R15) and opcodes 11–31: `err_illegal`, no-op, delay and side-set applied.

## Verification notes

- Block bench model: the ISS `Engine` class driven by a stub context built each cycle from the bench's random environment inputs (`lin`, `tx_empty`/`tx_head`, `rx_full`, `otx_full`, `levels`, lane status, `irq`, `timestamp`), with stub FIFOs whose `can_pop`/`can_push` reflect those inputs and that record the pop or push for comparison, and a stub `chip.set_err` recording error pulses. Host register and instruction-memory writes go through the ISS `write_engine_reg` logic restated for one engine (or by calling it on a one-engine stub chip).
- Coverage: chip spec Verification notes for the engine — every opcode and every condition, source, destination, and flag variant, every reserved code; every stall kind entered and released; WAIT timeout taken, not taken, and the tie; DIV 1, 2, and 65535 (65535 with a short directed run); delay 0 and 31; halt during a stall and during delay; single-step; IRQ op 2 halt-resume; each FIFO ownership case; every register offset read and written while running and halted.
- Bench notes (clarify D11, D16): the bench varies `reg_off` (aligned) every cycle and compares `reg_rdata` with `read_engine_reg` before the step; PC, debug state, and at every executing tick `u_imem.rdata` == the model's `imem[pc]` are checked through hierarchical references; the model replicates the `Chip.step` halt handling for one engine; the environment never sets both owned bits. Directed: reset then run, `imem_re` while running, `imem_we` at PC, halt then PC write at the minimum spacing, IRQ op 3.
- Random programs: seeded random instruction words (weighted toward legal encodings), random environment, at least 50,000 cycles per seed, with periodic host halt, register reads, PC writes, and run.
- Reset asserted mid-run while running, stalled, and in a delay.
- Simulation uses `-DSIM` and the IHP SRAM model `../../test/sram_model/*.v`; lint uses the black-box stub `../../src/RM_IHPSG13_1P_256x32_c2_bm_bist.v` and `../pe_imem/rtl/pe_imem.sv`.

## Open questions

- Q: JumpPenalty (chip spec Open questions). — proposed default: 0 (bubble-free fetch), with the ISS `Engine` built with `jump_penalty = 0`. The input-to-next-PC-to-SRAM-address path is the synthesis risk that decides it; if 1 is needed, this spec and the bench are revised together before RTL freeze.

## Decisions

- D: Clarify round 1 (2026-11-22). Blocking B1 (host write in the cycle a single step completes) resolved by default: write strobes and CTRL decisions use `running_end`, the value `running` will have at the end of the strobe cycle (start-of-cycle `running` and not a completing single-step tick); read strobes use start-of-cycle `running`. This matches the ISS, which applies a host write after the cycle's step; the strobe's effects apply after that cycle's tick. The designer may review. Defaultables taken as R10–R17 and the Timing contract additions; chip spec R5, R15, R16, the OUT row, and JMP cond 7 amended to match the ISS. — rationale: review proposals, ISS-consistent.
- D: The run-ignored-during-fetch-reload rule of chip R12 is replaced by the precondition that host strobes are at least 4 cycles apart. — rationale: the SPI port cannot issue two word strobes closer than 64 cycles (one byte at SCK high and low of at least 4 clocks), so the rule is unobservable; the reload completes in the cycle after the access, before any later strobe.
- D: The lane-override merge for the pads lies outside the engine. — rationale: MOV src 5 and the debug view read the engine-held values (ISS `self.oes`), and the merge is one mux per pin shared with the crossbar path.
- D: Clarify round 2 (2026-11-22): pass, 7 propagation fixes applied (host access wins the SRAM port in a completing-step cycle; compare exceptions; chip-citation prefixes; reset and `en`; pending-halt term; MOV src 4/5 in the chip spec; lane-port zero rule).
- D: `running_end` is a port (2026-11-22, chip integration). — rationale: the ISS gates LCT, lane, and crossbar host writes on the running state after the cycle's step, like the engine's own writes (R10); the top level needs the same value.
