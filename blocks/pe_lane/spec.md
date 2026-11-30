# pe_lane: lane (bit timer, LCT, LSR, CRC)

## Overview

One lane of Nuntius (chip spec R6, R20–R25, R27); the chip has two, one per engine. A lane serializes or deserializes one bit stream on two of its engine's logical pins, A and B. It holds its configuration registers, a 128-entry line-code transducer (LCT) table, a bit timer with RX clock recovery, a 32-bit lane shift register (LSR), a programmable cyclic redundancy check (CRC) register, and an optional attachment to its engine's TX and RX first-in first-out buffers (FIFOs). In TX, each symbol tick looks up the table with the current LCT state and the next LSR bit, drives a symbol on A and B, and may consume the bit; in RX, each sample strobe looks up the table with pin A and may shift a decoded bit into the LSR. Host-side gating (writes only while the engine is halted), the sticky error register, the output merge with the engine's pin values, and the crossbar lie outside the block.

## Parameters

| Name | Type | Range | Default | Meaning |
|---|---|---|---|---|
| LctStates | int | 8, 16 | 16 | LCT states; any other value is an elaboration error. With 8, `next_state[3]`, `op_arg[3]`, and `mov_wdata[3]` are ignored for the state, and table entries 64–127 are unused |

Derived: `StateW = $clog2(LctStates)`, `TableDepth = 8 * LctStates`.

## Interface

| Port | Direction | Width | Description |
|---|---|---|---|
| clk | input | 1 | Clock |
| rst_n | input | 1 | Asynchronous active-low reset |
| **Host register port** | | | |
| cfg_we | input | 1 | Write `cfg_wdata` to the register at `cfg_off` this cycle |
| cfg_off | input | 8 | Byte offset in the lane register page (R1); bits [1:0] ignored |
| cfg_wdata | input | 32 | Write data |
| cfg_rdata | output | 32 | Read data for `cfg_off` (R2), combinational from `cfg_off` and stored state |
| lane_cfg_set | output | 1 | Accepted write this cycle carries an out-of-range TIMER, SYNC, or CRCW value (R3) |
| cfg_err_set | output | 1 | Accepted LCTCFG write this cycle has pin B equal to pin A (R3) |
| **Host table port** | | | |
| tbl_we | input | 1 | Write `tbl_wdata` to LCT entry `tbl_idx` this cycle |
| tbl_idx | input | 7 | LCT entry index j (0–127) |
| tbl_wdata | input | 10 | Entry data |
| tbl_rdata | output | 10 | Entry `tbl_idx`, combinational; 0 for unused entries and while the lane is enabled (R4) |
| **Engine control** | | | |
| op_valid | input | 1 | A LANE instruction executes this cycle |
| op_code | input | 4 | LANE op (R5) |
| op_arg | input | 4 | LANE op argument (state for op 3) |
| halt_dis | input | 1 | Host halt disables the lane this cycle (R6) |
| mov_we_lsr | input | 1 | MOV writes the LSR this cycle |
| mov_we_crc | input | 1 | MOV writes the CRC this cycle |
| mov_we_state | input | 1 | MOV writes the LCT state this cycle |
| mov_wdata | input | 32 | MOV write data |
| **Engine status** (start-of-cycle values) | | | |
| flags | output | 4 | {underrun, counter hit, LSR empty, event} at bits [3:0] = {3, 2, 1, 0} (R18) |
| lct_state | output | 4 | LCT state, zero-extended |
| lsr | output | 32 | LSR contents |
| crc | output | 32 | CRC register as stored (R15) |
| tx_owned | output | 1 | Lane is in TX with FIFO attach: the lane is the only consumer of the TX FIFO |
| rx_owned | output | 1 | Lane is in RX with FIFO attach: the lane is the only producer into the RX FIFO |
| **Pins** | | | |
| lin | input | 8 | Synchronized logical input pins of the engine |
| drv_mask | output | 8 | Logical pins the lane drives (R7) |
| drv_val | output | 8 | Driven values on the pins in `drv_mask`, 0 elsewhere |
| drv_oe | output | 8 | Driven enables on the pins in `drv_mask`, 0 elsewhere |
| **FIFOs** | | | |
| tx_empty | input | 1 | Own TX FIFO is empty (start of cycle) |
| tx_head | input | 32 | Own TX FIFO head word |
| tx_pop | output | 1 | Pop the TX FIFO this cycle (R16) |
| rx_full | input | 1 | Own RX FIFO is full (start of cycle) |
| rx_push | output | 1 | Push `rx_data` into the RX FIFO this cycle (R17) |
| rx_data | output | 32 | Word pushed |
| rx_overflow | output | 1 | An RX push was dropped this cycle because the FIFO is full (R17) |

## Timing contract

- One clock domain, `clk`. `rst_n` is asserted asynchronously and deasserts synchronously to `clk` (chip reset synchronizer).
- Reset state: mode disabled; TIMER `0x0000_0001` (P 1, S 0); SYNC `0x010` (mode 0, edge 0, SJW 1); LCTCFG 0; OUTMAP 0; CRCPOLY 0; CRCW 1; LSRCFG 0; every table entry 0; LCT state 0; counter 0; event and underrun 0; output symbol 0; LSR 0; LSR count 32; CRC 0; CRC feed off; phase 0; previous pin A 0; resync-done flag 0; first-edge flag 0. `flags` therefore reads 4'b0110 after reset (counter 0 = K 0, count 32 ≥ T 32).
- Contract kind: cycle-visible on every interface. Every write port (host, engine, FIFO) takes effect at the end of the cycle in which it is asserted, so the change is visible from the next cycle. `flags`, `lct_state`, `lsr`, `crc`, `tx_owned`, `rx_owned`, `drv_*`, and `cfg_rdata` (except through `cfg_off`) and `tbl_rdata` (except through `tbl_idx`) are functions of stored state only. `tx_pop`, `rx_push`, `rx_data`, `rx_overflow`, `lane_cfg_set`, and `cfg_err_set` are combinational within the cycle.
- `lin` reaches the step logic, the edge detector, and the enable capture without a register: the values present in a cycle are the ones used in it. The path `lin` → step → attach → `tx_pop`, `rx_push`, `rx_data` is combinational by design.
- A step in cycle c uses the table, registers, CRC-feed flag, and all lane state as of the start of c; same-cycle `tbl_we` and `cfg_we` take effect at the end of c.

## Functional behaviour

### Registers

R1. Register map (`cfg_off`), stored masks, and the decoded value each field supplies:

| Offset | Name | Stored bits | Decoding |
|---|---|---|---|
| 0x00 | TIMER | [31:0] | P = [15:0], 0 decodes as 1. S = [31:16] if it is less than P, else 0 |
| 0x04 | SYNC | [11:0] | mode = [1:0] (0 none, 1 hard, 2 bounded; 3 decodes as 0). edge = [3:2] (0 rising, 1 falling, 2 either; 3 decodes as 0). SJW = [11:4], 0 decodes as 1 |
| 0x08 | LCTCFG | [23:16], [11:8], [6:4], [2:0] | A = [2:0], B = [6:4], sel1 source = [9:8], sel2 source = [11:10] (0: 0, 1: pin B, 2: counter hit, 3: LSR empty), K = [23:16] |
| 0x0C | OUTMAP | [11:0] | Symbol s maps to {oe, B, A} = [3s+2:3s] |
| 0x10 | CRCPOLY | [31:0] | Polynomial without the x^W term |
| 0x14 | CRCW | [5:0] | W = [5:0]; 0 decodes as 1; 33–63 decode as 32 |
| 0x18 | LSRCFG | [6:0] | T = [4:0], 0 decodes as 32. dir = [5] (0 LSB first). attach = [6] |

A write stores `cfg_wdata` masked to the stored bits, without clamping illegal values; unstored bits read 0. Writes to any other offset, including the debug offsets, are ignored and raise no error. Registers may be written while the lane is enabled (the lane keeps running after an engine single-step); the new decoded values apply from the next cycle.

R2. Reads return the stored value for offsets 0x00–0x18, and for the debug offsets: 0x20 LCT state, 0x24 counter, 0x28 flags (as `flags`), 0x2C LSR, 0x30 LSR count, 0x34 CRC, 0x38 phase, each zero-extended. Every other offset reads 0.

R3. Error outputs, asserted in the cycle of an accepted write (`cfg_we` = 1): `lane_cfg_set` for TIMER with [15:0] = 0 or [31:16] ≥ max([15:0], 1); for SYNC with [1:0] = 3, [3:2] = 3, or [11:4] = 0; for CRCW with [5:0] = 0 or [5:0] > 32. `cfg_err_set` for LCTCFG with [2:0] = [6:4]. The value is stored in every case.

R4. LCT table: `TableDepth` entries of 10 bits. `tbl_we` stores `tbl_wdata` into entry `tbl_idx`; all 10 bits are stored and read back. With LctStates = 8, writes to entries 64–127 are ignored and those entries read 0. While the lane is enabled (TX or RX at the start of the cycle), `tbl_rdata` is 0. An entry `j` holds `next_state[9:6] out_sym[5:4] adv[3] cnt_op[2:1] event[0]`.

### Engine control

R5. With `op_valid` = 1, `op_code` selects: 0 disable, 1 enable TX, 2 enable RX, 3 set LCT state to `op_arg` (masked to StateW bits), 4 clear counter, 5 clear event, 6 CRC feed on, 7 CRC feed off, 8 clear CRC, 9 clear underrun. Codes 10–15 do nothing.

R6. `halt_dis` = 1 disables the lane; with a same-cycle enable (op 1 or 2), the disable wins and the enable has no effect at all (no phase restart, no RX count clear). `halt_dis` does not affect ops 0 and 3–9 or MOV writes. Ops 6 and 7 change the CRC-feed flag at the end of the cycle; that cycle's step uses the old flag.

R7. Enable (op 1 or 2, not overridden by `halt_dis`) in cycle c, whether or not the lane is already enabled: from c + 1 the mode is TX or RX, the phase is 0, previous pin A holds `lin[A]` as sampled in c, and the resync-done flag is 0. Enable RX additionally clears the LSR count and sets the first-edge flag. LCT state, counter, flags, CRC, CRC feed, LSR contents, and (for TX) the LSR count are retained. Disable in cycle c makes the lane disabled from c + 1; the step, phase update, edge and resync bookkeeping, and attach of cycle c still take effect (they use the start-of-cycle mode), and the resulting state is retained while disabled.

R8. Pin drive: while the mode is TX, `drv_mask` has bits A and B set and both pins take {oe, B-value, A-value} = OUTMAP[output symbol]: pin A gets the A value, pin B the B value, both get oe. If A = B, the pin takes the B value. In disabled and RX modes, `drv_mask`, `drv_val`, and `drv_oe` are 0. The output symbol is retained across disable.

### Bit timer and resynchronization

R9. The phase is a 16-bit register. While enabled, every cycle it becomes phase + 1, or 0 when phase ≥ P − 1, unless R11 replaces it. A TX tick occurs in each TX cycle whose registered phase is P − 1. An RX strobe occurs in each RX cycle whose registered phase is S; a resync in cycle c affects only the phase seen from c + 1. A phase left at or above P by a TIMER write therefore becomes 0 on the next cycle (or 1 mod P by a resync). No tick or strobe occurs in a cycle that starts disabled; a cycle's step, phase update, and attach use the mode and phase at the start of that cycle.

R10. Edge (RX only): pin A is `lin[A]`; with prev the previous pin A, rising is prev = 0 and pin A = 1, falling is prev = 1 and pin A = 0, either is prev ≠ pin A, chosen by the decoded edge field. In every RX cycle, prev takes the current pin A at the end of the cycle (in the enable cycle, R7).

R11. Resync in an RX cycle with phase φ: taken when an edge is detected, φ ≠ 0, the resync-done flag is 0, and either the decoded mode is not 0 or the first-edge flag is 1. A taken resync sets the next phase to: 1 mod P when the first-edge flag is 1, the mode is 1 (hard), or φ ≥ P; otherwise (bounded) (φ − min(φ, SJW) + 1) mod P when φ < ⌊P/2⌋, else (φ + min(P − φ, SJW) + 1) mod P. A taken resync sets the resync-done flag and clears the first-edge flag. Otherwise, a cycle with φ = P − 1 clears the resync-done flag (a cycle that takes a resync at φ = P − 1 leaves it set). With P = 1 the phase is always 0 and no resync is taken.

### LCT step

R12. A step occurs on each TX tick and each RX strobe, using start-of-cycle state and the current `lin`. Index `j = {state, sel2, sel1, sel0}` with state in bits [6:3] (with LctStates = 8, bit 6 is 0):
- sel0: in TX, 0 if the LSR is empty, else LSR bit 0 when dir = 0 and LSR bit 31 when dir = 1; in RX, pin A (`lin[A]`).
- sel1, sel2: from their source fields: 0 → 0; 1 → `lin[B]`; 2 → counter hit; 3 → LSR empty.

R13. TX step with entry j: if adv = 1 and the LSR is empty (underrun), the output symbol, LSR, count, and CRC are unchanged and the underrun flag sets. Otherwise the output symbol becomes out_sym, and if adv = 1 the LSR shifts one bit out (dir 0: right, zero entering at bit 31; dir 1: left, zero entering at bit 0), the count becomes min(32, count + 1), and if CRC feed is on, sel0 is fed to the CRC (R15).

R14. RX step with entry j: the output symbol is unchanged (out_sym[1] is unused in RX). If adv = 1, bit b = out_sym[0] enters the LSR (dir 0: shift right, b at bit 31; dir 1: shift left, b at bit 0), the count becomes min(32, count + 1), and if CRC feed is on, b is fed to the CRC. If adv = 0, the LSR, count, and CRC are unchanged.

R15. Every step, TX and RX, underrun or not: the state becomes next_state (masked to StateW bits); cnt_op applies to the counter (0 hold, 1 increment saturating at 255, 2 clear, 3 set to 1); event = 1 sets the event flag. CRC feed of bit b, width W: `fb = b ^ crc[W−1]`; `crc ← ((crc << 1) & mask_W) ^ (fb ? CRCPOLY & mask_W : 0)`, mask_W being W ones, with W the decoded CRCW at the start of the cycle. The CRC register is 32 bits; it is read (`crc`, offset 0x34) as stored, so after W is reduced, bits above W stay visible until a feed, clear, or MOV write removes them.

### FIFO attach

R16. TX attach: in each TX cycle with attach = 1, if the count after the step (R13) is ≥ T and `tx_empty` = 0, `tx_pop` = 1, the LSR loads all 32 bits of `tx_head`, and the count becomes 0. With T below 32, the bits not consumed before the LSR is empty stay in the LSR, visible on `lsr`, until the next load.

R17. RX attach: in each RX cycle with attach = 1, if the count after the step (R14) is ≥ T, the LSR value after the step is offered: `rx_push` = 1 and `rx_data` = that value when `rx_full` = 0, otherwise `rx_overflow` = 1 and nothing is pushed; in both cases the LSR and count become 0. `rx_data` is 0 when `rx_push` = 0.

### Status and priority

R18. LSR empty is count = 0 in RX mode and count ≥ T in TX and disabled modes. Counter hit is counter = K. `flags` = {underrun, counter hit, LSR empty, event}. `tx_owned` = TX mode and attach = 1; `rx_owned` = RX mode and attach = 1.

R19. Order of updates within a cycle, each later item overriding earlier ones on the same state: (1) the step (R12–R15) and phase update (R9–R11); (2) FIFO attach (R16, R17); (3) the LANE op and `halt_dis` (R5–R7): set state, clear counter, clear CRC, CRC feed on or off, mode change, and the RX-enable count clear; clear event and clear underrun clear the flag, but a same-cycle step that sets the flag wins; (4) MOV writes, which are final and override the LSR value of a same-cycle attach (the popped or pushed word is still consumed): `mov_we_lsr` loads the LSR with `mov_wdata` and sets the count to 0; `mov_we_crc` loads the CRC with `mov_wdata & mask_W`; `mov_we_state` loads the state with `mov_wdata` masked to StateW bits. The mask_W used is the decoded W at the start of the cycle. `tx_pop`, `rx_push`, `rx_data`, and `rx_overflow` are set by step (2) alone and are unaffected by (3) and (4).

## Corner cases

- Enable TX while TX is enabled: phase restarts at 0; the step of that cycle (if phase was P − 1) still happens.
- Enable RX in the cycle an RX attach push happens: the push happens (step order), and the count clear applies after it.
- `halt_dis` with a same-cycle enable: disable wins, nothing else of the enable applies (R6).
- TX step with adv = 1 and LSR empty: underrun; event bit and next_state and cnt_op still apply (R13, R15).
- TX step with adv = 0 and LSR empty: normal, sel0 = 0.
- Counter at 255 with cnt_op 1: stays 255.
- Clear event and a step with event = 1 in the same cycle: event stays 1. Likewise clear underrun and an underrun step.
- Clear counter or set state with a same-cycle step: the LANE op wins. Clear CRC with a same-cycle CRC feed: CRC is 0. MOV CRC with a same-cycle feed: MOV value.
- MOV LSR in a cycle with an attach load or push: the pop or push still happens; the LSR takes the MOV value and count 0.
- Enable RX with a nonzero LSR and T < 32: the first pushed word contains the LSR bits not shifted out; after any push the LSR is 0.
- Resync edge at phase 0: ignored; at phase P − 1: taken and the done flag stays set until the next cycle with phase P − 1 that takes no resync. A resync whose new phase skips past P − 1 likewise keeps the flag set for the following period; a second edge before then is ignored.
- TIMER written while enabled with the phase at or above the new P: next phase 0, or 1 mod P if a resync is taken (R9, R11); no tick or strobe occurs at that phase unless it equals P − 1 or S.
- CRCW reduced while the CRC holds bits above the new W: they stay visible until a feed shifts them out under the mask (R15).
- RX edge with mode 0 after the first edge: ignored. First edge after RX enable with mode 0: hard sync.
- P = 1: TX ticks every cycle; RX strobes every cycle (S decodes to 0); no resync.
- S ≥ P: strobe at phase 0.
- A = B: B's value drives the pin; `lin[A]` = `lin[B]`.
- CRCW = 40: W is 32. W = 1: one-bit CRC.
- Writes to TIMER, SYNC, or CRCW with illegal fields: stored raw, read back raw, decoded per R1, `lane_cfg_set` asserted.
- LctStates = 8: table writes to 64–127 ignored and read 0; state, op_arg, next_state, and MOV state use 3 bits.
- Reset asserted mid-run in TX and RX with nonzero state, counter, LSR, CRC: everything returns to the reset state, including the table.

## Verification notes

Coverage goals:
- Modes: enable TX and RX from disabled, re-enable while enabled, switch TX ↔ RX, disable, `halt_dis` alone and with a same-cycle enable.
- sel1 and sel2: each of the four sources in each, with the selected value both 0 and 1 at a step.
- cnt_op 0–3 in steps, including increment at 255; counter hit 0 and 1 at a step.
- adv 0 and 1 in TX and RX; underrun step; LSR dir 0 and 1 in TX and RX; count saturation at 32 without attach.
- Event and underrun set, cleared by LANE op, and set-and-clear in the same cycle.
- Each LANE op 0–15 (10–15 no effect) and each MOV write, including each same-cycle priority pair in R19.
- Resync: each mode 0–3 (3 decodes to 0) and each edge 0–3; first-edge hard sync in mode 0; edges at phase 0, P − 1, S, below and above ⌊P/2⌋; SJW limiting and not limiting; a second edge in one period ignored; a resync that skips P − 1; P = 1 and P = 2.
- Configuration written while enabled: TIMER reducing P below the current phase (with and without an edge), CRCW reduced and then raised with a nonzero CRC, LSRCFG T lowered below the count with attach on, LSRCFG dir flipped with data in the LSR, OUTMAP and LCTCFG changes seen on `drv_*` from the next cycle, a SYNC change; `tbl_we` to the entry used by a same-cycle step; `cfg_we` and `tbl_we` together.
- MOV LSR with a same-cycle TX pop and with an RX push; attach with a same-cycle `halt_dis` and op 0; enable RX with stale LSR bits and T < 32.
- Illegal LctStates (outside the simulation bench): a wrapper with LctStates = 12 fails Verilator elaboration.
- TIMER, SYNC, CRCW, LCTCFG writes with legal and illegal values (each `lane_cfg_set` and `cfg_err_set` cause); every register offset read, including reserved offsets.
- FIFO attach on and off in TX and RX: TX load with FIFO empty and non-empty, retried; RX push with FIFO full (overflow) and not full; T = 32 and a T below 32.
- CRC: widths 5, 15, 16, and 32 against the check values of USB CRC5, CAN CRC15, USB CRC16, and Ethernet CRC32 fed through steps (the model applies init, reflection, and final XOR outside the raw register); W = 1; CRCW 33–63.
- OUTMAP: each symbol 0–3 driven; A = B.
- LctStates 8 and 16, including table writes above 63 with 8.
- Reset asserted mid-run in TX and in RX with nonzero state.
- Seeded random stimulus (random table, configuration, ops, MOVs, pins, FIFO status) of at least 20,000 cycles per configuration, seed printed.

## Open questions

## Decisions

- D: The block holds the lane registers and the LCT table; the halted-only write gating, the sticky error register, and the merge of `drv_*` with the engine's pin values lie outside. — rationale: the gating depends on engine state, and the error register is chip-wide.
- D: CRCW 33–63 decodes as W = 32. — rationale: chip spec R6 flags it but gives no substitute; 32 is the register width. The ISS is aligned to match.
- D: The host table read shares the step-read multiplexer and returns 0 while the lane is enabled. — rationale (designer, 2026-11-22): a separate 64:1 × 10 host read multiplexer over the same flops caused top-level routing congestion (chip spec Decisions).
- D: `halt_dis` overrides a same-cycle enable entirely. — rationale: the ISS applies the host halt's disable after the engine's ops in a cycle.
- D: Clarify round 1 (2026-11-22): the three blocking findings were resolved from the ISS (`sw/iss.py` Lane), which the chip RTL must match: the RX strobe uses the registered phase; TX attach loads the whole word; the CRC register is read raw and masked only on feed and MOV write; a resync with φ ≥ P lands at 1 mod P. Defaultable findings taken as proposed, each also matching the ISS. — rationale: the ISS is the chip-level executable contract.
- D: A phase at or above P advances to 0, not (phase + 1) mod P (plan phase, 2026-11-22). — rationale: the remainder needs a 17-by-16-bit divider that does not fit 60 MHz or the area budget; the rule is identical for every phase below P, and a phase at or above P arises only from a TIMER write while the lane runs after a single step. Chip spec R21 and the ISS are aligned. The designer may override.
