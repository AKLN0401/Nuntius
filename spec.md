# Nuntius: chip specification (draft 3)

Status: clarify phase complete (two audit rounds); draft 3. Chip-level contract; block specs (host SPI, engine, lane, crossbar, FIFO) derive from it. Abbreviations are listed at the end.

## Overview

Nuntius is a reprogrammable protocol emulator for the Tiny Tapeout (TT) IHP CMOS5L shuttle, 8x4 tiles. A host (the RP2350 on the TT demo board) loads programs and line-code tables over a serial peripheral interface (SPI) port and exchanges data with the chip through first-in first-out buffers (FIFOs). Two cycle-exact engines sequence pin activity. Each engine owns a lane: a lane shift register (LSR), a table-programmed line-code transducer (LCT), a programmable cyclic redundancy check (CRC) unit, and a bit timer with clock recovery. Protocol behaviour lives entirely in software: engine programs, LCT tables, and configuration registers.

## Parameters

| Name | Kind | Value | Meaning |
|---|---|---|---|
| NumEngines | localparam | 2 | Engines, each with one lane |
| ImemDepth | localparam | 256 | Instructions per engine (one `RM_IHPSG13_1P_256x32_c2_bm_bist` each) |
| InstrW | localparam | 32 | Instruction width |
| FifoDepth | parameter | 4 (2 allowed) | Words per FIFO, per direction, per engine |
| DataW | localparam | 32 | Width of X, Y, ISR, OSR, LSR, FIFO words, CRC register |
| LctStates | parameter | 8 (16 allowed) | LCT states per lane; with 8, `next_state[3]` is ignored and table entries 64–127 are unused. 8 chosen because 16 did not route on the 8x4 tile (local run 2026-11-22); every proved code needs at most 4 |
| NumLogicalPins | localparam | 8 | Logical pins per engine |

Derived: `ImemAddrW = $clog2(ImemDepth)`, `FifoLevelW = $clog2(FifoDepth + 1)`.

## Interface

Top module `tt_um_akln0401_nuntius`, TT standard ports.

| Port | Direction | Width | Description |
|---|---|---|---|
| clk | input | 1 | Single clock, 60 MHz |
| rst_n | input | 1 | Asynchronous active-low reset from the demo board |
| ena | input | 1 | Always 1 when powered; unused |
| ui_in | input | 8 | [0] host SCK, [1] host CS_n, [2] host MOSI, [7:3] protocol inputs |
| uo_out | output | 8 | [7] host MISO, [6:0] protocol outputs |
| uio_in | input | 8 | Protocol bidirectional pins, input path |
| uio_out | output | 8 | Protocol bidirectional pins, output path |
| uio_oe | output | 8 | Protocol bidirectional pins, output enable (1 = drive) |

Protocol pads: 5 inputs, 7 outputs, 8 bidirectional. Open-drain signalling (I2C, 1-Wire) uses a bidirectional pad with output value 0 and the output enable as the data.

## Timing contract

- One clock domain, `clk`. `rst_n` is asserted asynchronously and deasserted through a two-flop reset synchronizer in the top module, so internal reset releases 2 clock cycles after the pad.
- Terms: a clock cycle is one `clk` period; a tick is one engine divider tick (R10). Every read in a clock cycle sees start-of-cycle register values.
- Reset state: every register in this spec resets to the value in its table, or to 0 where none is given. Engines halted, PC 0, FIFOs empty, lanes disabled, all pads unowned (`uio_oe = 0`, protocol `uo_out` bits 0), host interface idle, OSR count 32 (empty), ISR count 0, LSR count 32, DIV 1, TIMER P 1, SJW 1, CRCW 1, INSEL 0 (`ui_in[3]`), TIME 0. Reset never raises configuration errors. LCT tables reset to 0. Instruction memory contents are undefined after reset; the ISS contract excludes executing unloaded addresses, and the simulation model returns X for them.
- Input latency: pad → two-flop synchronizer → combinational crossbar input mux → engine and lane. A pad change is visible to an instruction or a lane step 2 cycles later. No further register is added.
- Output latency: an engine's logical output values and enables update at the end of the cycle that writes them; a pad flop captures the crossbar output one cycle later. Execute-to-pad latency is 2 cycles, constant. Nothing combinational follows the pad flop.
- Host SPI port: latency-insensitive for transaction order. A host action that the engines can observe (a word commit, a FIFO pop, an ERR or IRQ clear, a CTRL write) takes effect in the clock cycle 4 cycles after the pad-level SCK rising edge that samples its last bit (2 synchronizer flops, edge detect, commit). ISS co-simulation applies host actions at that cycle.
- Engines and lanes: cycle-visible. The instruction-set simulator (ISS) matches pads, output enables, and the debug-visible registers (R28) on every cycle.

## Functional behaviour

### Host interface

R1. The host interface is an SPI target, mode 0, MSB first, SCK at most `clk/8`. SCK idles low; its high and low times are each at least 4 `clk` cycles; MOSI and CS_n are stable from 2 cycles before to 2 cycles after each SCK rising edge, and CS_n changes at least 2 cycles away from any SCK edge. MOSI is sampled on the synchronized rising edge of SCK; MISO changes on the synchronized falling edge and is 0 outside the data phase of a read.
R2. A transaction is CS_n low, an 8-bit command, a 16-bit byte address, then data bytes; CS_n high ends it. Commands: `0x02` write (address auto-increments), `0x03` read (one dummy byte, then data with auto-increment), `0x05` read status (no address; STATUS is resampled for every byte clocked while CS_n is low, in the cycle after the preceding byte's last bit is synchronized). Any other command is ignored until CS_n rises and sets sticky `spi_err`. Auto-increment wraps at 0xFFFF. CS_n high mid-transaction aborts it; only words already committed take effect.
R3. Memory is byte-addressed; all registers and memory words are 32-bit, 4-byte aligned, little-endian. A word write commits when its byte at offset 3 is written, with any byte of the word not written in the transaction as 0; a partial word is discarded when CS_n rises. A word read latches the whole word when its byte at offset 0 is read. Reserved addresses read 0 and ignore writes. Instruction memory decodes `addr[9:2]` and the LCT `addr[8:2]`; the remaining bits of their 4 KiB regions alias.
R4. Address map (engine or lane index `e` ∈ {0, 1}):

| Address | Contents | Access |
|---|---|---|
| `0x0000 + 0x1000·e` + 4·i | Instruction i (0–255) of engine e | RW while engine e halted |
| `0x2000 + 0x1000·e` + 4·j | LCT entry j (0–127) of lane e, bits [9:0] | RW while engine e halted |
| `0x4000 + 0x100·e` | Engine e registers (R5) | see R5 |
| `0x5000 + 0x100·e` | Lane e registers (R6) | RW while engine e halted; any write while running sets `cfg_err` |
| `0x6000` | Crossbar registers (R26) | RW while both engines halted |
| `0x7000 + 0x10·e` | +0x0: TX FIFO e write port; +0x4: RX FIFO e read port; the rest of 0x7000–0x7FFF reserved | W / R |
| `0x8000` | Chip registers (R7) | see R7 |

R4a. FIFO ports: the address does not advance; a byte-offset counter runs modulo 4, starting at `addr[1:0]`. Reading offset 0 pops one word and latches it: the word is latched without side effects before its offset-0 byte (a prefetch, which may also happen for a byte the host never clocks), and the pop, or `rx_underflow` if the prefetch saw the FIFO empty, happens when the host clocks the offset-0 byte. The non-advancing rule applies to all of 0x7000–0x7FFF. Reading a TX port returns 0; writing an RX port is ignored; neither is an error.

R5. Engine registers (offset from `0x4000 + 0x100·e`):

| Offset | Name | Fields |
|---|---|---|
| 0x00 | CTRL | write: [0] run, [1] halt, [2] step; read: [0] running. Always writable. Exactly one bit may be set; other combinations, and step while running, are ignored and set `cfg_err`. Run while running and halt while halted are no-ops |
| 0x04 | PC | [7:0] |
| 0x08 | DIV | [15:0], 1–65535; 0 is treated as 1 and sets sticky `bad_div` |
| 0x0C | SHIFTCFG | [4:0] OSR threshold (0 = 32), [5] OSR direction (0 = LSB first), [6] autopull; [12:8] ISR threshold, [13] ISR direction, [14] autopush |
| 0x20–0x34 | Debug (read-only) | X, Y, T, OSR, ISR, then {TO, OSR count[5:0], ISR count[5:0]} |

PC, DIV, and SHIFTCFG are writable only while the engine is halted. Any write to an engine-page offset other than CTRL while running is ignored and sets `cfg_err`; writes to read-only or reserved offsets while halted are ignored without error.

R6. Lane registers (offset from `0x5000 + 0x100·e`):

| Offset | Name | Fields |
|---|---|---|
| 0x00 | TIMER | [15:0] period P (1–65535; 0 treated as 1, sets `lane_cfg`), [31:16] sample offset S (0–P−1; out of range sets `lane_cfg` and uses 0) |
| 0x04 | SYNC | [1:0] mode (0 none, 1 hard, 2 bounded; 3 sets `lane_cfg`, treated as 0), [3:2] edge (0 rising, 1 falling, 2 either; 3 sets `lane_cfg`, treated as 0), [11:4] SJW (1–255; 0 sets `lane_cfg`, treated as 1) |
| 0x08 | LCTCFG | [2:0] pin A logical index, [6:4] pin B logical index (B equal to A sets `cfg_err`; B wins on the pins), [9:8] sel1 source, [11:10] sel2 source (0: 0, 1: pin B, 2: counter hit, 3: LSR empty), [23:16] K |
| 0x0C | OUTMAP | four 3-bit entries {oe, B, A}, symbol s at [3s+2:3s] |
| 0x10 | CRCPOLY | [31:0] polynomial, normal form without the x^W term |
| 0x14 | CRCW | [5:0] width W, 1–32 (0 treated as 1 and 33–63 as 32; both set `lane_cfg`) |
| 0x18 | LSRCFG | [4:0] threshold (0 = 32), [5] direction (0 = LSB first), [6] FIFO attach |
| 0x20–0x38 | Debug (read-only) | LCT state, counter, flags {underrun, counter hit, LSR empty, event}, LSR, LSR count, CRC, timer phase |

Registers read back the raw written value. LCT entry bits above [9:0] read 0 and ignore writes; with LctStates = 8, entries 64–127 read 0 and ignore writes without error.

R7. Chip registers (offset from `0x8000`):

| Offset | Name | Fields |
|---|---|---|
| 0x00 | STATUS | [0] engine 0 running, [1] engine 1 running, [2] IRQ flag 7, [3] any sticky error, [4] RX0 not empty, [5] TX0 not full, [6] RX1 not empty, [7] TX1 not full. Command `0x05` returns this byte |
| 0x04 | ERR | sticky errors, write 1 to clear: [0] `imem_wr_run`, [1] `lct_wr_run`, [2] `cfg_err`, [3] `illegal_instr`, [4] `bad_div`, [5] `lane_cfg`, [6] `rx_overflow`, [7] `tx_overflow`, [8] `rx_underflow`, [9] `spi_err`, [10] `fifo_own` |
| 0x08 | IRQ | [7:0] IRQ flags; write 1 to clear |
| 0x0C | LEVELS | FIFO levels: [3:0] TX0, [7:4] RX0, [11:8] TX1, [15:12] RX1 |
| 0x10 | TIME | Timestamp counter |

R8. Writes that R4 restricts to halted state are ignored while running and set the matching sticky error (`imem_wr_run`, `lct_wr_run`, or `cfg_err`). Reads of instruction memory while the engine runs return 0, and reads of an LCT table while its lane is enabled (TX or RX) return 0; reads of every other region return stored state whatever the run state. A restricted write is accepted or rejected by the engine's running state at the end of the write's cycle, so a write in the cycle a single step completes is accepted.
R9. A host TX-port word whose commit finds the TX FIFO full (start-of-cycle fullness) is dropped and sets `tx_overflow` (R19); a read of an empty RX FIFO returns 0 and sets `rx_underflow` (R4a).

### Engine

R10. An engine advances only on its divider tick. A run or step write commits in clock cycle c; the divider counter loads 0 in c; a tick fires in each cycle where the counter equals DIV − 1, then the counter wraps to 0. The first tick is cycle c + DIV − 1 (c for DIV = 1). A halt write committing in cycle c stops ticks from c + 1, and CTRL reads running = 0 from c + 1.
R11. An instruction executes in one tick, followed by `delay` (0–31) further ticks. A stalling instruction (WAIT, blocking PUSH or PULL, IRQ wait, autopull stall, autopush stall) repeats its condition check each tick; its delay starts after the stall completes. Taken jumps cost no extra tick.
R12. Fetch: the SRAM address is driven from the next-PC value, so the instruction at PC is available in the tick it executes. Starting from halt costs no extra tick, because the SRAM address is loaded while halted: in the first clock cycle after any host instruction-memory access or PC write, the fetch address reloads from PC, and a run write is ignored until the reload completes. Halted engines make no fetch accesses; host accesses are the only other port user and occur only while halted.
R13. Architectural state: PC (8-bit, wraps 255 → 0), X and Y (32-bit), T (16-bit timeout), TO flag, OSR with count, ISR with count, 8 logical output values, 8 logical output enables.
R14. Instruction format: `op[31:27] delay[26:22] side[21:19] operand[18:0]`. `side = {en, s1, s0}`: when `en` is 1, logical output values 0 and 1 take s0 and s1 at the end of the instruction's first tick. Side-set does not repeat during stalls or delay and does not change enables. Write priority on a logical pin: lane TX override > the instruction's own write > side-set > held value.
R15. Opcodes and operand fields (bits of `operand[18:0]`). Unused operand bits are ignored. Opcodes 11–31 and the reserved field codes below execute as a no-op and set `illegal_instr`; their delay and side-set still apply. Reserved codes: JMP cond 10–15; WAIT src 3, and lane-flag idx 4–7; IN src 5–7; OUT dst 6–7; SET dst 5–7; MOV dst 8, 9, and 12–15, src 12–15, op 3; LANE op 10–15; IRQ op 3.

| Op | Mnemonic | Operand fields | Operation |
|---|---|---|---|
| 0 | `JMP cond, addr` | [14:12] pin, [11:8] cond, [7:0] addr | cond: 0 always, 1 X==0, 2 X--, 3 Y==0, 4 Y--, 5 X!=Y, 6 logical pin [14:12] high, 7 OSR not empty (OSR count < OSR threshold), 8 TO, 9 lane event. X-- jumps if X ≠ 0 before the decrement, and always decrements (0 wraps to 0xFFFFFFFF); Y-- likewise |
| 1 | `WAIT pol, src, idx [, tmo]` | [18] pol, [17:16] src, [15:13] idx, [12] tmo | src: 0 logical pin, 1 IRQ flag, 2 lane flag (0 event, 1 LSR empty, 2 counter hit, 3 underrun). Completes when src[idx] == pol. With tmo, on each tick the condition is false: if T == 0, set TO and complete, else T ← T − 1; a true condition wins over timeout in the same tick. Every non-timeout completion, with or without tmo, clears TO; JMP TO does not clear it. T decrements only on a false-condition tick of a tmo WAIT and is retained across halt. Waiting on an IRQ flag does not clear it |
| 2 | `IN src, n` | [18:16] src, [4:0] n (0 = 32) | src: 0 logical input pins (zero-extended), 1 X, 2 Y, 3 zeros, 4 timestamp (low n bits). Shift n bits into ISR in its direction (direction 0 shifts right, new bits entering at bit 31); count ← min(32, count + n) |
| 3 | `OUT dst, n` | [18:16] dst, [4:0] n (0 = 32) | dst: 0 logical output values (all 8, from the zero-extended shifted bits), 1 logical enables (likewise), 2 X, 3 Y, 4 discard, 5 PC (jump to the low 8 bits). Shift n bits out of OSR; bits past the remaining count are 0; count ← min(32, count + n) |
| 4 | `PUSH [iffull] [block] [other]` | [18] iffull, [17] block, [16] other | Write ISR to own RX FIFO, or with `other` to the other engine's TX FIFO; clear ISR and its count. iffull: no-op unless ISR count ≥ threshold. Full FIFO: block stalls; non-block drops the word, clears ISR, sets `rx_overflow` (own) or `tx_overflow` (other) |
| 5 | `PULL [ifempty] [block]` | [18] ifempty, [17] block | Load OSR from own TX FIFO, count ← 0. ifempty: no-op unless OSR count ≥ threshold. Empty FIFO: block stalls; non-block loads X, count ← 0 |
| 6 | `MOV dst, op, src` | [18:15] dst, [14:13] op, [12:9] src | op: 0 none, 1 invert, 2 bit-reverse (bit 0 ↔ bit 31). Codes: 0 X, 1 Y, 2 ISR (count ← 0), 3 OSR (count ← 0), 4 logical output values (dst) / logical input pins (src), 5 logical enables (dst) / engine-held logical enables (src), 6 T (low 16 bits), 7 CRC (low W bits on write; zero-extended on read), 8 timestamp (src only), 9 status (src only: `{16'b0, RX1, TX1, RX0, TX0}` levels, 4 bits each), 10 LCT state, 11 LSR (count ← 0 on write) |
| 7 | `SET dst, imm16` | [18:16] dst, [15:0] imm | dst: 0 logical output values (low 8 bits), 1 logical enables, 2 X, 3 Y, 4 T. Zero-extended |
| 8 | `ADD dst, simm16` | [18] dst (0 X, 1 Y), [15:0] simm | Add the sign-extended immediate, modulo 2^32, no flags |
| 9 | `LANE op [, arg]` | [18:15] op, [3:0] arg | 0 disable, 1 enable TX, 2 enable RX, 3 set LCT state to arg, 4 clear counter, 5 clear event, 6 CRC feed on, 7 CRC feed off, 8 clear CRC, 9 clear underrun |
| 10 | `IRQ op, idx` | [18:17] op, [2:0] idx | 0 set, 1 clear, 2 set then stall until clear. Effects apply at the end of the tick; set wins over a same-cycle clear from the other engine or the host |

R16. Autopull and autopush (thresholds: 0 means 32).
  - OUT with autopull on and OSR count ≥ threshold at tick start: if the TX FIFO is empty the OUT stalls; on the tick it is non-empty the OSR loads (count 0) and the OUT shifts in the same tick. After an OUT shift that leaves count ≥ threshold, the OSR reloads in the same tick if the FIFO has data and no load happened earlier in that tick (at most one FIFO pop per tick, so every FIFO has one read port), otherwise stays empty.
  - IN with autopush on: the threshold test applies to the shifted ISR, and the pushed word includes this IN's bits. If the RX FIFO is full the IN stalls without shifting and re-executes whole, resampling its source.
  - IN and OUT are atomic: nothing transfers until the whole instruction can complete.
  - Against a lane-owned FIFO (R19), autopull and autopush skip the transfer, set `fifo_own`, and do not stall; autopull skips the load and the OUT shifts the existing OSR contents, autopush clears the ISR.
  - Push and pop decisions use start-of-cycle fullness and emptiness.
R17. A timestamp counter (32-bit, every clock cycle, also while halted) is read by IN and MOV at its value at the start of the executing tick.
R18. Control.
  - Halt (R10 timing) discards remaining delay ticks; a stalled instruction stays in progress with PC unchanged and resumes on run.
  - Each instruction has an effects-done flag, set at its first tick and cleared on completion, retained across halt, run, and step. Side-set and the set in IRQ op 2 apply only while it is clear, so a resumed instruction does not repeat them.
  - Halting an engine disables its lane in the next clock cycle (pads revert to engine values; LCT state, counter, flags, CRC, and LSR are retained).
  - Step runs the engine for one tick: the instruction at PC executes once; if it stalls, it stays in progress with PC unchanged. Delay ticks are skipped. The lane and the other engine keep running. To pass a stall, run and halt.
R19. FIFO ownership: while the lane is enabled in TX with FIFO attach, it is the only consumer of the own TX FIFO; while enabled in RX with FIFO attach, it is the only producer into the own RX FIFO. An engine PULL or PUSH (own) against an owned FIFO is a no-op and sets `fifo_own`. Same-cycle producers into one TX FIFO: the engine (PUSH other) commits first; the host word is staged in a one-word register and commits in the first later cycle without an engine push into that FIFO, with overflow evaluated at its commit; a host TX-port write while a word is staged is dropped and sets `tx_overflow`. Engine-visible levels (PULL, MOV status) reflect committed words only; a PULL on an empty FIFO sees empty whatever is pushed in that cycle; a host read of an empty RX FIFO with a same-cycle lane push resolves as empty.

### Lane

R20. A lane is disabled, TX, or RX (half-duplex). It uses two of its engine's logical pins, A and B (LCTCFG). A LANE enable executed in clock cycle c makes the lane enabled with phase 0 in c + 1; enabling while already enabled restarts the phase; LCT state, counter, flags, and CRC are retained. From c + 1 a TX lane drives A and B (values and enables) from OUTMAP[current output symbol]; the output symbol is 0 after reset and retained across disable. Disable in cycle c releases the pins in c + 1. In RX the lane drives nothing.
R21. Bit timer: a phase counter runs 0..P−1 on every clock cycle while the lane is enabled, restarting at 0 on enable; a phase at or above P (after a TIMER write) becomes 0 in the next cycle. TX: a symbol tick occurs in each cycle whose phase is P − 1 (the first at c + P). RX: a sample strobe occurs in each cycle whose registered phase equals S; a resync changes the phase from the next cycle, so it can repeat or skip a strobe, and the ISS models this literally.
R22. RX resynchronization.
  - Edge: synchronized pin A differs from its previous value, filtered by the SYNC edge select. The previous value loads from the current synchronized value in the enable cycle, so enabling produces no edge.
  - A resync is taken only when an edge is detected, the phase is not 0, and the once-per-period flag is clear. The flag sets when a resync is taken and clears in each RX cycle with phase P − 1 that takes no resync. An edge taken with the phase at or above P (after a TIMER write) resyncs to 1 mod P.
  - With φ the phase in the edge cycle, the next-cycle phase is: hard, 1 mod P; bounded with φ < ⌊P/2⌋, (φ − min(φ, SJW) + 1) mod P; bounded otherwise, (φ + min(P − φ, SJW) + 1) mod P.
  - The first edge taken after enabling RX is hard whatever the mode (still subject to the φ ≠ 0 filter). With P = 1 no resync occurs.
R23. LCT step, once per TX tick or RX strobe, using the values present in that cycle. Index `j = {state, sel2, sel1, sel0}` (state in bits [6:3]):
  - sel0: the LSR's next output bit in TX (0 if the LSR is empty); synchronized pin A in RX;
  - sel1, sel2: their configured sources (R6), each evaluated before the step.
  Entry `j`, 10 bits: `next_state[9:6] out_sym[5:4] adv[3] cnt_op[2:1] event[0]`.
  - TX: the output symbol becomes out_sym and drives A and B through OUTMAP. adv = 1 shifts the LSR by one bit (and feeds that bit to the CRC if CRC feed is on); adv = 0 holds it, inserting a symbol.
  - RX: adv = 1 shifts out_sym[0] into the LSR as a decoded bit (and feeds the CRC if on); adv = 0 drops the sample.
  - cnt_op: 0 hold, 1 increment (saturating at 255), 2 clear, 3 clear then increment (count 1). Counter hit is `count == K` before the step.
  - event = 1 sets the sticky event flag.
  - Same-cycle priority: a step's event or underrun set wins over a LANE clear; LANE clear counter, set state, and clear CRC win over the step's cnt_op, next_state, and CRC feed; MOV writes (LSR, CRC, LCT state) win over everything. Reads (MOV, WAIT, JMP) see start-of-cycle values.
R24. Underrun: a TX step with adv = 1 while the LSR is empty applies next_state and cnt_op, leaves the output symbol unchanged, shifts nothing, feeds no CRC, and sets the sticky underrun flag. A step with adv = 0 behaves normally when the LSR is empty.
R25. LSR: 32-bit, with a count, threshold T (0 means 32), and direction (LSRCFG).
  - Count is bits consumed in TX and bits received in RX, saturating at 32. LSR empty is count ≥ T in TX and while disabled, and count = 0 in RX. Enabling RX clears the count; enabling TX leaves contents and count unchanged.
  - FIFO attach in TX: in every TX cycle with the count after the step ≥ T and the own TX FIFO non-empty, the LSR loads one word and the count clears (retried every cycle). The whole word loads; bits not consumed by the time count reaches T stay in the LSR until the next load.
  - FIFO attach in RX: in every RX cycle with the count after the step ≥ T, the 32-bit LSR is pushed to the own RX FIFO and cleared; a full FIFO drops the word and sets `rx_overflow`.
  - Without FIFO attach the engine loads and reads the LSR with MOV.
  - Order within a clock cycle: the LCT step (shift, count), then the FIFO load or push, then a MOV write, which is final.
R26. Crossbar (registers at `0x6000`):
  - OWNER[p] at `0x6000 + 4p` for pads p = 0–6 (`uo_out[0..6]`) and 7–14 (`uio[0..7]`): [1:0] owner (0 none, 1 engine 0, 2 engine 1, 3 reserved → `cfg_err`), [4:2] logical pin. `uo_out` takes the owner's value and ignores the enable; `uio_out` and `uio_oe` take value and enable. Unowned pads output 0 with enable 0. A logical pin may own several pads (fan-out). Programs that release a pin (open drain) must use a `uio` pad, because `uo_out` pads ignore the enable. A `uio` input path reads the pin whatever `uio_oe` is.
  - INSEL[e][l] at `0x6040 + 4(8e + l)`: [3:0] pad, 0–4 = `ui_in[3..7]`, 5–12 = `uio_in[0..7]`; 13–15 reserved (read as pad 0, `cfg_err`).
R27. CRC: a bit-serial Galois LFSR of width W. For each fed bit b: `fb = b ^ reg[W−1]`; `reg ← ((reg << 1) & mask_W) ^ (fb ? poly : 0)`. Data bits enter in line order; reflected CRCs (USB, Ethernet) apply MOV bit-reverse and invert at the output. `LANE clear CRC` sets it to 0. A MOV write wins over a same-cycle feed.
R28. Debug visibility: the registers in the R5 and R6 debug ranges, PC, and the logical output values and enables are the observation set the ISS comparison uses. Logical outputs are observed through the pads and testbench hierarchical references, not new registers.

## Corner cases

- `WAIT` with tmo and T = 0 at entry and the condition false: completes in its first tick with TO set.
- `JMP X--` with X = 0: not taken, X becomes 0xFFFFFFFF.
- `OUT` with n greater than the remaining OSR bits: the excess bits are 0.
- Host writes instruction memory, LCT, or lane configuration of a running engine: ignored, sticky error (R8).
- Same-cycle `SET`/`OUT`/`MOV` to a logical pin and side-set on it: the instruction's write wins (R14).
- Lane TX enabled with LCT state pointing at an entry the host never wrote: the table resets to 0, so the lane outputs symbol 0 and stays in state 0.
- Resync edge arriving while the phase is 0: ignored (R22).
- Two producers into a TX FIFO in one cycle: R19.
- `rst_n` asserted mid-transaction: everything returns to the reset state; the host reloads programs and tables.

## Verification notes

Coverage goals for sign-off:
- Every opcode and every condition, source, destination, and flag variant against the ISS, including every reserved code producing `illegal_instr`.
- Every stall kind (WAIT pin/IRQ/lane flag, blocking PUSH and PULL, PUSH other, IRQ wait, autopull, autopush) entered and released; WAIT timeout taken, not taken, and the same-tick tie.
- DIV 1, 2, and 65535; delay 0 and 31; halt during a stall and during delay; single-step.
- Lane: each sel source in sel1 and sel2; each cnt_op including saturation; adv 0 and 1 in TX and RX; event and underrun set and cleared; LCT state written by the engine; each resync mode and edge; P = 1; FIFO attach on and off; LctStates 8 and 16.
- CRC: widths 5, 15, 16, 32 against reference vectors (USB CRC5 and CRC16, CAN CRC15, Ethernet CRC32).
- Host interface: each command, auto-increment and wrap, partial-word discard, FIFO ports, every sticky error, back-to-back transactions.
- Crossbar: every owner value on an output pad and a bidirectional pad; every input select.
- Protocol level, decoded by sigrok on simulated waveforms: UART, SPI modes 0–3, I2C at 100 and 400 kHz, low-speed USB packets.
- Reset asserted mid-run in each engine state class and each lane state.
- FifoDepth 2 and 4; FIFO ownership races (R16, R19); halt during IRQ wait, then run (R18 effects-done); resync with the edge at phase 0, P − 1, and S, and P = 1 and 2; misaligned and partial-word host writes.

## Open questions

- Q: Bubble-free fetch (R12) closes timing at 60 MHz? — proposed default: yes. The ISS takes a JumpPenalty parameter (0 or 1 tick); if the first synthesis trial fails, a revision sets it to 1, decided before RTL freeze.

## Decisions

- D: 60 MHz clock. — rationale: 10BASE-T TX needs an integer 3 cycles per half-bit; TT confirms 60 MHz.
- D: Two engines, each owning one lane. — rationale: concurrency and the bridge demo need two; area rules out more.
- D: Instruction memory in one `RM_IHPSG13_1P_256x32_c2_bm_bist` per engine; LCT tables in flops. — rationale: two macros limit the CMOS5L Metal4 power and routing risk; tables in flops need no read latency (`plan.md`).
- D: 10-bit LCT entries. — rationale (designer, 2026-11-21): generality (counter hold, explicit event) is worth about 3 % of the die.
- D: Lanes have their own shift register attached to the FIFOs. — rationale (designer): removes engine/lane arbitration on OSR and ISR for about 80 flops per lane.
- D: PUSH to the other engine's TX FIFO. — rationale (designer): enables an on-chip protocol bridge with one mux per FIFO write port.
- D: Integer divider only. — rationale: standard baud rates land within 0.2 % at 60 MHz; fractional dividers add jitter that breaks the static timing model.
- D: Static crossbar instead of PIO-style pin bases. — rationale: barrel-shifted pin mapping dominates PIO's area.
- D: CRC init and final XOR done by the engine. — rationale: saves 64 flops per lane.
- D: Host SCK ≤ clk/8. — rationale: two-flop synchronization of SCK makes clk/4 unable to meet the MISO timing.
- D: LCT host reads share the step-read multiplexer and return 0 while the lane is enabled (R8). — rationale (designer, 2026-11-22): the first two top-level runs failed routing from horizontal-track congestion centred on the LCT tables; a second 64:1 × 10 read multiplexer over the same flops doubled their read wiring.
- D: Host pins `ui_in[2:0]`, `uo_out[7]`; no interrupt pin (host polls STATUS). — rationale: keeps 20 pads for protocols.

- D: Audit round 2 defaults taken (2026-11-21): single-step without forced stall completion (R18), LSR count and empty semantics (R25), resync arithmetic (R22), plus the defaultable clarifications in R4a, R5, R6, R10, R12, R15, R16, R19–R23, R26. — rationale: each is the simplest rule that keeps the ISS and RTL cycle-identical; the designer may override.

- D: Clarifications made while writing the ISS (2026-11-21). — rationale: each point was open in draft 3 and the RTL must match the model:
  - IRQ op 2 always stalls on its first tick (the set lands at the end of that tick) and completes on a later tick that reads the flag clear.
  - An underrun step (R24) still applies the entry's event bit.
  - The halt at the end of a single-step does not disable the lane; only a host halt does (R18).
  - The first-edge hard sync after enabling RX (R22) applies even in resync mode 0.

## Abbreviations

| Abbreviation | Meaning |
|---|---|
| CRC | Cyclic redundancy check |
| FIFO | First-in first-out buffer |
| ISR / OSR / LSR | Input / output / lane shift register |
| ISS | Instruction-set simulator |
| LCT | Line-code transducer |
| LFSR | Linear-feedback shift register |
| SJW | Synchronization jump width |
| SPI | Serial peripheral interface |
| TT | Tiny Tapeout |
