# pe_crossbar: static pin crossbar

## Overview

Maps the two engines' logical pins to the chip's protocol pads (chip spec R26). Output side: each of 15 output pads (`uo_out[0..6]`, `uio[0..7]`) is owned by at most one engine's logical pin, and a flop per pad drives it. Input side: each engine's 8 logical inputs each select one of 13 synchronized input pads. The mapping is static: the host writes it while both engines are halted (gating lies outside this block).

## Parameters

None.

## Interface

| Port | Direction | Width | Description |
|---|---|---|---|
| clk | input | 1 | Clock |
| rst_n | input | 1 | Asynchronous active-low reset |
| **Host register port** (page `0x6000`) | | | |
| cfg_we | input | 1 | Write `cfg_wdata` to the register at `cfg_off` this cycle (already gated: only while both engines are halted) |
| cfg_off | input | 12 | Byte offset in the page; bits [1:0] ignored |
| cfg_wdata | input | 32 | Write data |
| cfg_rdata | output | 32 | Read data for `cfg_off`, combinational from `cfg_off` and stored state (R4) |
| cfg_err_set | output | 1 | Accepted write this cycle carries a reserved value (R3) |
| **Input side** | | | |
| pad_in | input | 13 | Synchronized input pads: [4:0] = `ui_in[7:3]`, [12:5] = `uio_in[7:0]` |
| lin0 | output | 8 | Engine 0 logical inputs, combinational (R5) |
| lin1 | output | 8 | Engine 1 logical inputs, combinational |
| **Output side** | | | |
| val0 | input | 8 | Engine 0 effective logical output values (after lane override) |
| oe0 | input | 8 | Engine 0 effective logical output enables |
| val1 | input | 8 | Engine 1 effective logical output values |
| oe1 | input | 8 | Engine 1 effective logical output enables |
| uo | output | 7 | Pad flops for `uo_out[6:0]` |
| uio_out | output | 8 | Pad flops for `uio_out[7:0]` |
| uio_oe | output | 8 | Pad flops for `uio_oe[7:0]` |

## Timing contract

- Clock `clk`; reset `rst_n` asynchronous active-low. Reset state: every OWNER and INSEL register 0, every pad flop 0.
- Contract kind: cycle-visible. A write in cycle n changes the registers at the end of n. `lin0`/`lin1` and `cfg_rdata` are combinational. The pad flops capture, at the end of each cycle, the crossbar output computed from that cycle's OWNER registers and `val`/`oe` inputs (one-cycle output latency, chip timing contract).

## Functional behaviour

R1. OWNER[p], p = 0–14, at offset 4p, 5 bits: [1:0] owner (0 none, 1 engine 0, 2 engine 1, 3 reserved), [4:2] logical pin l. A write stores `cfg_wdata[4:0]`. Offset 0x3C (p = 15) is reserved.
R2. INSEL[e][l], e = 0–1, l = 0–7, at offset 0x40 + 4(8e + l), 4 bits: a pad index. A write stores `cfg_wdata[3:0]`.
R3. `cfg_err_set` is 1 in a cycle with `cfg_we` 1 that writes an OWNER register with `cfg_wdata[1:0]` = 3, or an INSEL register with `cfg_wdata[3:0]` > 12. The value is stored anyway. Writes to reserved offsets (0x3C, and 0x80 and above) are ignored without error.
R4. `cfg_rdata` returns the stored OWNER or INSEL value zero-extended to 32 bits; reserved offsets read 0.
R5. Logical input: `lin_e[l] = pad_in[INSEL[e][l]]` for INSEL ≤ 12; INSEL 13–15 select `pad_in[0]`.
R6. Pad output: for pad p with owner o ∈ {1, 2} and logical pin l, the value is `val_(o−1)[l]` and the enable `oe_(o−1)[l]`; owner 0 or 3 gives value 0 and enable 0. Pads 0–6 drive `uo[p]` with the value (the enable is ignored); pads 7–14 drive `uio_out[p−7]` and `uio_oe[p−7]`.
R7. A logical pin may own several pads; one pad has one owner.

## Corner cases

- Owner 3 stored and read back as 3, outputs as unowned, error set.
- INSEL 13–15 read back raw, input pad 0, error set.
- Write to a reserved offset: no state change, no error, reads 0.
- `uo` pads ignore the enable: an owned `uo` pad with enable 0 still drives the value.
- Fan-out: one logical pin owning a `uo` pad and a `uio` pad.
- Reset asserted mid-run clears all registers and pad flops.

## Verification notes

- Every owner value 0–3 on an output pad (pad 0–6) and a bidirectional pad (7–14), with each logical pin 0–7 at least once per engine.
- Every INSEL value 0–15 for each engine; every logical input index.
- Every register offset written and read, including 0x3C, 0x7C, 0x80, and 0xFFC.
- Random `val`/`oe` every cycle with random mappings; seeded random stimulus of at least 10,000 cycles; reset mid-run.

## Open questions

## Decisions

- D: Pad flops live in this block. — rationale: chip timing contract puts one flop after the crossbar and nothing combinational after it; keeping the flops with the mapping keeps the pad path in one module.
- D: Write gating (both engines halted) is outside. — rationale: it depends on engine state, as for the lane (pe_lane decision).
- D: Clarify round 1 (2026-11-22), defaults taken: the top-level gate drops `cfg_we` and raises `cfg_err` for every page-0x6000 write while either engine runs, reserved offsets included (ISS `write_crossbar`); a write in cycle n corresponds to an ISS `host_write` after step n, and a read sampled in cycle n + 1 to an ISS `host_read` after step n; `val`/`oe` inputs are start-of-cycle values and the pad flops capture every cycle regardless of `cfg_we`; INSEL 13–15 read back raw and only `lin` treats them as pad 0; `cfg_rdata` shows stored state and does not forward `cfg_wdata`; `cfg_err_set` is don't-care while `rst_n` is low (the host bus issues no strobe during reset). — rationale: each matches the ISS.
