# pe_chipregs: chip registers

## Overview

Holds the chip-wide registers of chip spec R7: sticky error flags (ERR), the eight shared interrupt-request flags (IRQ) used by both engines and the host, the free-running timestamp (TIME), and the read-only STATUS and LEVELS views. Error sources and FIFO status come from the rest of the chip; this block only stores, clears, and reports.

## Parameters

| Name | Type | Range | Default | Meaning |
|---|---|---|---|---|
| FifoLevelW | int | 2–3 | 3 | Width of each FIFO level input (`$clog2(FifoDepth + 1)`) |

## Interface

| Port | Direction | Width | Description |
|---|---|---|---|
| clk | input | 1 | Clock |
| rst_n | input | 1 | Asynchronous active-low reset |
| **Host register port** (page `0x8000`) | | | |
| cfg_we | input | 1 | Write `cfg_wdata` at `cfg_off` this cycle |
| cfg_off | input | 12 | Byte offset in the page; bits [1:0] ignored |
| cfg_wdata | input | 32 | Write data |
| cfg_rdata | output | 32 | Read data for `cfg_off`, combinational (R6) |
| **Errors** | | | |
| err_set | input | 11 | Error set pulses this cycle, bit order of ERR (R1) |
| **IRQ** | | | |
| irq_set0 | input | 8 | Engine 0 sets these flags this cycle |
| irq_clr0 | input | 8 | Engine 0 clears these flags this cycle |
| irq_set1 | input | 8 | Engine 1 sets |
| irq_clr1 | input | 8 | Engine 1 clears |
| irq | output | 8 | IRQ flags, start-of-cycle (flop outputs) |
| **Status inputs** | | | |
| running | input | 2 | Engine e running, bit e |
| tx_full | input | 2 | TX FIFO e full |
| rx_empty | input | 2 | RX FIFO e empty |
| tx_level0 | input | FifoLevelW | TX FIFO 0 level |
| rx_level0 | input | FifoLevelW | RX FIFO 0 level |
| tx_level1 | input | FifoLevelW | TX FIFO 1 level |
| rx_level1 | input | FifoLevelW | RX FIFO 1 level |
| **Outputs** | | | |
| status | output | 8 | STATUS byte (R4), combinational |
| levels | output | 16 | LEVELS value (R5), combinational |
| timestamp | output | 32 | TIME, start-of-cycle (flop outputs) |

## Timing contract

- Clock `clk`; reset `rst_n` asynchronous active-low. Reset state: ERR 0, IRQ 0, TIME 0, host IRQ-clear pending 0.
- Contract kind: cycle-visible. Every input is a same-cycle event; registers update at the end of the cycle. `status`, `levels`, and `cfg_rdata` are combinational from start-of-cycle registers and inputs.

## Functional behaviour

R1. ERR (offset 0x04), 11 sticky bits: [0] `imem_wr_run`, [1] `lct_wr_run`, [2] `cfg_err`, [3] `illegal_instr`, [4] `bad_div`, [5] `lane_cfg`, [6] `rx_overflow`, [7] `tx_overflow`, [8] `rx_underflow`, [9] `spi_err`, [10] `fifo_own`. Each cycle: ERR ← (ERR | `err_set`) & ~C, where C is `cfg_wdata[10:0]` when `cfg_we` writes offset 0x04 and 0 otherwise. A host clear wins over a same-cycle set.
R2. IRQ (offset 0x08), 8 flags. A host write to 0x08 stores `cfg_wdata[7:0]` into a host-clear pending register (P ← `cfg_wdata[7:0]`); P is 0 in every other cycle's next state. Each cycle: IRQ ← (IRQ & ~(`irq_clr0` | `irq_clr1` | P)) | `irq_set0` | `irq_set1`. A set wins over any same-cycle clear; the host clear lands one cycle after its write.
R3. TIME (offset 0x10): 32-bit counter, +1 every cycle, wrapping; `timestamp` shows the start-of-cycle value. Writes are ignored.
R4. STATUS (offset 0x00): [0] `running[0]`, [1] `running[1]`, [2] IRQ[7], [3] ERR ≠ 0, [4] ~`rx_empty[0]`, [5] ~`tx_full[0]`, [6] ~`rx_empty[1]`, [7] ~`tx_full[1]`. Read-only.
R5. LEVELS (offset 0x0C): [3:0] TX0, [7:4] RX0, [11:8] TX1, [15:12] RX1, each level zero-extended to 4 bits; [31:16] 0. Read-only.
R6. `cfg_rdata`: 0x00 STATUS, 0x04 ERR, 0x08 IRQ, 0x0C LEVELS, 0x10 TIME, all zero-extended; every other offset reads 0. Writes to offsets other than 0x04 and 0x08 are ignored.

## Corner cases

- Host ERR clear and an error set on the same bit in the same cycle: the bit ends 0 (R1).
- Host IRQ clear and an engine set on the same flag in the cycle the clear lands: the flag ends 1 (R2).
- Both engines clearing and setting different flags in one cycle; the same flag set by one engine and cleared by the other: set wins.
- Two host IRQ-clear writes in consecutive cycles: each lands one cycle after its own write.
- TIME wrap from 0xFFFFFFFF to 0.
- Reset asserted mid-run with nonzero ERR, IRQ, and pending clear.

## Verification notes

- Each ERR bit set and cleared; clear-versus-set race; each IRQ flag set and cleared by each engine and by the host; set-versus-clear races including the pending host clear; every STATUS bit both values; LEVELS with each field nonzero; TIME incrementing every cycle from 0 after reset (the wrap is checked by reasoning about the 32-bit adder, not simulated).
- Every offset read, including reserved ones (0x14, 0xFFC); writes to read-only offsets ignored.
- FifoLevelW 3 (default); seeded random stimulus of at least 10,000 cycles; reset mid-run.

## Open questions

## Decisions

- D: Host ERR clear wins over a same-cycle set; host IRQ clear lands one cycle late and loses to a set. — rationale: the ISS (`sw/iss.py` Chip.host_write and step) applies an ERR clear immediately after the cycle and queues an IRQ clear into the next cycle's clear set, where set wins (chip spec R15 IRQ row).
- D: Clarify round 1 (2026-11-22), defaults taken: a write in cycle n corresponds to an ISS `host_write` after step n, which makes the ERR clear win over a same-cycle set and the IRQ host clear land in cycle n + 1; every error source, host-path ones included, enters through `err_set` in the cycle of its cause; `cfg_off[1:0]` is ignored (the top supplies aligned offsets); `FifoLevelW` equals `$clog2(FifoDepth + 1)`; `running`, `tx_full`, `rx_empty`, and the levels are start-of-cycle values; writes to 0x00, 0x0C, 0x10, and reserved offsets change nothing and raise no error; the TIME wrap is not simulated. — rationale: each matches the ISS.
