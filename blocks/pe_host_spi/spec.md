# pe_host_spi: host SPI target

## Overview

Converts the host's serial peripheral interface (SPI) transactions (chip spec R1–R4a) into word-level accesses on the chip's internal host bus. It receives SCK, CS_n, and MOSI already synchronized to `clk` by the top-level two-flop synchronizers, detects SCK edges, assembles command, address, and data bytes, issues one-cycle word write and word read strobes, and shifts read data or STATUS out on MISO. Address decoding, access permissions, and side effects belong to the bus targets outside this block.

## Parameters

None.

## Interface

| Port | Direction | Width | Description |
|---|---|---|---|
| clk | input | 1 | Clock |
| rst_n | input | 1 | Asynchronous active-low reset |
| **SPI pins** (synchronized) | | | |
| sck | input | 1 | Host SCK after two-flop synchronization |
| cs_n | input | 1 | Host chip select, active low, synchronized |
| mosi | input | 1 | Host data in, synchronized |
| miso | output | 1 | Host data out, a flop output |
| **Host bus** | | | |
| bus_addr | output | 16 | Byte address of the word accessed by `bus_we`, `bus_re`, or `bus_pop`; bits [1:0] are 0 |
| bus_we | output | 1 | One-cycle word write strobe |
| bus_wdata | output | 32 | Word written, little-endian assembly of the transaction's bytes (R7) |
| bus_re | output | 1 | One-cycle word read strobe |
| bus_rdata | input | 32 | Read data, sampled by this block in the cycle after `bus_re` |
| bus_pop | output | 1 | One-cycle strobe: the host clocked a read data byte at offset 0 (R6a); `bus_addr` is that byte's word address |
| status | input | 8 | STATUS byte for command 0x05 |
| spi_err_set | output | 1 | One-cycle pulse: an unknown command byte was received |

## Timing contract

- Clock `clk`; reset `rst_n` asynchronous active-low. Reset state: idle and disarmed, `miso` 0, no strobes; `bus_addr` and `bus_wdata` are unchecked outside strobe cycles. After reset the block ignores all input until it has seen `cs_n` 1 for at least one cycle (armed).
- Host assumptions (chip R1): SCK idles low; SCK high time and low time are each at least 4 `clk` cycles; MOSI and CS_n are stable from 2 cycles before to 2 cycles after each SCK pad rising edge; CS_n falls at least 2 cycles before the first SCK rise and rises at least 2 cycles after the last fall. Behaviour outside these bounds is undefined.
- Worked example: the pad SCK rises before the clock edge that ends cycle p; `sck` is 1 at this block's input in cycle p + 2 (rise cycle); a strobe asserts in cycle p + 3 (commit); the target's register shows the effect in cycle p + 4, the chip spec's 4 cycles.
- Terms: a *rise cycle* is a cycle with `cs_n` 0, `sck` 1, and `sck` 0 in the previous cycle; a *fall cycle* likewise with `sck` 1 → 0. The block holds the previous `sck` in a flop that resets to 0 and follows `sck` every cycle. A byte *completes* in the rise cycle of its eighth bit; its *commit cycle* is the next cycle.
- Contract kind: cycle-visible. `bus_we`, `bus_re`, `bus_pop`, and `spi_err_set` assert exactly in a commit cycle (R5–R8); `miso` changes only at the end of a fall cycle or when CS_n is high (R9). With SCK at most clk/8 the next rise cycle is at least 7 cycles after a commit cycle, so a commit never overlaps the next byte.
- `bus_rdata` must be valid in the cycle after `bus_re` (one-cycle read latency, set by the chip's registered read path and the SRAM).
- `bus_addr` and `bus_wdata` are meaningful only in a cycle with a strobe; otherwise they hold their last value and are not checked.

## Functional behaviour

R1. While `cs_n` is 1 no new byte starts: the bit counter and byte phase reset at the end of the cycle, and `miso` becomes 0. A strobe asserts only in the commit cycle of a byte that completed while `cs_n` was 0; such a commit cycle may have `cs_n` 1 and uses the state held at completion. A transaction is the interval of consecutive cycles with `cs_n` 0. A byte not complete when `cs_n` rises is discarded.
R2. In each rise cycle the block samples `mosi` as the next bit, MSB first. The first byte of a transaction is the command; for commands 0x02 and 0x03 the next two bytes are the address, high byte first.
R3. Command 0x02 (write): every byte after the address is a data byte. Command 0x03 (read): the byte after the address is a dummy byte (its MOSI bits ignored), then data bytes. Command 0x05 (read status): every byte after the command is a status byte; no address. Any other command: `spi_err_set` pulses in the command's commit cycle and the block ignores all further bytes until `cs_n` rises.
R4. Data-byte addressing: the current byte address starts at the received 16-bit address. After each data byte the address advances by 1 modulo 2^16, except when address bits [15:12] are 0x7 (FIFO port region): then only bits [1:0] advance, modulo 4, and bits [15:2] stay fixed. The byte offset of a data byte is its address bits [1:0].
R5. Write assembly: a 32-bit assembly register clears at the start of each transaction (the first cycle with `cs_n` 0 after `cs_n` 1) and after each word commit. A write data byte with offset k is merged into bits [8k+7:8k] so that `bus_wdata` in its commit cycle includes it (by the end of its rise cycle or through a combinational overlay); only `bus_wdata` in a `bus_we` cycle is observable. A byte with offset 3 commits the word: in that byte's commit cycle `bus_we` is 1, `bus_addr` is the byte address with bits [1:0] cleared, and `bus_wdata` is the assembly register including the offset-3 byte. Bytes at offsets not written since the last clear are 0. A transaction that ends before an offset-3 byte discards the partial word.
R6. Read latch (peek, no side effects): a 32-bit read latch clears at the start of each transaction. Whenever the next data byte of a read will have offset 0, the block issues `bus_re` in the commit cycle of the byte before it (the dummy byte for the first data byte, otherwise the preceding data byte), with `bus_addr` the word address of that next byte; it loads `bus_rdata` into the read latch in the following cycle. A read data byte at offset k returns read-latch bits [8k+7:8k]. A read that starts at a nonzero offset returns 0 for the bytes before its first offset-0 byte. `bus_re` is a prefetch: a read that ends after an offset-3 byte or after the dummy byte still issues one `bus_re` for a byte the host never clocks; targets must give `bus_re` no side effects.
R6a. Pop: in the commit cycle of every read data byte at offset 0, `bus_pop` is 1 with `bus_addr` that byte's word address (the same word `bus_re` latched). Targets with read side effects (the RX FIFO ports) act on `bus_pop`, not `bus_re`.
R7. Status: for command 0x05, in the commit cycle of the command byte and of each status byte, the block samples `status` as the value of the next status byte.
R8. Out byte: for command 0x03 the next out byte is fixed after the read latch is loaded (R6), and for 0x05 when `status` is sampled (R7). For every other byte (command, address, dummy, write data, ignored bytes) the out byte is 0.
R9. MISO: with a byte's bits numbered b7 (MSB, first rise) to b0, the fall cycle that follows the byte's previous byte's eighth rise drives `miso` with b7 of the byte's out byte, and the fall cycle that follows the rise of b(i) drives b(i−1), for i = 7…1. The fall after a byte's eighth rise therefore drives b7 of the next byte. A fall before the transaction's first rise drives 0. `miso` holds between fall cycles and becomes 0 at the end of any cycle with `cs_n` 1.
R10. A rise or fall in a cycle with `cs_n` 1 is ignored. At most one of `bus_we`, `bus_re`, and `bus_pop` asserts in a cycle.

## Corner cases

- CS_n rises mid-byte: the partial byte is discarded; a partial word is discarded (R5); no strobe.
- Robustness only, outside the host bounds: CS_n rises immediately after an offset-3 byte completes, before its commit cycle: the byte completed while CS_n was low, so it commits (the commit cycle needs no CS_n condition).
- Read or write auto-increment across 0xFFFF wraps to 0x0000.
- FIFO region: a write starting at 0x7001 assembles offsets 1, 2, 3 and commits a word with byte 0 equal to 0, then continues with offset 0 at the same word address; a read of 0x7004 issues `bus_re` before every fourth data byte and `bus_pop` at each offset-0 byte, all at `bus_addr` 0x7004.
- A read of exactly 4 bytes at 0x7004: two `bus_re` (dummy commit, offset-3 commit) and one `bus_pop`.
- Reset with `cs_n` already 0: input ignored until `cs_n` has been 1.
- Unknown command: `spi_err_set` once per transaction, even if many bytes follow.
- Back-to-back transactions with CS_n high for a single cycle between them.
- Command 0x05 with many bytes: each status byte reflects `status` as sampled in the commit cycle of the preceding byte (R7).
- Reset asserted mid-transaction: returns to idle; the next transaction starts fresh.

## Verification notes

- Each command (0x02, 0x03, 0x05, an unknown one) and transactions of 0 to 12 data bytes; start offsets 0–3 for read and write.
- Auto-increment wrap at 0xFFFF; FIFO region with both the TX port (write) and RX port (read) addresses and a non-port region-7 address.
- Partial-word discard; CS_n rise mid-byte, mid-address, and mid-command.
- SCK period exactly 8 clocks with high and low phases of 4, and slower irregular periods (random 4–12 clocks per phase); CS_n setup and hold of 2 to several clocks; check that `bus_re` and `bus_pop` are never high together.
- MISO checked bit by bit at every host rising-edge sampling point, and 0 outside read and status data.
- `bus_rdata` driven by the bench from a model memory one cycle after `bus_re` (X at other times, so a wrong sampling cycle fails).
- Reset asserted mid-transaction; seeded random transactions of at least 2,000 transactions.

## Open questions

## Decisions

- D: Reads are split into a side-effect-free prefetch (`bus_re`) and a pop at the clocked offset-0 byte (`bus_pop`) (clarify round 1, 2026-11-22, default taken). — rationale: the MISO bit 7 of an offset-0 byte is needed before that byte starts, so the word must be prefetched; popping at the prefetch would lose a FIFO word at the end of every read. The RX FIFO target pops, or sets `rx_underflow` if the prefetch saw it empty, at `bus_pop`; the ISS splits the host read the same way.
- D: SCK high and low times of at least 4 clocks are a host assumption (clarify round 1). — rationale: the prefetch needs 3 cycles after the eighth rise; clk/8 with 50 % duty gives exactly 4.
- D: Commit cycle is the cycle after a byte completes. — rationale: chip spec timing contract (host action 4 cycles after the pad edge: two synchronizer flops, edge detect, commit).
- D: Bytes of a word not written in the transaction are 0; a read starting at a nonzero offset returns 0 until its first offset-0 byte. — rationale: chip spec R3 defines commit at offset 3 and latch at offset 0 only; zero is the simplest deterministic fill.
- D: The FIFO non-advancing rule applies to the whole 0x7000–0x7FFF region. — rationale: chip spec R4a names the FIFO ports and the region holds nothing else.
- D: Clarify round 2 (2026-11-22), defaults taken: at most one strobe per cycle (`bus_re` and `bus_pop` never coincide); `bus_wdata` includes the committing byte; status sampled in the preceding byte's commit cycle; the RX FIFO target records whether the prefetch saw a word, pops at `bus_pop` only if it did, and otherwise sets `rx_underflow` there. Chip spec R1, R2, R4a updated to match. — rationale: review proposals, consistent with R6/R6a.
- D: Audit cycle 1 (2026-11-22): the FIFO-region test of R4 uses the current byte's address (a transaction crossing 0x6FFF → 0x7000 advances normally until its address is in the region, then stops advancing bits [15:2]); the R5 clear after a word commit is not built, because the next byte after any commit has offset 0 and all four bytes are rewritten before the next commit, so `bus_wdata` is unchanged. — rationale: review trace; equivalent observable behaviour with fewer gates.
