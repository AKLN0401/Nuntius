# pe_host_spi: microarchitecture plan

## Microarchitecture

One module, `pe_host_spi` in `rtl/pe_host_spi.sv`. The edge detector, byte sequencer, address counter, and data register share almost every control term (phase, sequence counter, offset), so splitting them would only add ports. The phase enum is local to the module (no other block uses it), so no package.

### State (57 flops, all asynchronously reset)

| Register | Width | Reset | Meaning |
|---|---|---|---|
| `sck_q` | 1 | 0 | Previous `sck` (timing contract); follows `sck` every cycle |
| `seq_q` | 4 | 0 | 0–7: rises received in the current byte; 8: commit cycle; 9: read-load cycle |
| `phase_q` | 3 | `PhIgnore` | Role of the current byte (enum below) |
| `addr_q` | 16 | 0 | Address shift register during the address bytes, then the current byte address (R4) |
| `data_q` | 32 | 0 | Shared: command byte holder, write assembly (R5), read latch (R6), status byte (R7) |
| `miso_q` | 1 | 0 | Drives `miso` (R9) |

### Derived terms (combinational, from flops and synchronized inputs)

- `rise = ~cs_n & sck & ~sck_q`, `fall = ~cs_n & ~sck & sck_q` (timing contract; R10 follows from the `~cs_n` term).
- `commit = (seq_q == 4'd8)`, `load = (seq_q == 4'd9)`.
- `k = addr_q[1:0]` (byte offset, R4).
- `fifo = (addr_q[15:12] == 4'h7)`.
- `addr_inc`: `{addr_q[15:2] + 14'(carry & ~fifo), addr_q[1:0] + 2'd1}` where `carry = (addr_q[1:0] == 2'd3)`. One 2-bit and one 14-bit incrementer; the FIFO rule only gates the carry into bit 2 (R4, wrap at 0xFFFF is natural truncation).

### Phase FSM (`phase_q`)

`typedef enum logic [2:0] {PhIgnore, PhCmd, PhAddrHi, PhAddrLo, PhDummy, PhRdata, PhWdata, PhStatus} phase_e;` — exactly eight states, binary encoding.

Two-block form: `always_ff` holds `phase_q`; `always_comb` opens with `phase_d = phase_q;` then:
- `cs_n == 1`: `phase_d = PhCmd` (R1; this is also the arming event out of reset).
- else, when `commit`, a `unique case (phase_q)`:
  - `PhCmd`: `data_q[7:0]` is the command. 0x02 or 0x03 → `PhAddrHi`; 0x05 → `PhStatus`; other → `PhIgnore` (R2, R3).
  - `PhAddrHi` → `PhAddrLo`.
  - `PhAddrLo`: `data_q[0]` (still the command, 1 for 0x03) → `PhDummy`, else `PhWdata` (R3).
  - `PhDummy` → `PhRdata`.
  - `PhRdata`, `PhWdata`, `PhStatus`, `PhIgnore`: stay.
  - `default`: stay.

Reset to `PhIgnore` implements "disarmed": it ignores every byte until a cycle with `cs_n` 1 moves it to `PhCmd` (timing contract, corner case "reset with cs_n already 0"). After an unknown command the same state ignores bytes until `cs_n` rises (R3).

### Sequence counter (`seq_q`)

Priority: `cs_n` 1 → 0 (R1); else `seq_q == 8` → 9; else `seq_q == 9` → 0; else `rise` → `seq_q + 1` (the eighth rise, 7 → 8, is byte completion). `commit` (8) is the cycle after completion; `load` (9) is the cycle after `bus_re`. With SCK high time ≥ 4 cycles, the counter is back at 0 before the next fall, so `seq_q[2:0]` is a valid bit index in every in-bounds fall cycle.

### Address register (`addr_q`)

- `rise` in `PhAddrHi` or `PhAddrLo`: `addr_q <= {addr_q[14:0], mosi}`; after the sixteenth shift it holds the address, high byte first (R2).
- `commit` in `PhRdata` or `PhWdata`: `addr_q <= addr_inc` (R4).
- Otherwise hold.

### Data register (`data_q`), priority order

1. `load` and `phase_q == PhRdata` and `k == 0`: `data_q <= bus_rdata` (R6). Both `bus_re` cases (dummy commit at offset 0; data commit at offset 3, after which `k` has advanced to 0) leave exactly this condition in the following cycle, and no other commit does.
2. `commit` in `PhCmd` with command 0x05, or `commit` in `PhStatus`: `data_q[7:0] <= status` (R7).
3. `commit` in `PhAddrLo`: `data_q <= '0` (start-of-transaction clear of R5 and R6).
4. `rise` in `PhCmd`: shift `mosi` into slot 0 (`data_q[7:0] <= {data_q[6:0], mosi}`), so the command is in `data_q[7:0]` at its commit.
5. `rise` in `PhWdata`: shift `mosi` into slot `k` (`data_q[8k+7:8k] <= {data_q[8k+6:8k], mosi}`); after eight rises the slot holds the byte by the end of its rise cycle (R5).
6. Otherwise hold.

Rules 1–3 occur only in cycles 8 or 9 and rules 4–5 only in rise cycles, so the order matters only outside the host bounds.

### Strobes (combinational, flop inputs only)

- `bus_we = commit & (phase_q == PhWdata) & (k == 3)` (R5).
- `bus_re = commit & (((phase_q == PhDummy) & (k == 0)) | ((phase_q == PhRdata) & (k == 3)))` (R6).
- `bus_pop = commit & (phase_q == PhRdata) & (k == 0)` (R6a).
- `spi_err_set = commit & (phase_q == PhCmd) & (data_q[7:0]` not in {0x02, 0x03, 0x05}`)` (R3).

The phase and offset terms are mutually exclusive, so at most one of `bus_we`, `bus_re`, `bus_pop` is 1 (R10).

### Bus address and data

- `bus_addr_d = {(phase_q == PhRdata) & (k == 3) ? addr_inc[15:2] : addr_q[15:2], 2'b00}`, and `bus_addr` is its one-cycle-late copy `bus_addr_q`. The incremented word address is selected only for the prefetch after an offset-3 read byte (R6); `bus_we`, `bus_pop`, and the dummy-byte `bus_re` use the current byte's word (R5, R6, R6a). In the FIFO region `addr_inc[15:2] == addr_q[15:2]`, as the corner case requires.
- `bus_wdata = data_q`.

### MISO

`out_bit = data_q[{ks, ~seq_q[2:0]}]` gated by `(phase_q == PhRdata) | (phase_q == PhStatus)`, where `ks = (phase_q == PhStatus) ? 2'd0 : k`. Index `{k, ~c}` is bit `8k + 7 − c`: after `c` rises of the current byte the next fall drives `b(7−c)` of its out byte, including `b7` at `c = 0` (R9). All other phases give 0, including `PhCmd` before the first rise (R8, R9).

`miso_q`: `cs_n` 1 → 0; else `fall` → `out_bit`; else hold (R9).

## Interface implementation notes

| Port group | Implementation |
|---|---|
| `clk`, `rst_n` | Single clock domain; asynchronous active-low reset on every flop, deassertion assumed synchronous. No crossings in this block: `sck`, `cs_n`, `mosi` arrive already synchronized (spec overview). Port order `clk`, `rst_n`, then the rest. |
| `sck`, `cs_n`, `mosi` | Sampled into `sck_q`, `seq_q`, `phase_q`, `addr_q`, `data_q`, `miso_q` D inputs only; none reaches an output combinationally. |
| `miso` | Direct output of `miso_q` (spec: "a flop output"). |
| `bus_we`, `bus_re`, `bus_pop`, `spi_err_set` | Combinational decode of `seq_q`, `phase_q`, `addr_q`, `data_q[7:0]`; no input-to-output path. They assert exactly in the commit cycle, using state held since completion, because `phase_q` and `addr_q` change only at the end of the commit cycle. This also holds when the commit cycle has `cs_n` 1 (R1). |
| `bus_addr`, `bus_wdata` | `bus_addr` is registered, `bus_wdata` combinational from flops. They are checked only in strobe cycles (timing contract), so they are allowed to change between strobes and do not hold their last value. Both are 0 in reset. `bus_addr_d` last changes in the cycle after a commit or in an address-phase rise, at least one byte before the next strobe, so `bus_addr_q` equals it in every strobe cycle. |
| `bus_rdata` | Sampled into `data_q` in the cycle after `bus_re` (`seq_q == 9`); X at any other time is never captured (timing contract, verification notes). |
| `status` | Sampled into `data_q[7:0]` in the commit cycle of the command byte and of each status byte (R7). |

Cycle-visible mapping (worked example): the pad edge is in cycle p, the rise cycle is p + 2 (`seq_q` 7 → 8), the strobe is in p + 3 (`seq_q == 8`), and the read latch loads at the end of p + 4 (`seq_q == 9`). This is ready before the earliest fall at p + 6 (SCK high time ≥ 4 cycles).

## Key decisions

- One shared 32-bit `data_q` for write assembly, read latch, status byte, and command byte. A transaction uses only one of these roles at a time, so sharing saves 32 + 8 + 8 flops against separate registers. The extra cost is a wider D-input mux on 32 bits (R5, R6, R7).
- Command bits are shifted into `data_q[7:0]` and the address into `addr_q`, so the block has no separate 8-bit byte shift register. The command remains in `data_q[0]` through `PhAddrLo`, so read and write share the two address states and `phase_q` fits in 3 bits (R2, R3).
- Write bytes are shifted directly into their slot. `bus_wdata` therefore includes the committing byte by the end of its rise cycle and needs no overlay (R5).
- No clear after a word commit (deviation from R5's literal text, observably equivalent). After any commit the next byte has offset 0, both for normal and FIFO addressing, so slots 0–3 are all rewritten before the next commit. The clear only matters at transaction start, and the clear at `PhAddrLo` commit provides it. Only `bus_wdata` in a `bus_we` cycle is observable (R5).
- The start-of-transaction clear is done at the `PhAddrLo` commit instead of the first `cs_n`-low cycle. It runs before any use of `data_q` as an assembly or latch, needs no `cs_n` edge detector, and cannot conflict with a late `bus_rdata` load from an out-of-bounds prior transaction (R5, R6).
- `seq_q` (4 bits, values 0–9) replaces a 3-bit bit counter plus separate commit and read-pending flops. The read-load cycle is decoded from `seq_q == 9` together with `PhRdata` and `k == 0`, which is exactly the set of cycles following a `bus_re`. This saves one flop over the counter-plus-two-flags form (R6).
- `PhIgnore` is the reset state, so disarmed, unknown-command, and ignore behaviour share one state and no separate armed flop is needed (timing contract, R3).
- Strobes and `bus_wdata` are combinational from flops; `bus_addr` is registered (16 flops). Decoding from flops keeps the cycle-visible timing exact with no input-to-output path (R5–R8).
- MISO uses a 32:1 bit mux on `data_q`, indexed by `{offset, ~bit count}`, instead of an 8-bit output shift register. This avoids 8 flops and the reload logic between offsets (R8, R9).
- Out-of-bounds robustness (commit cycle with `cs_n` 1): strobes still assert from the held state. `seq_q` is forced to 0, so a prefetch issued in that cycle is not loaded. This is unobservable because the next transaction clears `data_q` before use.
- Timing at 60 MHz (16.7 ns): `bus_addr` is registered (2026-11-23) because the TT sign-off run (Metal4 routing limit) failed setup at the slow corner by 1.23 ns on `addr_q` → incrementer → `bus_addr` → lane LCT read multiplexer → lane RX datapath → RX FIFO. That path is false (the multiplexer selects the host index only while the lane is disabled, and a disabled lane does not push), but static timing analysis times it; the register removes the incrementer from it.
- All flops are reset, the datapath included. The `sg13cmos5l` library has only reset flops (pe_fifo audit), so resetting costs no extra area, and the spec requires all registers to be 0 in reset.
