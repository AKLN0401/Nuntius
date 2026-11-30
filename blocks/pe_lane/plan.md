# pe_lane: microarchitecture plan

Target: IHP sg13cmos5l, 60 MHz (16.67 ns period; 13 ns budget for engine plus lane logic). Area is the first priority after correctness. The cell library has no unreset flop, so every flop is reset; there is no unreset-datapath decision to record.

## Microarchitecture

### Partitioning

Four modules, one file each under `rtl/`, no package:

| Module | Responsibility | Flops (LctStates 16) |
|---|---|---|
| `pe_lane` (top) | Lane core: mode, op and MOV priority, LCT step execution, LSR, LSR count, CRC, counter, flags, output symbol, FIFO attach, pin drive, debug read values | 89 |
| `pe_lane_cfg` | Seven configuration registers, write decode, R3 error outputs, field decode, `cfg_rdata` mux (debug values come in as inputs) | 119 |
| `pe_lane_timer` | Phase register, RX edge detector, resynchronization (R9–R11); produces `tick` and `strobe` | 19 |
| `pe_lane_lct` | LCT table storage, host write port, one read multiplexer shared by the step and host reads (R4, R12 lookup) | 1280 (640 at LctStates 8) |

Total about 1507 flops at LctStates 16, of which 85% is the table.

The only shared type is the 2-bit mode, used only inside `pe_lane`; it is a local `typedef enum logic [1:0] {ModeDis = 2'd0, ModeTx = 2'd1, ModeRx = 2'd2} mode_e` in the top, and the LANE op codes are `localparam`s there. The timer receives 1-bit `tx_mode`, `rx_mode`, `en`, `en_rx` instead of the enum. This avoids a package and with it the file-order dependence of the Makefile's unordered `$(wildcard rtl/*.sv)` source list.

Parameter check: `pe_lane` contains a labelled generate `if (LctStates != 8 && LctStates != 16) begin : g_bad_lct_states $error(...) end`, an elaboration-time system task that is never elaborated in a legal configuration. `StateW = $clog2(LctStates)`, `IdxW = StateW + 3`, `TableDepth = 8 * LctStates` are `localparam`s, passed down as needed (the LCT module takes `LctStates` as its own parameter).

### pe_lane_cfg

Stored state (reset values per the timing contract):

| Register | Flops | Reset |
|---|---|---|
| `timer_q` | 32 | `32'h0000_0001` |
| `sync_q` | 12 | `12'h010` |
| `lctcfg_q` | 18 (bits [23:16], [11:8], [6:4], [2:0] only) | 0 |
| `outmap_q` | 12 | 0 |
| `crcpoly_q` | 32 | 0 |
| `crcw_q` | 6 | `6'd1` |
| `lsrcfg_q` | 7 | 0 |

Write: `cfg_off[7:2]` decoded against the seven offsets; each register loads `cfg_wdata` (its stored bits only) when `cfg_we` and its offset match. Offsets ≥ 0x1C are ignored (R1). Only stored bits get flops; `lctcfg_q` is kept as separate fields so bits [15:12], [7], [3] do not exist.

Errors (combinational from `cfg_we`, `cfg_off`, `cfg_wdata`, R3):
- TIMER: `wdata[15:0] == 0` or `wdata[31:16] >= max(wdata[15:0], 1)`. One 16-bit comparator on write data; it is not shared with the stored-value S comparator because the operand muxing would cost more than the comparator.
- SYNC: `[1:0] == 3`, `[3:2] == 3`, or `[11:4] == 0`. CRCW: `[5:0] == 0` or `[5:0] > 32`. LCTCFG (`cfg_err_set`): `[2:0] == [6:4]`.

Decoded outputs (combinational from stored bits, R1):
- `p` (16): `timer_q[15:0]`, 0 → 1.
- `s` (16): `timer_q[31:16]` if `< p`, else 0 (one 16-bit comparator).
- `sync_mode` (2, 3 → 0), `edge_sel` (2, 3 → 0), `sjw` (8, 0 → 1).
- `pin_a`, `pin_b` (3 each), `sel1_src`, `sel2_src` (2 each), `k` (8), `outmap` (12), `crcpoly` (32).
- `crc_w` (6): 0 → 1, 33–63 → 32. `crc_mask` (32): thermometer, `crc_mask[i] = (crc_w > i)`. `crc_msb_sel` (32): one-hot of bit W − 1, `crc_mask[i] & ~crc_mask[i+1]` (bit 31: `crc_mask[31]`).
- `t` (6): `lsrcfg_q[4:0]`, 0 → 32. `dir`, `attach`.

Read (R2): a case on `cfg_off[7:2]` with `cfg_off[7:6] != 0` reading 0: indices 0–6 the stored registers zero-extended to 32 bits, 8 `lct_state`, 9 counter, 10 flags, 11 LSR, 12 LSR count, 13 CRC, 14 phase; indices 7, 15, and the rest 0. Debug values are module inputs from the top and timer. Written as `always_comb` with `cfg_rdata = '0` default and a `unique case` with `default`.

### pe_lane_timer

State: `phase_q` (16, reset 0), `prev_a_q` (1, 0), `done_q` (resync-done, 1, 0), `first_q` (first-edge, 1, 0).

Inputs: `p`, `s`, `sync_mode`, `edge_sel`, `sjw`, `pin_a_val` (= `lin[A]`, selected in the top), `tx_mode`, `rx_mode` (start-of-cycle), `en` (enable TX or RX accepted this cycle), `en_rx`. Outputs: `tick`, `strobe`, `phase` (`phase_q`, debug read).

Shared arithmetic, all from flops except the last select:
- `inc = {1'b0, phase_q} + 17'd1` (17 bits, no overflow).
- `inc` versus `{1'b0, p}`: one 17-bit comparator giving `inc_eq_p` (phase = P − 1) and `inc_gt_p` (phase ≥ P).
- `tick = tx_mode & inc_eq_p`; `strobe = rx_mode & (phase_q == s)` (R9).
- Free-running next value (R9: phase + 1, or 0 when phase ≥ P − 1): `free_running = (inc_eq_p | inc_gt_p) ? '0 : inc[15:0]`, i.e. `inc >= p` from the same comparator. No modulo hardware.
- Hard / first-edge / phase ≥ P resync target: `1 mod P` = `(p == 1) ? 0 : 1`.
- Bounded backward (φ < ⌊P/2⌋): result `(φ > SJW) ? φ − SJW + 1 : 1`, always < P, so no wrap. One 16-bit subtractor computing `φ − (SJW − 1)`; the comparison falls out of its borrow and a zero/one check. `⌊P/2⌋` is `p >> 1`, so the selector is one 16-bit comparator `phase_q < (p >> 1)`.
- Bounded forward (⌊P/2⌋ ≤ φ < P): `f = φ + SJW + 1` (17 bits; the adder's upper 8 bits are an incrementer). Result `f < P ? f : f == P ? 0 : 1`, one 17-bit comparator of `f` against `p`. This equals `(φ + min(P − φ, SJW) + 1) mod P` because the sum never exceeds P + 1 and P ≥ 2 when a resync can change the phase.

Edge detect (R10): `rise = ~prev_a_q & pin_a_val`, `fall = prev_a_q & ~pin_a_val`, `edge = edge_sel` selects rise, fall, or either (`prev_a_q ^ pin_a_val`).

Resync taken (R11): `rsync = rx_mode & edge & (phase_q != 0) & ~done_q & (sync_mode != 0 | first_q)`. Target: `(first_q | sync_mode == 1 | inc_gt_p) ? one_mod_p : back_or_fwd`. Implemented literally, including a phase left ≥ P with P = 1 (target 0); the spec's "no resync with P = 1" follows from phase 0 in steady state.

Next-state logic (`always_comb`, defaults hold):
- `phase_d`: `en` → 0; else if `tx_mode | rx_mode` → `rsync ? target : free_running`; else hold.
- `prev_a_d`: `en | rx_mode` → `pin_a_val` (R7, R10).
- `done_d`: `en` → 0; else if `rsync` → 1; else if `rx_mode & inc_eq_p` → 0.
- `first_d`: `en_rx` → 1; else if `en` → hold; else if `rsync` → 0.

All `lin`-dependent logic here (edge, `rsync`) acts only as the final select into flop D inputs; the candidate phase values are computed from flops in parallel.

### pe_lane_lct

Storage: `tbl_q [TableDepth]` of 10 bits, one `always_ff` per entry in generate loop `g_entry`; entry j loads `tbl_wdata` when `tbl_we & (tbl_idx == 7'(j))`, else holds. With LctStates 8 the loop has 64 entries, so writes to 64–127 match no entry (R4).

Host read shares the step multiplexer: input `active` (`mode_q != ModeDis`) selects `{state, sel}` when set and `tbl_idx` when clear; `tbl_rdata = (!active && tbl_idx < TableDepth) ? entry : '0` (the compare is constant-true at LctStates 16). The lane steps only when enabled, so `entry` is free for the host otherwise.

Step read, structured for timing (R12): stage 1 selects the 8-entry row for the current state, `row = tbl_q[{state, 3'b000} +: 8]` (an `LctStates`:1 mux of 80 bits, flops only, settles early); stage 2 selects `entry = row[{sel2, sel1, sel0}]` (8:1 × 10). The same mux area as a flat 128:1, but the `lin`-dependent selects pass through only the last three mux levels. Write it as two explicit `always_comb` stages so synthesis keeps the order; a flat `tbl_q[idx]` would let it place the late select bits anywhere in the tree.

Ports: `clk`, `rst_n`, `tbl_we`, `tbl_idx`, `tbl_wdata`, `tbl_rdata`, `state` (StateW), `sel` (3), `entry` (10).

### pe_lane (top)

State:

| Register | Width | Reset |
|---|---|---|
| `mode_q` | 2 (`mode_e`) | `ModeDis` |
| `state_q` | StateW | 0 |
| `counter_q` | 8 | 0 |
| `event_q`, `underrun_q` | 1 each | 0 |
| `sym_q` | 2 | 0 |
| `lsr_q` | 32 | 0 |
| `count_q` | 6 (0–32) | 32 |
| `crc_q` | 32 | 0 |
| `feed_q` | 1 | 0 |

No FSM beyond `mode_q`; its next-state logic follows the FSM template (`mode_d = mode_q` default, then assign on enable or disable).

Start-of-cycle decode (flops only):
- `tx_mode`, `rx_mode`.
- `lsr_empty = rx_mode ? (count_q == 0) : (count_q >= t)` (R18).
- `cnt_inc = (count_q == 32) ? 32 : count_q + 1`; `ge_hold = count_q >= t`; `ge_inc = cnt_inc >= t`. Precomputing both comparisons keeps the late `adv` bit to a single 2:1 select before the attach logic.
- `hit = counter_q == k`.
- `pin_a_val = lin[pin_a]`, `pin_b_val = lin[pin_b]` (8:1 each; `lin` is the only non-flop input here).

Step (R12–R15):
- `sel0 = tx_mode ? (~lsr_empty & (dir ? lsr_q[31] : lsr_q[0])) : pin_a_val`. `sel1`, `sel2`: 4:1 on `{lsr_empty, hit, pin_b_val, 1'b0}` by their source fields.
- `step = tick | strobe` (the timer already gates by mode).
- Entry fields `nxt`, `osym`, `adv`, `cop`, `evt` from the LCT step port.
- `underrun = tick & adv & lsr_empty`. `shift_ok = step & adv & ~underrun`.
- `b_in = rx_mode & osym[0]` (TX shifts in 0). `lsr_shift = dir ? {lsr_q[30:0], b_in} : {b_in, lsr_q[31:1]}`; one shifter shared by TX and RX.
- `lsr_step = shift_ok ? lsr_shift : lsr_q`; `count_step = shift_ok ? cnt_inc : count_q`; `ge_step = shift_ok ? ge_inc : ge_hold`.
- CRC feed: `crc_bit = tx_mode ? sel0 : osym[0]`; `msb = |(crc_q & crc_msb_sel)`; `fb = crc_bit ^ msb`; `crc_fed = ((crc_q << 1) & crc_mask) ^ ({32{fb}} & crcpoly & crc_mask)`; `crc_step = (shift_ok & feed_q) ? crc_fed : crc_q`. The AND-OR select of bit W − 1 replaces a 32:1 mux and reuses the thermometer mask decode.
- `sym_d` from step: `tick & ~underrun` → `osym`; RX leaves it unchanged.
- Counter from step by `cop`: hold, saturating increment (`counter_q == 8'hFF` holds), clear, set to 1.

Attach (R16, R17), set by the step results only:
- `tx_pop = tx_mode & attach & ge_step & ~tx_empty`.
- `rx_offer = rx_mode & attach & ge_step`; `rx_push = rx_offer & ~rx_full`; `rx_overflow = rx_offer & rx_full`; `rx_data = {32{rx_push}} & lsr_step`.
- `lsr_att`, `count_att`: `tx_pop` → `tx_head`, 0; `rx_offer` → 0, 0; else `lsr_step`, `count_step`.

LANE op and `halt_dis` (R5–R7):
- `op_hit(n) = op_valid & (op_code == n)`. `en_tx = op_hit(1) & ~halt_dis`, `en_rx = op_hit(2) & ~halt_dis`, `en = en_tx | en_rx`, `dis = op_hit(0) | halt_dis`.
- `mode_d`: `dis` → `ModeDis`; `en_tx` → `ModeTx`; `en_rx` → `ModeRx`; else hold.
- `state`: `op_hit(3)` → `op_arg[StateW-1:0]` over the step value. `counter`: `op_hit(4)` → 0 over the step value.
- `event_d = (step & evt) | (event_q & ~op_hit(5))`; `underrun_d = underrun | (underrun_q & ~op_hit(9))` (a same-cycle set wins).
- `feed_d`: `op_hit(6)` → 1, `op_hit(7)` → 0; the step uses `feed_q`.
- `crc`: `op_hit(8)` → 0 over `crc_step`.
- `count`: `en_rx` → 0 over `count_att`.

MOV (R19 item 4), final: `mov_we_lsr` → `lsr_d = mov_wdata`, `count_d = 0`; `mov_we_crc` → `crc_d = mov_wdata & crc_mask`; `mov_we_state` → `state_d = mov_wdata[StateW-1:0]`.

Each register's next value is written as one `always_comb` in R19 order (step value, then attach, then op, then MOV), each later `if` overriding, so the priority is readable directly against R19.

Pin drive (R8), from flops only: `sym_map = outmap[3*sym_q +: 3]` (`{oe, bv, av}`). For each pin i: `drv_mask[i] = tx_mode & (i == pin_a | i == pin_b)`, `drv_val[i] = tx_mode & ((i == pin_b) ? bv : (i == pin_a) ? av : 0)`, `drv_oe[i] = drv_mask[i] & oe`. Checking B before A gives B's value when A = B.

Status outputs: `flags = {underrun_q, hit, lsr_empty, event_q}`, `lct_state = 4'(state_q)`, `lsr = lsr_q`, `crc = crc_q`, `tx_owned = tx_mode & attach`, `rx_owned = rx_mode & attach`.

### Critical path

The longest path starts at `lin` and ends at the `tx_pop` / `rx_push` / `rx_data` outputs, which continue into the engine's FIFO logic (counted against the 13 ns budget):

`lin` → `lin[pin_a]` / `lin[pin_b]` 8:1 mux (3 levels) → `sel1`/`sel2` 4:1 source mux, or `sel0` 2:1 in RX → LCT stage-2 8:1 mux (3 levels) → `adv`, `osym[0]` → `shift_ok` AND → `ge_step` 2:1 → AND with `attach`, mode, `~tx_empty` / `~rx_full` → `tx_pop`, `rx_push`; and `shift_ok`, `osym[0]` → 32-bit `lsr_step` select → AND with `rx_push` → `rx_data` (fanout 32 on `shift_ok` and `rx_push`).

Roughly 12 to 15 gate levels with the state-row mux, `cnt_inc`, `ge_inc`, `ge_hold`, and both shift candidates settled from flops in parallel. The `lin` → edge → resync path ends at the phase flops only. Secondary input-to-output paths: `tbl_idx` → `tbl_rdata` (128:1 mux), `cfg_off` → `cfg_rdata`, `cfg_wdata` → `lane_cfg_set` (16-bit compare); all are host-side and shallow relative to the period. Flop-to-flop worst case is the timer's bounded-forward adder and comparator (about 33 bit positions of carry) into the resync target select; well inside 16.67 ns.

## Interface implementation notes

| Port group | Implementation |
|---|---|
| `clk`, `rst_n` | One domain, no crossings. Every flop has async active-low reset; deassertion is synchronous (chip synchronizer). Ports ordered `clk`, `rst_n`, then the rest in every module. |
| Host register port | `cfg_we`, `cfg_off`, `cfg_wdata` reach only `pe_lane_cfg` D inputs, `cfg_rdata`, `lane_cfg_set`, `cfg_err_set`. `cfg_rdata` is combinational from `cfg_off` and flops; the error outputs from the write inputs only. New values reach the decoded fields from the next cycle (R1). |
| Host table port | `tbl_we`, `tbl_idx`, `tbl_wdata` reach entry D inputs and `tbl_rdata`. The step reads start-of-cycle entries, so a same-cycle write is seen from the next cycle (timing contract). |
| Engine control | `op_*`, `halt_dis`, `mov_*` reach D inputs only. |
| Engine status | `flags`, `lct_state`, `lsr`, `crc`, `tx_owned`, `rx_owned` are functions of flops only (the `count_q >= t` and `counter_q == k` compares included). |
| Pins | `lin` is used unregistered (timing contract) by the step selects, the edge detector, and `prev_a_d`. `drv_*` are functions of flops only. |
| FIFOs | `tx_empty`, `tx_head`, `rx_full` are used in the cycle presented. `tx_pop`, `rx_push`, `rx_data`, `rx_overflow` are combinational from start-of-cycle state, `lin`, and FIFO status; they do not depend on op or MOV inputs (R19). |

Cycle-visible contract: every state change is a D-input value taken at the edge ending the cycle; no output depends on an op, MOV, `cfg_we`, or `tbl_we` input except the R3 error outputs and the read-port index paths the spec names.

## Key decisions

- Table in flops with per-entry hold muxes (chip decision); clock gating per entry would replace 1280 hold muxes with 128 gates but is a flow choice, not RTL (style guide: no gating in block RTL).
- Two-stage step lookup (state row first, then `{sel2, sel1, sel0}`) — same area as a flat mux, moves `lin` to the last three levels of the tree (R12, critical path).
- Shared read multiplexer instead of a separate host read port — removes a second 128:1 × 10 mux and its wiring from every table flop; costs a 2:1 select on the step address (spec decision D).
- `count_q` stores 0–32 in 6 bits and both `>= t` results are precomputed — `adv` then needs one 2:1 select before `tx_pop` / `rx_push` (R16, R17).
- One shifter and one CRC feed shared by TX and RX — they never step in the same cycle (R13, R14).
- CRC bit W − 1 taken by AND-OR with a one-hot derived from the thermometer mask — cheaper than a 32:1 mux and reuses `crc_mask` (R15).
- Bounded resync reduced to one subtractor, one adder, two comparators, with no general modulo — the R11 operands bound every result to below 2P (R11).
- One 17-bit comparator of `inc` against P serves the tick, the free-running wrap to 0 (phase ≥ P − 1), and the φ ≥ P resync test (R9, R11); the R9 wrap-to-0 rule (spec decision, plan phase 2026-11-22) removes the remainder divider a true (phase + 1) mod P would need.
- Mode in 2 binary flops, local enum, no package — smallest encoding and no compile-order dependence.
- Config registers store only the defined bits (119 flops rather than 224) and decode on read; S, P, W, T decoded combinationally rather than stored decoded, since the raw values must also read back (R1, R2).
- `done_q` cleared only in RX cycles — the literal R11 reading; any entry to RX passes through an enable that clears it, so the choice is unobservable either way.
