# pe_engine: microarchitecture plan

Target: IHP sg13cmos5l, 60 MHz (16.67 ns; synthesis trial at 13 ns). Area is the first priority after correctness; the chip plan budgets about 230 flops plus decode, condition, and shift logic per engine. The cell library has no unreset flop, so every flop is reset; there is no unreset-datapath decision to record. Bubble-free fetch (JumpPenalty 0, spec Open question) is planned; the timing analysis below is the argument that it closes.

## Microarchitecture

### Partitioning

Two engine modules, one file each under `rtl/`, plus the existing `pe_imem`. No package: opcode and field codes are `localparam`s in `pe_engine_exec`, which avoids file-order dependence in the Makefile's unordered `$(wildcard rtl/*.sv)` list (as in `pe_lane`).

| Module | Responsibility | Flops |
|---|---|---|
| `pe_engine` (top) | Run control (running, stepping, halt pending, divider, delay, effects-done), PC and next-PC selection, fetch (SRAM port mux, fetch reload, `u_imem`), host register write decode and errors, `reg_rdata` mux, `imem_rdata` zeroing, `running_end` and `halt_dis` | 65 |
| `pe_engine_exec` | Combinational instruction decode, condition and stall evaluation, the architectural datapath registers (X, Y, T, TO, OSR and count, ISR and count, `out_val`, `out_oe`), the OUT and IN shifters, the MOV source mux, and every per-tick output (FIFO, lane, IRQ, instruction errors) | 173 |
| `pe_imem` (existing, `../pe_imem/rtl/pe_imem.sv`) | SRAM macro wrapper, instance `u_imem` in `pe_engine` | — |

Total 238 flops. The boundary between the two modules is the next-PC interface (`stall`, `jump`, `target`), which keeps the critical path's structure readable from the port list. `u_imem` and `pc_q` sit directly in `pe_engine` so the bench's hierarchical references are `u_imem.rdata` and `pc_q` relative to the DUT.

### pe_engine (top)

State (all reset; values per the spec timing contract):

| Register | Width | Reset | Purpose |
|---|---|---|---|
| `running_q` | 1 | 0 | `running` output, CTRL bit 0 |
| `stepping_q` | 1 | 0 | Single step in progress |
| `halt_pend_q` | 1 | 0 | Host halt accepted in the previous cycle (R2) |
| `reload_q` | 1 | 1 | Fetch reload pending (R5, R13) |
| `imem_rz_q` | 1 | 0 | Previous cycle's `imem_re` was made while running (R11) |
| `div_q` | 16 | 1 | DIV as written |
| `div_cnt_q` | 16 | 0 | Divider down-counter |
| `shiftcfg_q` | 14 | 0 | SHIFTCFG bits [6:0] and [14:8] only (the `0x7F7F` mask) |
| `pc_q` | 8 | 0 | PC |
| `delay_q` | 5 | 0 | Remaining delay ticks |
| `effects_done_q` | 1 | 0 | Effects-done flag (chip R18) |

These are independent control bits, not an enumerated FSM: `running_q` must be a direct flop output, stepping and halt pending are orthogonal qualifiers of it, and each bit's next value follows the template (`x_d = x_q` default, then overrides in an `always_comb`).

Start-of-cycle decode (flops only, settles early):
- `tick = running_q & (div_cnt_q[15:1] == '0)`.
- `exec = tick & (delay_q == '0)`; `delay_tick = tick & (delay_q != '0)`; `first = ~effects_done_q`.
- `step_done = stepping_q & tick`; `running_end = running_q & ~step_done` (output port and the R10 host gate).
- `halt_dis = halt_pend_q & running_end` (output).
- `pc_inc = pc_q + 8'd1` (wraps).
- Shift-configuration fields to `pe_engine_exec`: `osr_thr`, `isr_thr` (6 bits, 0 → 32), `osr_dir`, `isr_dir`, `autopull`, `autopush`.

Divider (R1, chip R10). The counter loads DIV and counts down; a tick occurs when the count is 0 or 1, and reloads DIV. This gives the first tick in c + DIV − 1, DIV 0 behaving as 1, and needs only a decrementer and a 15-bit zero detect, with no DIV − 1 subtractor or 16-bit equality comparator. The ISS's up-counter value is not observable through any port or register.
- `div_cnt_d`: run or step accepted → `div_q`; else if `running_q` → `tick ? div_q : div_cnt_q − 1`; else hold.

Host register writes (R2, R3, R10), `idx = reg_off[7:2]`, all gated by `reg_we`:
- CTRL (`idx == 0`), `bits = reg_wdata[2:0]`: `run_acc = bits == 3'b001 & ~running_end`; `halt_acc = bits == 3'b010 & running_end`; `step_acc = bits == 3'b100 & ~running_end`; error when `bits != 0` and (`bits` not one-hot, or `bits == 3'b100 & running_end`).
- Other `idx` while `running_end`: `err_cfg`, nothing else. While `~running_end`: `idx == 1` → `pc_wr`; `idx == 2` → `div_q ← reg_wdata[15:0]`, `err_bad_div` if that is 0; `idx == 3` → `shiftcfg_q ← {reg_wdata[14:8], reg_wdata[6:0]}`; others ignored.
- `err_cfg = reg_we & (ctrl_bad | (idx != 0 & running_end))`.

Next values, one `always_comb` per register group, later lines overriding earlier ones (tick, then step end, then halt end, then host, which matches the ISS order of step then host write, R10):
- `running_d`: `step_done | halt_dis` → 0; `run_acc | step_acc` → 1.
- `stepping_d`: `step_done | halt_dis` → 0; `step_acc` → 1.
- `halt_pend_d = reg_we & halt_acc` (cleared every other cycle; the 4-cycle strobe precondition makes a second halt inside the window impossible).
- `delay_d`: `delay_tick` → `delay_q − 1`; `exec & ~stall` → `ir[26:22]`; `step_done | halt_dis | pc_wr` → 0.
- `effects_done_d`: `exec` → `stall`; `pc_wr` → 0.
- `pc_d`: `exec & ~stall` → `jump ? target : pc_inc`; `pc_wr` → `reg_wdata[7:0]` (overrides a same-cycle tick, R10).

Fetch and SRAM port (R5, R13, R14):
- `imem_we_acc = imem_we & ~running_end`; `imem_re_acc = imem_re & ~running_q` (reads use start-of-cycle `running`); `host_acc = imem_we_acc | imem_re_acc`.
- `err_imem_wr_run = imem_we & running_end`.
- `u_imem`: `en = running_q | reload_q | host_acc`; `we = imem_we_acc`; `addr = host_acc ? imem_idx : pc_d`; `wdata = imem_wdata`.
- `reload_d = host_acc | pc_wr`. In a reload cycle the engine is halted, so `pc_d == pc_q` and the same `addr` expression serves fetch, reload, and the reset-time read at PC 0. A host write in a step-completing cycle wins the port; the dropped fetch read is repaired by the reload in the next cycle (R14).
- `imem_rz_d = imem_re & running_q`; `imem_rdata = imem_rz_q ? '0 : u_imem.rdata`. A flop is needed because `running_q` can fall between the strobe and the data cycle (a step completing in the strobe cycle).
- `ir = u_imem.rdata` feeds `pe_engine_exec` and the delay field.
- `en` depends on flops and the host strobes only, never on `ir` (R13).

`reg_rdata` (R3): `always_comb` with `reg_rdata = '0` default and a `unique case (idx)` with `default`: 0 `{31'b0, running_q}`, 1 `pc_q`, 2 `div_q`, 3 SHIFTCFG reassembled, 8 X, 9 Y, 10 T, 11 OSR, 12 ISR, 13 `{19'b0, to, osr_cnt, isr_cnt}`. Datapath values arrive as ports from `pe_engine_exec`.

### pe_engine_exec

Inputs: `ir`, `exec`, `first`, the shift-configuration fields, and all environment ports (`lin`, FIFO status and `tx_head`, `levels`, lane status, `irq`, `timestamp`). Outputs: `stall`, `jump`, `target[7:0]`, the per-tick ports of the spec interface, the debug values for `reg_rdata`, and `out_val`, `out_oe`.

State:

| Register | Width | Reset |
|---|---|---|
| `x_q`, `y_q` | 32 each | 0 |
| `t_q` | 16 | 0 |
| `to_q` | 1 | 0 |
| `osr_q`, `osr_cnt_q` | 32, 6 (0–32) | 0, 32 |
| `isr_q`, `isr_cnt_q` | 32, 6 (0–32) | 0, 0 |
| `outs_q`, `oes_q` | 8 each | 0 |

Field decode from `ir` (no gating): `op = ir[31:27]`, `side = ir[21:19]`, operand fields per chip R15. One-hot op decodes `is_jmp` … `is_irq`; `n = {ir[4:0] == 0, ir[4:0]}` (6 bits, 0 → 32); thermometer mask `m[i] = (ir[4:0] == 0) | (i < ir[4:0])`.

`illegal` (R16, chip R15): op ≥ 11; JMP cond ≥ 10; WAIT src 3, or src 2 with idx[2]; IN src ≥ 5; OUT dst ≥ 6; SET dst ≥ 5; MOV op 3, dst 8, 9, or ≥ 12, src ≥ 12; LANE op ≥ 10; IRQ op 3. Every op's effects are enabled by `do_<op> = exec & is_<op> & ~illegal`; `err_illegal = exec & illegal`. Side-set, delay, effects-done, and PC advance remain (handled by `first`, `exec`, `stall` in the top).

Start-of-cycle condition bits, all from flops or input ports with no `ir` dependence:
- `x_zero`, `y_zero`, `x_ne_y` (32-bit compares), `t_zero`.
- `osr_ge = osr_cnt_q >= osr_thr`; `osr_ne = ~osr_ge` (JMP cond 7); `isr_ge = isr_cnt_q >= isr_thr`.
- `isr_need = isr_thr − isr_cnt_q` (7-bit signed); autopush threshold after this IN is `ap_hit = autopush & ($signed({1'b0, n}) >= isr_need)`, equivalent to `min(32, isr_cnt + n) >= isr_thr` because thresholds are at most 32. This replaces an adder-then-comparator on `ir` with one comparator (stall path).
- `loaded = autopull & osr_ge & ~lane_tx_owned` (OUT's first-stage autopull load when not stalled).

Per-op stall and effects (ISS `op_*`):
- JMP: `taken` = 10:1 mux on `ir[11:8]` of {1, `x_zero`, `~x_zero`, `y_zero`, `~y_zero`, `x_ne_y`, `lin[ir[14:12]]`, `osr_ne`, `to_q`, `lane_flags[0]`}. Cond 2 and 4 decrement X or Y. No stall. `jump = is_jmp & ~illegal & taken`, `target = ir[7:0]`.
- WAIT: `val` = `ir[17:16]` selects `lin[idx]`, `irq[idx]`, `lane_flags[idx[1:0]]`. `hit = val == ir[18]`. `stall = ~hit & ~(tmo & t_zero)`. TO: `hit` → 0; `~hit & tmo & t_zero` → 1. T: `~hit & tmo & ~t_zero` → `t_q − 1`.
- IN: `d` by `ir[18:16]` from {`{24'b0, lin}`, X, Y, 0, `timestamp`}; shift result `in_new`, count `min(32, isr_cnt_q + n)`. With `ap_hit`: `lane_rx_owned` → `err_fifo_own`, ISR and count 0; else `rx_full` → stall; else `rx_push` with `rx_data = in_new`, ISR and count 0.
- OUT: `stall = autopull & osr_ge & ~lane_tx_owned & tx_empty`. `src = loaded ? tx_head : osr_q` (`tx_pop` on `loaded`). Shift gives `out_data`, `out_osr`; `out_cnt = min(32, (loaded ? 0 : osr_cnt_q) + n)`. Second-stage autopull when `autopull & out_cnt >= osr_thr & ~loaded`: owned → `err_fifo_own`; `~tx_empty` → `tx_pop`, OSR ← `tx_head`, count 0; else stays. First-stage owned (`autopull & osr_ge & lane_tx_owned`) also raises `err_fifo_own`, OR-ed into the one pulse (R17). Destinations: 0 `outs`, 1 `oes` (`out_data[7:0]`), 2 X, 3 Y, 4 discard, 5 jump with `target = out_data[7:0]`.
- PUSH: `skip = iffull & ~isr_ge` (no-op, completes). Otherwise own: `lane_rx_owned` → `err_fifo_own`, no change; else `rx_full` → (block ? stall : `err_rx_overflow`, clear); else `rx_push`, `rx_data = isr_q`, clear. Other: `otx_full` → (block ? stall : `err_tx_overflow`, clear); else `otx_push`, `otx_data = isr_q`, clear.
- PULL: `skip = ifempty & ~osr_ge`. Unless skipped: `lane_tx_owned` → `err_fifo_own`, no change; else `~tx_empty` → `tx_pop`, OSR ← `tx_head`, count 0; else block → stall, non-block → OSR ← X, count 0.
- MOV: `v` = source mux on `ir[12:9]` (12 sources, zero-extended: X, Y, ISR, OSR, `lin`, `oes_q`, T, `lane_crc`, `timestamp`, `levels`, `lane_state`, `lane_lsr`); `mov_val = (op == 2) ? bitrev(v) : v ^ {32{op == 1}}`. Destinations 0–6 local; 7, 10, 11 → `mov_we_crc`, `mov_we_state`, `mov_we_lsr`.
- SET: `zext(ir[15:0])` to `outs`, `oes`, X, Y, T.
- ADD: X or Y plus `sext(ir[15:0])`.
- LANE: `lane_op_valid = do_lane`; `lane_op_code = {4{do_lane}} & ir[18:15]`, `lane_op_arg = {4{do_lane}} & ir[3:0]`.
- IRQ: one-hot `onehot = 8'b1 << ir[2:0]`; `irq_set = onehot & {8{do_irq & (iop == 0 | iop == 2 & first)}}`, `irq_clr = onehot & {8{do_irq & iop == 1}}`; op 2 `stall = first | irq[ir[2:0]]`.

`stall` is the OR of each op's stall term qualified by `do_<op>` and `~skip` where applicable; every state update and every FIFO, IRQ, lane, and error output is additionally qualified by `~stall` except the stalled-tick effects (side-set, IRQ op 2 set, WAIT T decrement and TO). `jump = do_jmp & taken | do_out & dst == 5 & ~stall` (the top also masks with `~stall`).

Shared write value. `wval = is_out ? out_data : is_set ? zext(imm16) : mov_val` is the single non-arithmetic write value for X, Y, T, `outs`, `oes`, ISR, and OSR, so each register's next-value mux has few candidates:
- X, Y (3:1): hold, `sum`, `wval`. One 32-bit adder shared by X and Y: `sum = (sel_y ? y_q : x_q) + (is_jmp ? 32'hFFFF_FFFF : sext(imm16))`, `sel_y = is_jmp ? (cond == 4) : ir[18]` (serves ADD X, ADD Y, X--, Y--).
- T (3:1): hold, `t_q − 1`, `wval[15:0]`.
- OSR (4:1): hold, `out_osr`, `pull_word = tx_empty ? x_q : tx_head` (PULL in both outcomes and the OUT second-stage reload), `wval`. Count: hold, `out_cnt`, 0.
- ISR (3:1 plus clear): hold, `in_new`, `wval`; AND-clear for PUSH completion and autopush. Count: hold, `min(32, isr_cnt_q + n)`, 0.
- `outs` (8): hold; side-set `{outs_q[7:2], side[1:0]}` when `exec & first & side[2]`; then `wval[7:0]` for OUT dst 0, MOV dst 4, SET dst 0 (the instruction's write overrides side-set, chip R14). `oes` likewise without side-set.

OUT shifter (rotate-left formulation, `dir = osr_dir`):
- `z = dir ? src : bitrev(src)`; `r = rotl(z, ir[4:0])` (5 explicit stages of 32 × mux2; rotate by 0 is n = 32).
- `out_data = dir ? (r & m) : (src & m)`; `out_osr = dir ? (r & ~m) : bitrev(r & ~m)`.
- Covers `src >> n` (dir 0), `src << n` and `src >> (32 − n)` (dir 1), and n = 32 (data = src, OSR 0) with one rotator. `ir` reaches it only as the rotate selects and `m`; its data inputs depend on flops and `tx_head` alone.

IN shifter (separate rotator, `dir = isr_dir`, `dm = d & m`):
- `pre = dir ? isr_q : bitrev((isr_q & ~m) | dm)`; `r = rotl(pre, ir[4:0])`.
- `in_new = dir ? ((r & ~m) | dm) : bitrev(r)`.
- Dir 0 is `rotr((isr & ~m) | dm, n)` = `(isr >> n) | (d << (32 − n))`; dir 1 is `(isr << n) | dm`; n = 32 gives `d`.

`rotl` and `bitrev` are `automatic` functions in `pe_engine_exec`; the rotator is written as five explicit stages so the `ir[4:0]` selects drive mux levels directly.

Output gating (R7, R12, R13): `lane_op_code`, `lane_op_arg`, `mov_wdata = {32{mov_we_any}} & mov_val`, `irq_set`, `irq_clr`, all `mov_we_*`, pushes, pops, and errors carry a factor of `exec` (a flop function), so they are 0 whenever no instruction executes, whatever `ir` holds (X in simulation before prefill). `rx_data = is_in ? in_new : isr_q` and `otx_data = isr_q` are ungated (don't-care unless pushed, R12). Register enables are written as `if (do_x ...)` so an X `ir` with `exec` 0 holds state.

### Resource summary

| Item | Choice | Size |
|---|---|---|
| Divider | down-counter loaded with DIV, zero-or-one detect | 16 flops, 16-bit decrementer |
| X/Y arithmetic | one shared adder | 32-bit adder + 32 mux2 operand select |
| T | decrementer | 16-bit |
| OUT, IN | two 32-bit rotators with bit-reverse muxes | about 2 × 160 mux2 + about 200 mux2/AND-OR for reversal and masks |
| Counts | two 6-bit saturating adders, one 7-bit subtract for `isr_need` | small |
| MOV source | 12:1 mux, narrower in the high bits (7 sources above bit 15) | about 220 mux2 equivalent |
| `reg_rdata` | 10-source mux, mostly narrow | about 150 mux2 equivalent |

Area estimate: 238 flops × 49 µm² ≈ 11,700 µm², logic about 22,000–28,000 µm², engine total about 34,000–40,000 µm² against the chip plan's 35,000 µm² share. The synthesis trial (chip plan gate 3) replaces this.

### Next-PC timing analysis

Endpoint: SRAM `A_ADDR` (setup below 0 ns). Start: SRAM clock-to-output 5.1 ns at the slow corner. Budget at the 13 ns trial: about 7.9 ns of logic and wire; at 16.67 ns about 11.5 ns. Level counts below assume about 0.35 ns per mux2-class level with moderate load at the slow corner, plus about 0.3 ns of wire each way between macro and logic (logic placed directly above the macro, chip floorplan notes); the trial's numbers supersede them.

| Path from `ir` | Levels after clock-to-output | Estimate (ns) |
|---|---|---|
| OUT dst 5: `ir[4:0]` → select buffering (fanout 32 per stage) → 5 rotator stages → `& m`, dir select → target select (`is_out`) → PC advance select → host-override select → `addr` | about 12 | 5.1 + 4.8 ≈ 9.9 |
| JMP pin cond: `ir[14:12]` → `lin` 8:1 → cond 10:1 on `ir[11:8]` → `jump` → target/increment select → advance → host → `addr` | about 11 | 5.1 + 4.3 ≈ 9.4 |
| IN autopush stall: `ir[4:0]` → `n` → 7-bit compare with `isr_need` → AND FIFO status → `stall` (high fanout) → advance → host → `addr` | about 11 | 5.1 + 4.2 ≈ 9.3 |
| WAIT stall: `ir[15:13]` → 8:1 sources → `ir[17:16]` 3:1 → compare `pol` → tmo term → `stall` → advance → host → `addr` | about 10 | 5.1 + 3.9 ≈ 9.0 |
| IRQ op 2: `ir[2:0]` → `irq` 8:1 → `stall` → … → `addr` | about 8 | 5.1 + 3.2 ≈ 8.3 |

Mitigations taken:
1. Everything that can be computed from flops is: `pc_inc`, `x_zero`, `y_zero`, `x_ne_y`, `osr_ne`, `t_zero`, `isr_ge`, `osr_ge`, `loaded`, `isr_need`, `tick`, `exec`, `first`, `running_end`. `ir` only drives the select inputs of the last mux levels and short decode.
2. The autopush stall uses the precomputed `isr_need` with one comparator on `n`, instead of an adder then comparator on `ir` (one adder delay off a stall path).
3. The OUT rotator is not shared with IN. A shared rotator would put the IN source mux and mask merge (both `ir`-dependent) on the rotator's data inputs; STA would then time an IN-to-target path that never occurs functionally, adding about 1.5 ns to the worst next-PC path. Sharing would save about 1,100 µm² net; timing wins here.
4. The SRAM address host-override select (`host_acc`) and the PC-write select depend only on flops and host strobes, so they resolve before `pc_d` arrives and cost one mux level at the end.
5. `stall` has a large fanout (all register enables and outputs); the address path takes it through one advance select. If the trial shows the buffer tree on `stall` in the top paths, the PC copy is split as a separate, low-fanout `adv_pc` term kept with a `keep` attribute, decided from trial data.

Worst estimated arrival about 9.9 ns against 13 ns: about 3 ns of slack at the trial period and about 6.8 ns at 60 MHz. Fallback if the trial fails (spec Open question): register `ir` (JumpPenalty 1), which needs a spec and bench revision before RTL freeze; not planned.

Other long paths (end at flops or leave the block; checked in the same trial):
- `ir` → IN source mux and mask merge → reverse → rotator → reverse → `in_new` → `rx_data` → RX FIFO storage write: about 13 levels plus the FIFO write mux, about 10.5–11.5 ns. The second-tightest path; the FIFO side is a single write-data mux.
- `ir` → MOV 12:1 → invert/reverse → `mov_wdata` → lane MOV priority and CRC mask → lane flops: about 9 ns.
- `ir` → `wval` → X/Y/OSR/ISR next-value muxes: about 10 ns; the shared adder path (`ir` → operand select → 32-bit add) about 9.5 ns.

## Interface implementation notes

| Port group | Implementation |
|---|---|
| `clk`, `rst_n` | One domain, no crossings. Every flop asynchronously reset; deassertion is synchronous (chip synchronizer). Ports ordered `clk`, `rst_n`, then the rest in both modules. `pe_imem` has no reset; `reload_q` resets to 1 so the first cycle after release reads PC 0 (R13). |
| Host register port | `reg_we`, `reg_off`, `reg_wdata` reach D inputs, `err_cfg`, `err_bad_div`, and the `pc_d` host override. `reg_rdata` is combinational from `reg_off` and flops (start-of-cycle state, R3). Write effects are visible from the next cycle. |
| Host instruction-memory port | `imem_we`, `imem_re`, `imem_idx`, `imem_wdata` drive the SRAM port mux and `en` directly (one-cycle SRAM latency). `imem_rdata` is `u_imem.rdata` zeroed by the registered `imem_rz_q`. |
| Status and errors | `running` = `running_q`. `running_end` = `running_q & ~(stepping_q & tick)`, combinational from flops only, the same signal that gates host writes. Host errors are combinational from strobes and flops in the strobe cycle; instruction errors are combinational from `ir`, `exec`, and start-of-cycle inputs in the executing tick's cycle (R9). |
| Pins | `lin` is used unregistered (start-of-cycle, R6) by JMP cond 6, WAIT src 0, IN src 0, MOV src 4. `out_val` = `outs_q`, `out_oe` = `oes_q` (flops). |
| FIFOs | `tx_empty`, `tx_head`, `rx_full`, `otx_full`, `levels` used in the cycle presented. `tx_pop`, `rx_push`, `rx_data`, `otx_push`, `otx_data` combinational in the executing tick's cycle; at most one `tx_pop` per tick by construction (second-stage reload requires `~loaded`). |
| Lane | Status inputs used in the cycle presented. `lane_op_*`, `mov_we_*`, `mov_wdata` combinational, zero when not asserted. `halt_dis` = `halt_pend_q & running_end`, flops only, independent of the same-cycle op (R15). |
| Shared | `irq`, `timestamp` read in the cycle presented; `irq_set`, `irq_clr` combinational one-hot. |

Timing contract mapping: one clock cycle is one ISS `Engine.cycle`. Flop outputs (`running`, `out_val`, `out_oe`, PC) equal the ISS state before step n; combinational outputs are the effects of step n computed from start-of-cycle state and inputs; host writes in cycle w update D inputs after the cycle's own tick logic (later override in each `always_comb`), which is the ISS's step-then-`host_write` order.

## Key decisions

- Two modules split at the next-PC interface (`stall`, `jump`, `target`) — control and fetch in the top, all `ir` decode and the datapath in `pe_engine_exec`; keeps `pc_q` and `u_imem` at the DUT level for the bench's hierarchical references (spec Verification notes).
- No package; localparam opcodes — avoids compile-order dependence of the block Makefile's wildcard source list.
- Control as independent bits (`running_q`, `stepping_q`, `halt_pend_q`, `reload_q`) rather than an enum FSM — `running` must be a flop output (Interface), and the ISS state is these booleans.
- Divider as a down-counter loaded with DIV, ticking at 0 or 1 — no DIV − 1 subtractor or 16-bit comparator; DIV 0 acts as 1 for free (R1, chip R10).
- `halt_pend_q` one flop, `halt_dis = halt_pend_q & running_end` — implements the w + 1 halt and the step-wins case of R2 and R15 directly.
- SRAM `addr = host_acc ? imem_idx : pc_d`, `en = running_q | reload_q | host_acc` — one address expression for fetch, reload, and reset; `en` independent of `ir` (R5, R13, R14).
- `imem_rz_q` flop for read-while-running zeroing — `running_q` alone is wrong when a step completes in the strobe cycle (R4, R11).
- SHIFTCFG stores 14 bits — only the `0x7F7F` bits exist (R3).
- Shared write value `wval` and one X/Y adder (ADD, X--, Y--) — cuts X and Y to 3:1 next-value muxes and removes one 32-bit adder; these paths end at flops with slack.
- Two rotators in the rotate-left-with-bit-reverse form — one rotator per instruction covers both directions and n = 32; not shared between IN and OUT to keep `ir`-dependent data off the next-PC path (Next-PC mitigation 3).
- Autopush threshold by precomputed `isr_need` — moves the adder off a stall path (Next-PC mitigation 2, chip R16).
- All decode-driven outputs AND-gated by `exec` — outputs known with an X or stale `ir` (R7, R12, R13).
- Bubble-free fetch (JumpPenalty 0) retained — worst estimated next-PC arrival about 9.9 ns of 13 ns (spec Open question); the trial decides.
