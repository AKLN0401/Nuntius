# tt_um_akln0401_nuntius: microarchitecture plan

## Microarchitecture

### Partitioning

One file, `rtl/tt_um_akln0401_nuntius.sv`, holding the reset synchronizer, the instances, and all glue (spec Decision: no separate core module). No package: the only type is a module-local `rd_sel_e`.

| Instance | Module | Parameter overrides | Role |
|---|---|---|---|
| `u_sync` | `pe_sync2` | `Width = 16` | `d = {uio_in, ui_in}`, `q = pad_sync` (R1) |
| `u_host` | `pe_host_spi` | none | SPI target, host bus master |
| `u_engine0`, `u_engine1` | `pe_engine` | none | Each holds its `u_imem` (`pe_imem`) internally |
| `u_lane0`, `u_lane1` | `pe_lane` | `LctStates = LctStates` | Lane e paired with engine e |
| `u_txf0`, `u_txf1`, `u_rxf0`, `u_rxf1` | `pe_fifo` | `Depth = FifoDepth` (`Width` default 32) | TX and RX FIFO per engine |
| `u_xbar` | `pe_crossbar` | none | Pad crossbar with output flops |
| `u_regs` | `pe_chipregs` | `FifoLevelW = FifoLevelW` | ERR, IRQ, TIME, STATUS, LEVELS |

`localparam int FifoLevelW = $clog2(FifoDepth + 1);`. Instances are written out one by one, not in a generate loop, because the fixed names (`u_engine0`, not `g_e[0].u_engine`) are what `src/config.json` and the bench reference. All connections are named. Every sub-block gets `clk` and `rst_n(rst_sync_n)`.

Per-index glue signals are packed `[1:0]` vectors indexed by e (engine/lane/FIFO index), assigned from the explicit instances, so the glue equations below are written once per bit with a `for` inside `always_comb` or as two bit assigns.

### Reset synchronizer (Timing contract)

```
always_ff @(posedge clk or negedge rst_n)
  if (!rst_n) {rst_sync1_q, rst_sync_n} <= 2'b00;
  else        {rst_sync1_q, rst_sync_n} <= {1'b1, rst_sync1_q};
```

Written as two flops with these exact names (the bench references them). `rst_sync_n` is the only reset any other flop sees, including the top's glue flops. Assertion is asynchronous through both flops, so every block, including the crossbar output flops and `u_host.miso_q`, resets in the same instant and all pads go to 0 together.

### Pad slicing (R1, R2)

- `ui_sync = pad_sync[7:0]`, `uio_sync = pad_sync[15:8]`.
- `u_host`: `sck = ui_sync[0]`, `cs_n = ui_sync[1]`, `mosi = ui_sync[2]`.
- `u_xbar.pad_in = {uio_sync, ui_sync[7:3]}` (13 bits).
- `uo_out = {u_host.miso, u_xbar.uo}`; `uio_out = u_xbar.uio_out`; `uio_oe = u_xbar.uio_oe`. All three are flop outputs inside the sub-blocks; the top adds no logic on pads.
- `assign unused_ok = &{1'b0, ena};`.

### Address decode and gating (R3)

From `bus_addr` (`u_host`, combinational from its flops): `region = bus_addr[15:12]`, `sub = bus_addr[11:8]`.

Offset, index, and write-data inputs are driven unconditionally to every block (no gating), so each block's combinational `*_rdata` is valid for whatever address is on the bus; only the strobes are decoded.

| Region | Strobe decode (e = 0, 1) | Index/offset driven | Read value |
|---|---|---|---|
| 0x0, 0x1 | `imem_we[e] = bus_we & region==e`; `imem_re[e] = bus_re & region==e` | `imem_idx = bus_addr[9:2]`, `imem_wdata = bus_wdata` (both engines) | via `rd_sel_q` (below) |
| 0x2, 0x3 | `lct_hit[e] = bus_we & region==2+e`; `tbl_we[e] = lct_hit[e] & ~running_end[e]`; `lct_wr_run[e] = lct_hit[e] & running_end[e]` | `tbl_idx = bus_addr[8:2]`, `tbl_wdata = bus_wdata[9:0]` | `{22'd0, tbl_rdata[e]}` |
| 0x4 | `reg_we[e] = bus_we & region==4 & sub==e` | `reg_off = bus_addr[7:0]`, `reg_wdata = bus_wdata` | `reg_rdata[e]` if `sub` is 0 or 1, else 0 |
| 0x5 | `lane_hit[e] = bus_we & region==5 & sub==e`; `cfg_we[e] = lane_hit[e] & ~running_end[e]`; `lane_wr_run[e] = lane_hit[e] & running_end[e]` | `cfg_off = bus_addr[7:0]`, `cfg_wdata = bus_wdata` | lane `cfg_rdata[e]` if `sub` is 0 or 1, else 0 |
| 0x6 | `xbar_hit = bus_we & region==6`; `u_xbar.cfg_we = xbar_hit & ~|running_end`; `xbar_wr_run = xbar_hit & |running_end` | `cfg_off = bus_addr[11:0]` | `u_xbar.cfg_rdata` |
| 0x7 | `fifo_pg = region==7 & sub==0`; `tx_port[e] = fifo_pg & bus_addr[7:4]==e & bus_addr[3:0]==4'h0`; `rx_port[e] = fifo_pg & bus_addr[7:4]==e & bus_addr[3:0]==4'h4` | — | `rx_port[e]` read: `u_rxf{e}.head` (0 when empty, from the FIFO); everything else 0 |
| 0x8 | `u_regs.cfg_we = bus_we & region==8` | `cfg_off = bus_addr[11:0]` | `u_regs.cfg_rdata` |
| 0x9–0xF | none | — | 0 |

`running_end[e]` is `u_engine{e}.running_end`. The engine does its own running gating for `reg_we` (`err_cfg`) and `imem_we` (`err_imem_wr_run`), so the top passes those strobes ungated. Lane and crossbar debug/reserved offsets need nothing in the top: while halted the sub-block ignores them; while running the top gates the write and raises `lane_wr_run`/`xbar_wr_run` for any offset (R3).

FIFO-port strobes: `tx_wr[e] = bus_we & tx_port[e]`, `rx_rd[e] = bus_re & rx_port[e]`, `rx_pop[e] = bus_pop & rx_port[e]`. Writes to RX ports, reads of TX ports, and `bus_pop` anywhere else decode to nothing.

### Read path (R4)

- `rd_val` (`always_comb`, `unique case (region)` with `default: rd_val = '0`): the read-value column above. Region 0x0/0x1 contributes 0 (the value comes from `rd_sel_q`).
- `typedef enum logic [1:0] {RdReg, RdImem0, RdImem1} rd_sel_e;` `rd_sel_d = (region==0) ? RdImem0 : (region==1) ? RdImem1 : RdReg`.
- Flops, reset `rd_data_q = '0`, `rd_sel_q = RdReg`; both load only when `bus_re`, otherwise hold.
- `bus_rdata`: `unique case (rd_sel_q)` — `RdImem0` → `u_engine0.imem_rdata`, `RdImem1` → `u_engine1.imem_rdata`, `default` → `rd_data_q`. The engine already zeroes `imem_rdata` for a read issued while running, and its SRAM read is one cycle, so the imem value is valid exactly in the cycle after `bus_re` when `u_host` samples it.

### TX FIFO producers and host staging (R5, chip R19)

Per TX FIFO e, with `opush = u_engine{1-e}.otx_push`, `odata = u_engine{1-e}.otx_data`, `full = u_txf{e}.full`:

- State: `stg_valid_q[e]` (1 bit), `stg_word_q[e]` (32 bits); reset 0.
- `stg_hold[e] = stg_valid_q[e] & opush` — staged word waits this cycle.
- `stg_commit[e] = stg_valid_q[e] & ~opush` — staged word leaves this cycle (pushed or dropped).
- `stg_drop[e] = stg_commit[e] & full` — dropped at commit (FIFO full at start of cycle).
- `tx_wr_drop[e] = tx_wr[e] & stg_hold[e]` — second write while one is staged and not committing.
- Next state: `stg_valid_d[e] = stg_hold[e] | tx_wr[e]`; `stg_word_d[e] = (tx_wr[e] & ~stg_hold[e]) ? bus_wdata : stg_word_q[e]`.
- FIFO write port: `push = opush | stg_valid_q[e]` (equals `opush | stg_commit[e]`), `push_data = opush ? odata : stg_word_q[e]`. The FIFO itself ignores the push when full, which implements the drop.
- Consumers: `pop = u_engine{e}.tx_pop | u_lane{e}.tx_pop` (exclusive by ownership; both blocks gate on ownership). `tx_head`, `tx_empty` fan out to engine e and lane e; `u_engine{1-e}.otx_full = full`.

Staged words never reach `level`, so LEVELS and STATUS exclude them without extra logic.

### RX FIFO producers and peek flags (R6, chip R4a)

Per RX FIFO e:

- `push = u_engine{e}.rx_push | u_lane{e}.rx_push`; `push_data = u_lane{e}.rx_owned ? u_lane{e}.rx_data : u_engine{e}.rx_data`. Exclusive by ownership: the engine's `rx_push` carries `~lane_rx_owned`, the lane's carries `attach`.
- `rx_full` to engine e and lane e.
- Peek flag `peek_q[e]`, reset 0: `peek_d[e] = rx_rd[e] ? ~u_rxf{e}.empty : (rx_pop[e] ? 1'b0 : peek_q[e])`. `u_host` never asserts `bus_re` and `bus_pop` in the same cycle; the priority only fixes a definition.
- `pop = rx_pop[e] & peek_q[e]`; `rx_underflow[e] = rx_pop[e] & ~peek_q[e]`.

### Engine and lane cross-connections (R7, R8)

- Engine e: `lin = u_xbar.lin{e}`; `levels = u_regs.levels` (already `{RX1, TX1, RX0, TX0}` zero-extended to 4 bits); `lane_flags/lane_state/lane_lsr/lane_crc/lane_tx_owned/lane_rx_owned` from lane e `flags/lct_state/lsr/crc/tx_owned/rx_owned`; `irq = u_regs.irq`, `timestamp = u_regs.timestamp`.
- Lane e: `lin = u_xbar.lin{e}`; `op_valid/op_code/op_arg = lane_op_*`, `halt_dis`, `mov_we_lsr/crc/state`, `mov_wdata` from engine e.
- `u_regs`: `irq_set0/irq_clr0` from engine 0, `irq_set1/irq_clr1` from engine 1; `running = {u_engine1.running, u_engine0.running}`; `tx_full = {u_txf1.full, u_txf0.full}`; `rx_empty = {u_rxf1.empty, u_rxf0.empty}`; `tx_level0/rx_level0/tx_level1/rx_level1` from the FIFO `level` ports; `status` to `u_host.status`.

### Lane-override merge (R9, chip R14)

Per e: `val[e] = (u_engine{e}.out_val & ~u_lane{e}.drv_mask) | u_lane{e}.drv_val`, `oe[e] = (u_engine{e}.out_oe & ~u_lane{e}.drv_mask) | u_lane{e}.drv_oe`, to `u_xbar.val{e}/oe{e}`. Both sides are flop outputs, so this is two gate levels ahead of the crossbar output flops.

### err_set OR tree (R10)

`err_set[10:0]`, one `assign` per bit:

| Bit | Sources |
|---|---|
| 0 | `err_imem_wr_run` of both engines |
| 1 | `lct_wr_run[1:0]` |
| 2 | `err_cfg` of both engines, `cfg_err_set` of both lanes, `u_xbar.cfg_err_set`, `lane_wr_run[1:0]`, `xbar_wr_run` |
| 3 | `err_illegal` of both engines |
| 4 | `err_bad_div` of both engines |
| 5 | `lane_cfg_set` of both lanes |
| 6 | `err_rx_overflow` of both engines, `rx_overflow` of both lanes |
| 7 | `err_tx_overflow` of both engines, `stg_drop[1:0]`, `tx_wr_drop[1:0]` |
| 8 | `rx_underflow[1:0]` |
| 9 | `u_host.spi_err_set` |
| 10 | `err_fifo_own` of both engines |

Every source is a same-cycle pulse; `u_regs` makes it sticky at the end of the cycle.

### Glue flop count

| Register | Bits |
|---|---|
| `rst_sync1_q`, `rst_sync_n` | 2 |
| `stg_valid_q[1:0]` | 2 |
| `stg_word_q[1:0]` | 64 |
| `peek_q[1:0]` | 2 |
| `rd_data_q` | 32 |
| `rd_sel_q` | 2 |
| Total | 104 |

All reset (control and architectural state per the style guide, and the spec fixes their reset values); no unreset datapath registers.

### Critical timing path at 60 MHz (16.7 ns)

The top adds at most one or two gate levels to paths that start inside a sub-block and end in another. Candidates, longest first:

1. `u_engine{e}` SRAM `A_DOUT` (clock-to-output about 5.1 ns slow corner) → `pe_engine_exec` IN source mux, reverse, rotator → `rx_data` → top RX `push_data` AND-OR (select `rx_owned`, a flop function, so settled early) → `u_rxf{e}` storage D mux. The engine plan estimates 10.5–11.5 ns including the FIFO write mux; with the top's level and engine-to-FIFO wire, about 11–12 ns: roughly 5 ns slack. This is the expected worst top-crossing path.
2. SRAM → exec decode → `otx_push` (or `rx_push`) → top `push_data` select (32-way fanout on `opush`) and `push` OR → FIFO `push_ok`, write-pointer enables, `level_d`. `otx_data` is `isr_q`, so only the select is late. Also `otx_push` → `stg_hold` → `stg_valid_d`, `tx_wr_drop` → `err_set[7]` → `err_q`. About 9–10 ns.
3. `pad_sync` flop → crossbar `insel` 13:1 mux → `lin` → lane step lookup (12–15 levels per the lane plan) → `rx_push`/`rx_data` → top mux → RX FIFO. About 8–9 ns.
4. Host read: `u_host` `addr_q` → 14-bit incrementer → `bus_addr` → region decode and sub-block `*_rdata` (lane `tbl_rdata` through the shared step multiplexer is deepest) → top region mux → `rd_data_q`; and `bus_addr` → engine host override → SRAM `A_ADDR`. About 7–8 ns.

No mitigation is planned beyond the structural choices below (flop-derived selects, ungated offsets). If the trial run shows path 1 or 2 failing, the first remedy is placement of the FIFOs next to the engines, not an added pipeline stage, because a stage would change the cycle-visible contract.

## Interface implementation notes

| Port group | Implementation |
|---|---|
| `clk`, `rst_n` | Ports in TT template order. `rst_n` is used only by the two synchronizer flops; everything else gets `rst_sync_n`. One clock domain; the only crossings are the pad inputs through `u_sync` (2FF, straight from pads, no logic before stage 1). |
| `ui_in`, `uio_in` | Into `u_sync` only. |
| `uo_out`, `uio_out`, `uio_oe` | Direct from sub-block flops (`u_xbar` output flops, `u_host.miso`); registered at the pads, so the reset-to-0 is immediate on assertion. |
| `ena` | Sunk by `unused_ok`, no waiver. |
| Host bus (internal) | Strobes decoded combinationally in the cycle they appear; write effects land at the end of that cycle in the target block (or the staging register); `bus_rdata` is registered except for the imem bypass (R4). This matches the spec's host-action mapping: `bus_we`/`bus_pop` in cycle w act after ISS step w; `bus_re` in r samples start-of-cycle state (before step r). |

Contract is cycle-visible: every top-owned effect is a D-input at the edge ending the strobe cycle, and every read value is combinational from start-of-cycle state, so the top adds no latency beyond what the spec states.

## Key decisions

- Explicit instances, no generate loop — fixed hierarchical names for macro placement and bench references (spec Interface).
- Offsets, indices, and write data driven ungated to all blocks; only strobes decoded — fewer gates and the read mux sees valid `*_rdata` without a separate read-enable path (R3, R4).
- Running gating for LCT, lane, and crossbar writes in the top using `running_end`, imem and engine registers left to the engine — the engine already implements its own gating and errors; duplicating it would double-count `err_set` (R3, R10).
- `rd_sel_q` as a 3-value enum rather than folding imem data into `rd_data_q` — imem data arrives one cycle late from the SRAM, so it must bypass the register (R4).
- `push = opush | stg_valid_q` and the FIFO's own full check implement both push and commit-drop — no separate drop path into the FIFO (R5).
- RX `push_data` selected by `rx_owned` rather than by `rx_push` — the select is flop-derived, keeping the late `rx_push` off the 32-bit mux select on the worst path (R6, timing).
- `u_regs.levels` reused as the engines' `levels` input — identical packing to R7, no duplicate concatenation.
- Peek flag loads on every RX-port read and clears on pop; underflow decided from the flag, not from `empty` at pop time — implements the late-word race (R6, chip R4a).
- All 104 glue flops reset — spec fixes their reset values; no unreset datapath.
