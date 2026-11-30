# tt_um_akln0401_nuntius: chip top level

## Overview

The Tiny Tapeout top module of Nuntius (chip spec `../../spec.md`). It synchronizes reset and pads, instantiates the finished blocks, and holds the glue between them: the host-bus address decode and registered read path, the halted-only write gating of chip R4 and R8, the four FIFOs with their producer and consumer multiplexers and the host TX staging register of chip R19, the RX FIFO peek-and-pop of chip R4a, the lane-override merge of each engine's logical outputs, and the error-set collection. The chip spec and the ISS `Chip` class (`../../sw/iss.py`) are the normative behaviour; this spec fixes only how the blocks are wired.

Instantiated blocks (each finished, with its own spec): `pe_sync2` (`../pe_sync2`), `pe_host_spi` (`../pe_host_spi`), `pe_engine` ×2 (`../pe_engine`, each with its `pe_imem`), `pe_lane` ×2 (`../pe_lane`), `pe_fifo` ×4 (`../pe_fifo`), `pe_crossbar` (`../pe_crossbar`), `pe_chipregs` (`../pe_chipregs`).

## Parameters

| Name | Type | Range | Default | Meaning |
|---|---|---|---|---|
| FifoDepth | parameter int | 2, 4 | 4 | Words per FIFO (chip spec); passed to each `pe_fifo` `Depth` and to `pe_chipregs` `FifoLevelW = $clog2(FifoDepth + 1)` |
| LctStates | parameter int | 8, 16 | 8 | LCT states per lane (chip spec); passed to each `pe_lane` |

The TT flow uses the defaults; the bench overrides them with `-P`. Other values are an elaboration error raised by the sub-blocks.

## Interface

TT standard ports (chip spec Interface), in the TT template order: `ui_in[7:0]`, `uo_out[7:0]`, `uio_in[7:0]`, `uio_out[7:0]`, `uio_oe[7:0]`, `ena` (unused, sunk lint-clean as `assign unused_ok = &{1'b0, ena};`, no waiver), `clk`, `rst_n`. Instance names are fixed, because `src/config.json` macro placement uses hierarchical paths: `u_sync`, `u_host`, `u_engine0`, `u_engine1` (each holding its `pe_imem`), `u_lane0`, `u_lane1`, `u_txf0`, `u_txf1`, `u_rxf0`, `u_rxf1`, `u_xbar`, `u_regs`.

## Timing contract

- One clock `clk`. Reset: a two-flop synchronizer (`rst_sync1_q`, `rst_sync_n`) asserted asynchronously by the pad `rst_n` and released through two flops; every block's `rst_n` is `rst_sync_n`. `rst_sync1_q` loads 1'b1 each cycle; both reset to 0.
- Reset state of top-owned registers: staging valid 0 and word 0 per TX FIFO, peek flags 0, read register 0, read select none.
- Reset numbering for lockstep: the bench changes the pad `rst_n` just after rising edge e0; `rst_sync1_q` sets at e0 + 1 and `rst_sync_n` at e0 + 2, so block flops first leave reset at e0 + 3 and ISS cycle 0 is the cycle after e0 + 2. On assertion all pad outputs go to 0 at once; the ISS shows all-0 pads in every cycle where the internal reset is asserted at the compare point. Assertions last at least one clock.
- Host assumption: CS_n is high at reset release and stays high, with no SCK activity, for at least 8 `clk` cycles after the pad `rst_n` rises (the synchronizers hold 0 during reset, and `pe_host_spi` ignores input until it sees CS_n high).
- Contract kind: cycle-visible against the ISS `Chip` co-simulated with the `pe_host_spi` block model for the host pins. The pads `uo_out`, `uio_out`, `uio_oe` are compared every cycle.
- Host action mapping (from the block specs): a `bus_we` or `bus_pop` in cycle w corresponds to an ISS `host_write` / `host_pop` after step w; a `bus_re` in cycle r to an ISS `host_peek` before step r (after step r − 1).

## Functional behaviour

R1. Pads in: one `pe_sync2` (`u_sync`) of width 16 synchronizes `{uio_in, ui_in}` into `pad_sync`; `ui_sync = pad_sync[7:0]`, `uio_sync = pad_sync[15:8]`. Host pins: `sck = ui_sync[0]`, `cs_n = ui_sync[1]`, `mosi = ui_sync[2]`. Crossbar `pad_in = {uio_sync[7:0], ui_sync[7:3]}`.
R2. Pads out: `uo_out[6:0]` = crossbar `uo`, `uo_out[7]` = host `miso`, `uio_out` and `uio_oe` = crossbar. `ena` is unused.
R3. Address decode of `bus_addr` (regions by `bus_addr[15:12]`, engine or lane index e):
  - 0x0, 0x1: instruction memory of engine e = region, index `bus_addr[9:2]`: `bus_we` → engine `imem_we`; `bus_re` → `imem_re`. Addresses with `bus_addr[11:10]` ≠ 0 alias (ISS uses `addr & 0x3FF`).
  - 0x2, 0x3: LCT of lane e = region − 2, index `bus_addr[8:2]` (ISS `addr & 0x1FF`): `bus_we` → lane `tbl_we` only if engine e `running_end` is 0, otherwise `lct_wr_run`; reads return `tbl_rdata` zero-extended.
  - 0x4: engine e = `bus_addr[11:8]` if 0 or 1 (others reserved): `reg_we`/`reg_off = bus_addr[7:0]`; reads return `reg_rdata`.
  - 0x5: lane e = `bus_addr[11:8]` if 0 or 1: `cfg_we` only if engine e `running_end` is 0, otherwise `cfg_err` for any offset, debug and reserved included; `cfg_off = bus_addr[7:0]`; reads return `cfg_rdata`. While halted, debug and reserved offsets are ignored without error (lane R1).
  - 0x6: crossbar, `cfg_off = bus_addr[11:0]`: `cfg_we` only if neither engine's `running_end` is 1, otherwise `cfg_err` (any offset).
  - 0x7: FIFO ports, decoded only when `bus_addr[11:8]` = 0: e = `bus_addr[7:4]` if 0 or 1 and `bus_addr[3:0]` the port: 0x7000 TX0, 0x7004 RX0, 0x7010 TX1, 0x7014 RX1 (R5, R6); the rest of 0x7000–0x7FFF reads 0 and ignores writes.
  - 0x8: chip registers, `cfg_off = bus_addr[11:0]`.
  - 0x9–0xF and reserved sub-ranges: reads 0, writes ignored without error.
R4. Read path: in a `bus_re` cycle the decoded read value (combinational from start-of-cycle state, except instruction memory) loads `rd_data_q`, and `rd_sel_q` (none, imem0, imem1) loads the region; both hold in cycles without `bus_re`. In the next cycle `bus_rdata` is that engine's `imem_rdata` if `rd_sel_q` is imem, otherwise `rd_data_q`. Reads have no side effects. Reads of lane, engine, crossbar, and chip registers return stored state whatever `running` is; instruction-memory reads return 0 while running, which the engine does, and LCT reads return 0 while that lane is enabled, which the lane does. A `bus_pop` to any address other than an RX port is ignored.
R5. TX FIFO e producers: engine (1 − e) `otx_push`/`otx_data` and a one-word host staging register. A host `bus_we` to the TX port of e loads the staging register (valid, word) at the end of its cycle. In each cycle with the staging register valid and no `otx_push` into FIFO e (`otx_push` marks only accepted pushes, so a dropped non-blocking PUSH does not delay the staged word), the word pushes into FIFO e if FIFO e is not full at the start of the cycle, otherwise it is dropped with `tx_overflow` in that commit cycle; either way the staging register empties. A host TX-port write in cycle w is dropped with `tx_overflow` only if the staging register is valid at the start of w and does not commit in w; if it commits in w, the new word is staged (chip R19; matches the ISS, which applies the write after step w). TX FIFO e consumers: engine e `tx_pop` or lane e `tx_pop` (exclusive by ownership); `tx_head`, `tx_empty` to both, `otx_full` of engine (1 − e) = FIFO e full.
R6. RX FIFO e producers: engine e `rx_push`/`rx_data` or lane e `rx_push`/`rx_data` (exclusive by ownership); `rx_full` to both. Consumer: the host. One peek flag per RX FIFO: every `bus_re` to the RX port of e loads it with FIFO e not empty and returns `head` (0 when empty). A `bus_pop` to that port pops FIFO e if the peek flag is set, otherwise raises `rx_underflow` in the `bus_pop` cycle; the flag clears at the pop. Writes to the RX port and reads of the TX port do nothing (read 0).
R7. Engine e connections: `lin` = crossbar `lin_e`; `levels` = {RX1, TX1, RX0, TX0} FIFO levels zero-extended to 4 bits; lane status and controls to and from lane e; `irq` and `timestamp` from `pe_chipregs`; `irq_set`/`irq_clr` to `pe_chipregs`.
R8. Lane e connections: `lin` = crossbar `lin_e`; `halt_dis`, `op_*`, `mov_*` from engine e; FIFO ports per R5, R6.
R9. Effective outputs of engine e: `val_e = (out_val & ~drv_mask) | drv_val`, `oe_e = (out_oe & ~drv_mask) | drv_oe` (lane override, chip R14), to the crossbar.
R10. `pe_chipregs` inputs: `err_set` = OR of every source in ERR bit order — [0] engine `err_imem_wr_run`; [1] LCT write gated (R3); [2] engine `err_cfg`, lane `cfg_err_set`, crossbar `cfg_err_set`, lane or crossbar write gated (R3); [3] engine `err_illegal`; [4] engine `err_bad_div`; [5] lane `lane_cfg_set`; [6] engine `err_rx_overflow`, lane `rx_overflow`; [7] engine `err_tx_overflow`, staging drop (R5); [8] `rx_underflow` (R6); [9] host `spi_err_set`; [10] engine `err_fifo_own`. `running` = engines' `running`; FIFO status and levels from the FIFOs; `status` to the host block.

## Corner cases

- A host TX-port write in cycle w is staged at the end of w; from w + 1 it pushes in the first cycle with no engine `otx_push` into that FIFO. A staged word is invisible to LEVELS, STATUS, and PULL until it commits (chip R19).
- Host read of an empty RX FIFO while the lane pushes in the same cycle: the peek sees empty, the host gets 0, and the pop raises `rx_underflow` and leaves the new word (chip R19, R4a).
- LCT, lane, and crossbar writes in the cycle a single step completes are accepted (`running_end`).
- Reset asserted mid-run: every block resets; instruction memory contents are not relied on after reset (the simulation model keeps them, silicon may not), so the bench reloads every address it will execute or read.

## Verification notes

- Chip-level lockstep against the ISS: the vector generator drives raw pads (host SPI transactions at pin level and protocol pads) and runs the ISS `Chip` cycle by cycle. Protocol pads go to the ISS, which holds the 2-flop synchronizer internally. Host pins go to the `pe_host_spi` block model (`../pe_host_spi/tb/model.py`) through the same 2-cycle delay and reset-to-0 as `pe_sync2`, so the model sees in cycle n the pad value of cycle n − 2. Each cycle the model receives `status` (the ISS STATUS before the step) and `bus_rdata` (the ISS `host_peek` result, one cycle after `bus_re`) and returns the strobes (mapped to ISS calls per the Timing contract) and `miso`. The bench compares `uo_out[6:0]`, `uo_out[7]` (against the model's `miso`), `uio_out`, and `uio_oe` every cycle.
- Internal compare: each cycle the bench also compares ERR, IRQ, and the four FIFO levels through hierarchical references `u_regs.err_q`, `u_regs.irq`, `u_txf0.level`, `u_rxf0.level`, `u_txf1.level`, `u_rxf1.level`. After every directed and random program it reads back over SPI and compares with the ISS: STATUS, ERR, IRQ, LEVELS, engine and lane debug registers, and a drained RX FIFO. TIME is excluded. A PULL loopback checks staged TX words.
- Pad environment, identical for ISS and RTL: `uio_in[n]` = `uio_out[n]` if `uio_oe[n]`; else 0 if the bench pulls low; else the bench-driven value if the bench drives; else 1 (pull-up). Loopback is a bench option only, `uio_out[n − 1]` to `uio_in[n]` for n = 1–7.
- Parameters: all four (FifoDepth, LctStates) combinations for the directed suite; (4, 8) and (2, 16) for random programs.
- Coverage: every address region read and written, including reserved region-0x7 offsets and aliased instruction-memory and LCT addresses; a second host TX write while one is staged (a directed 256-instruction PUSH-other program at DIV 1 with a PULL consumer) and a staged word dropped at commit on a full FIFO; staged-word invisibility in LEVELS and STATUS; reads of every region while running (imem 0, the rest state); reserved decode (regions 0x9–0xF, index ≥ 2 in regions 0x4 and 0x5, region-0x7 non-port offsets, TX-port reads, RX-port writes); writes in the cycle a single step completes for LCT, lane, crossbar, imem, and engine registers; reset mid-run and reset release with the 8-cycle host quiet period; gated writes while running for LCT, lane, crossbar, instruction memory, engine registers; the TX staging race with PUSH other; RX peek-and-pop with empty and non-empty FIFOs and the late-word race; every ERR source reaching ERR; directed protocol programs (UART TX and RX loopback, SPI master mode 0, I2C start/stop open drain on a `uio` pad, a lane NRZI/bit-stuff TX), plus random programs for both engines.
- Simulation includes the SRAM model with `-DSIM`; lint includes the black-box stub.

## Open questions

## Decisions

- D: Glue lives in the top module, not a separate core module. — rationale: it is wiring plus a staging register, two peek flags, and a read register; one more level of hierarchy adds no clarity.
- D: Audit round 1 defaults taken (2026-11-22, 0 blocking, 15 defaultable): parameters exposed for bench overrides; TX staging waits for a cycle without engine push and drops a second write with `tx_overflow` (chip R19 and the ISS amended); reads of all non-imem regions return state while running; any lane-page write while running sets `cfg_err` (chip R4 amended); region 0x7 decoded only at `bus_addr[11:8]` = 0 (ISS amended) and imem/LCT aliasing stated in chip R3; reset state and numbering, host quiet period, imem undefined after reset; read select, peek flags, and error-pulse timing; lockstep bench interfaces, internal compares, and the uio loopback and pull-up environment. Items touching ISS behaviour were checked against `sw/iss.py`. — rationale: each is the simplest rule that keeps RTL and ISS cycle-identical.
- D: Audit round 2 defaults taken (2026-11-22, 0 blocking, 12 defaultable): staging drop only when the staged word does not commit in the write cycle, and `otx_push` marks accepted pushes only (both checked against `sw/iss.py` and the engine RTL); read registers hold without `bus_re`; staging race and imem-after-reset wording; fixed hierarchical compare names; pad environment with self read-back and pull-up; added coverage goals; parameter range, `ena` sink, and pad slice names. Chip spec R8 (reads while running, `running_end` acceptance) and R9 (TX overflow at commit) amended; pe_engine `otx_push` description and strobe-spacing decision corrected. — rationale: review proposals, ISS-consistent.
