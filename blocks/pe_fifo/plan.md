# pe_fifo: microarchitecture plan

## Microarchitecture

One module, `pe_fifo` in `rtl/pe_fifo.sv`. No FSM and no package: the block's control is a read pointer and a level counter, which are too small to warrant a state enum or a separate control module.

Structure: a circular buffer of `Depth` entries, each `Width` flops, with a read pointer and a stored level. The write pointer is derived, not stored.

Localparams:
- `PtrW = $clog2(Depth)` (1 for Depth 2, 2 for Depth 4).
- `LevelW = $clog2(Depth + 1)` (2 for Depth 2, 3 for Depth 4).

State (all reset to 0):

| Register | Width | Meaning |
|---|---|---|
| `mem_q[Depth]` | Width each | Storage entries |
| `rd_ptr_q` | PtrW | Index of the head entry |
| `level_q` | LevelW | Number of stored words; drives `level` directly |

Flop count at Depth 4, Width 32: 128 storage + 2 pointer + 3 level = 133.

Combinational control (all from start-of-cycle state plus `push`/`pop`):
- `full = (level_q == LevelW'(Depth))`, `empty = (level_q == '0)`.
- `push_ok = push & ~full`, `pop_ok = pop & ~empty` (R1–R4).
- `wr_ptr = rd_ptr_q + level_q[PtrW-1:0]`, truncated to PtrW bits; wraps naturally because Depth is a power of two (spec range 2, 4). When `level_q == Depth` the result aliases `rd_ptr_q`, but `push_ok` is 0 then, so no write occurs.
- `level_d`: `level_q + 1` when `push_ok & ~pop_ok`, `level_q - 1` when `pop_ok & ~push_ok`, else `level_q` (R5). Use sized literals (`LevelW'(1)`).
- `rd_ptr_d = rd_ptr_q + PtrW'(pop_ok)` (wraps naturally).

Datapath:
- Write: entry `i` loads `push_data` when `push_ok && wr_ptr == PtrW'(i)`; otherwise holds. One labelled generate loop `g_entry` with one `always_ff` per entry (async reset to `'0`, enable-style load).
- Read: `head = empty ? '0 : mem_q[rd_ptr_q]` — a `Depth`:1 mux of `Width` bits followed by a `Width`-bit AND with `~empty` (R6). Synthesis may fold the gate into the mux selects; either form is fine.
- Simultaneous push and pop with neither ignored: `0 < level_q < Depth`, so `wr_ptr != rd_ptr_q`; the write and the head advance touch different entries (R5, R7).

## Interface implementation notes

| Port group | Implementation |
|---|---|
| `clk`, `rst_n` | Single clock domain, no crossings. Asynchronous active-low reset on every flop; deassertion assumed synchronous (chip synchronizer). Port order: `clk`, `rst_n`, then the rest. |
| `push`, `push_data` | Sampled at the clock edge; `push` qualified by `~full` from the current-state decode. `push_data` goes only to the entry D inputs. |
| `pop` | Sampled at the clock edge; qualified by `~empty`. |
| `head` | Combinational from `mem_q`, `rd_ptr_q`, and `level_q` only. |
| `full`, `empty` | Combinational decode of `level_q`. |
| `level` | Direct output of `level_q`. |

Cycle-visible contract: every output is a function of flop outputs only; `push` and `pop` reach flop D inputs and nothing else, so no input-to-output combinational path exists and outputs show start-of-cycle values. A pushed word becomes visible on `head` the cycle after the push at the earliest (spec overview, corner case "pop while empty with push").

Reset state: `mem_q` all 0, `rd_ptr_q` 0, `level_q` 0, hence `empty` 1, `full` 0, `level` 0, `head` 0 (timing contract).

## Key decisions

- Circular buffer with read mux, not a shift-toward-head register — area: each storage bit needs only a hold/load 2:1 enable mux plus one shared `Width`-bit `Depth`:1 read mux, whereas a shift FIFO needs a 3- to 4-input mux on every storage bit (hold, shift, load, clear). Area is the binding constraint; the extra read-mux depth is negligible at 60 MHz.
- Store `level_q` and `rd_ptr_q`, derive `wr_ptr` — `level` is an output, so storing it avoids a pointer subtraction; the same 5 flops as a rd/wr pointer pair with wrap bit (which would need 6), and `wr_ptr` costs one PtrW-bit adder.
- `full` and `empty` decoded from `level_q`, not registered — saves 2 flops (~98 um^2 per instance); the decode is a few gates and still satisfies the no-input-path rule (timing contract).
- `head` gated to 0 by `~empty` rather than clearing entries on pop — 32 AND gates versus adding a clear term to every entry's load logic (R6, spec decision "head is 0 when empty").
- All storage flops reset to 0, datapath included — caller requirement for a defined state compared every cycle by the chip-level ISS; with the gate on `head` this is not strictly needed for R6, but it keeps every flop defined and costs only reset-flop area.
- No elaboration-time parameter check — Depth outside {2, 4} (non-power-of-two) would break pointer wrap; the spec range restricts it, and the repo style avoids defensive code.
- No clock gating in RTL — the per-entry load is written as an enable; any clock-gate insertion is the flow's choice.

## Decision: storage flops are reset (audit 2026-11-22)

`sg13cmos5l_stdcell` has no flop without reset: every flop cell is `dfrbp`, `dfrbpq`, or a scan variant with reset (`sg13cmos5l_stdcell.lef`). Unreset storage would map to the same reset cells with reset tied off, so resetting `mem_q` costs no area and keeps state defined.
