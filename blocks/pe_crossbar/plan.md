# pe_crossbar plan

- Registers: `owner_q[15]` (5 bits) and `insel_q[2][8]` (4 bits), written from `cfg_we`/`cfg_off`.
- Input side: 16 combinational 13:1 muxes (INSEL > 12 maps to 0).
- Output side: per pad, select engine by owner, then logical pin by index; pad flops `uo_q`, `uio_out_q`, `uio_oe_q` capture every cycle.
- No FSM. Structure fixed by the spec.
