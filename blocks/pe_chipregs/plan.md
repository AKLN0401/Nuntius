# pe_chipregs plan

- Flops: `err_q[10:0]`, `irq_q[7:0]`, `irq_hclr_q[7:0]` (pending host clear), `time_q[31:0]`.
- Next-state equations straight from spec R1–R3; STATUS, LEVELS, and the read mux combinational.
- No FSM. Structure fixed by the spec.
