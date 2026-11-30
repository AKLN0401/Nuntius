# pe_fifo: word FIFO

## Overview

Synchronous first-in first-out buffer of 32-bit words, used four times in Nuntius (a TX and an RX FIFO per engine; chip spec R9, R16, R19, R25). It has one write port and one read port. Callers arbitrate between producers or consumers outside the block (the chip spec guarantees at most one push and one pop per clock cycle). Every decision uses start-of-cycle state, so a word pushed in a cycle is never visible to a pop in the same cycle.

## Parameters

| Name | Type | Range | Default | Meaning |
|---|---|---|---|---|
| Depth | int | 2, 4 | 4 | Words stored |
| Width | int | 8–32 | 32 | Word width in bits |

Derived: `LevelW = $clog2(Depth + 1)`.

## Interface

| Port | Direction | Width | Description |
|---|---|---|---|
| clk | input | 1 | Clock |
| rst_n | input | 1 | Asynchronous active-low reset |
| push | input | 1 | Write `push_data` this cycle |
| push_data | input | Width | Word to write |
| pop | input | 1 | Remove the head word this cycle |
| head | output | Width | Head word (oldest stored); 0 when empty |
| full | output | 1 | level == Depth |
| empty | output | 1 | level == 0 |
| level | output | LevelW | Number of stored words |

## Timing contract

- Clock `clk`; reset `rst_n` asynchronous active-low (chip-synchronized deassertion). Reset state: empty, level 0, head 0.
- Contract kind: cycle-visible. `head`, `full`, `empty`, and `level` are functions of the stored state only (no combinational path from `push` or `pop`), so they show start-of-cycle values.

## Functional behaviour

R1. A push when `full` is 0 at the start of the cycle stores `push_data` as the newest word at the end of the cycle.
R2. A push when `full` is 1 is ignored, even if a pop happens in the same cycle.
R3. A pop when `empty` is 0 removes the head word at the end of the cycle.
R4. A pop when `empty` is 1 is ignored, even if a push happens in the same cycle.
R5. A push and a pop in the same cycle, neither ignored, leave the level unchanged; the head advances and the pushed word joins the tail.
R6. `head` shows the oldest stored word while not empty and 0 when empty.
R7. Words leave in the order they entered.

## Corner cases

- Push while full, with or without a same-cycle pop: push ignored (R2); a same-cycle pop still removes the head.
- Pop while empty, with or without a same-cycle push: pop ignored (R4); a same-cycle push still stores its word, which becomes `head` in the next cycle.
- Push and pop together at level 1: the stored word leaves, the pushed word becomes head, level stays 1.
- Reset asserted with words stored: the FIFO empties.

## Verification notes

Coverage goals:
- Every level 0 to Depth reached, for Depth 2 and Depth 4.
- Each of push only, pop only, push and pop together, and idle, at each level.
- Push while full with and without a same-cycle pop; pop while empty with and without a same-cycle push.
- Pointer wrap-around: at least 3 × Depth words through the FIFO in one run.
- Reset asserted mid-run while not empty.
- Seeded random push and pop sequences of at least 5,000 cycles, with the seed printed.

## Open questions

## Decisions

- D: Width parameter range 8–32. — rationale: the chip uses 32; 8 lets the bench use readable data patterns; narrower widths are not used and not verified (audit 2026-11-22).
- D: `head` is 0 when empty. — rationale: a defined value lets the ISS and RTL compare every cycle.
