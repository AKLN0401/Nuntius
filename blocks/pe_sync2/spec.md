# pe_sync2: two-flop synchronizer

## Overview

Brings asynchronous pad inputs (`ui_in`, `uio_in`) into the `clk` domain with two flip-flops per bit, as the chip timing contract requires (pad → two-flop synchronizer → crossbar). Each bit is a single-bit signal synchronized independently; the chip never relies on two bits changing in the same cycle except the host SPI pins, whose protocol tolerates it (SCK at most clk/8).

## Parameters

| Name | Type | Range | Default | Meaning |
|---|---|---|---|---|
| Width | int | 1–32 | 1 | Bits synchronized |

## Interface

| Port | Direction | Width | Description |
|---|---|---|---|
| clk | input | 1 | Clock |
| rst_n | input | 1 | Asynchronous active-low reset |
| d | input | Width | Asynchronous input |
| q | output | Width | Synchronized output, a flop output |

## Timing contract

- Clock `clk`; reset `rst_n` asynchronous active-low. Reset state: both stages 0, so `q` is 0.
- Contract kind: cycle-visible. `q` in cycle n+2 equals `d` sampled at the rising edge that ends cycle n (two-cycle latency).

## Functional behaviour

R1. Stage 1 samples `d` at each rising edge of `clk`; stage 2 samples stage 1; `q` is stage 2.
R2. No logic between `d` and stage 1, or between stage 1 and stage 2.

## Corner cases

- Reset asserted mid-run clears both stages immediately (asynchronously).

## Verification notes

- Width 1 and Width 13 (the chip's use: 3 host pins plus 13 protocol pads are separate instances or one 16-bit instance).
- Random `d` changing every cycle; reset asserted between clock edges mid-run, checked before the next edge.

## Open questions

## Decisions

- D: Stages reset to 0. — rationale: the chip reset state treats all pads as 0 until synchronized (ISS sync registers start at 0); the host CS_n reads low for two cycles after reset, which starts no transaction because no SCK edge arrives.
