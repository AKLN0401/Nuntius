# Margin testing

## The idea

A margin is the distance between normal operation and the point where a link stops working. A UART (universal asynchronous receiver-transmitter) link is a good example. Both ends agree on a bit period of 512 clocks. If the sender runs a little slow, the receiver still reads every bit. If it runs too slow, the receiver samples the wrong bit and the frame fails. The slowest period that still works, compared with 512, is the margin.

A shmoo plot is a pass/fail map over two stress settings, such as bit period and sample time. It is the standard picture in chip testing. Here I apply it to a protocol link: Nuntius measures margins with its own firmware on the frozen hardware design, with no external instrument (all measurements so far are in simulation, since the chip is not manufactured yet). The firmware that emulates a protocol also stresses its timing, injects faults whose effect is proved, and counts bit errors at full line rate.

"Derived before measured" means I calculate each pass/fail boundary from the protocol's rules first, then measure, then compare. A plot alone cannot show that it is right. A boundary that was predicted and then found in the same place is evidence that both the prediction and the measurement are correct.

Each mode is firmware, line-code tables, and a host driver (`sw/margin/`). In one sentence each:

- M1 stresses the rate: it changes the transmit bit period, and the drift of that period along a packet, until a receiver stops decoding.
- M2 scans the sample point: it moves the receive sample phase across the bit, which is an eye scan (a map of where a bit can be read safely) without analogue hardware.
- M3 injects certified faults: each fault is proved to break exactly one named rule of the standard, and I check how the receiver responds.
- M4 calibrates itself: the chip's own receiver tolerance is measured in loopback and compared with the tolerance predicted from its line-code table.
- M5 counts bit errors: it sends a pseudo-random binary sequence (PRBS) at line rate and counts the words that arrive wrong.

The full sweeps run on the instruction-set simulator (ISS), the Python model of the chip. The register-transfer-level (RTL) hardware simulation runs a subset of boundary cells in both directions and matches the ISS on every cell it runs. All clock counts are at 60 MHz.

| Mode | What it measures | Resolution |
|---|---|---|
| M1 Rate and drift | Range of transmit bit period, and of period drift along a packet, that a receiver still decodes | 1 clock (engine bit-bang), 1/32 clock (dithered lane) |
| M2 Sample point | Range of receive sample phase over which a transmitter's bits decode: an eye scan without analogue hardware | 1 clock |
| M3 Certified faults | Response of a receiver to a fault that is proved to break exactly one named rule of the standard | one symbol |
| M4 Self-calibration | The chip's own receiver tolerance, measured in loopback, against the tolerance predicted from its line-code table | 1 clock |
| M5 Bit-error rate | Word errors in a PRBS at line rate, with injected errors to confirm the counter | 1 word |

## M1 and M2: rate, drift, and sample point

The device under test here is a UART receiver model with a known tolerance that I can derive by hand. An instrument that reads a known device correctly is evidence for its readings of unknown ones. I measured three receiver models: A samples at the centre of 16 sub-samples, B samples off centre, and C samples at the centre of 8. The nominal bit period is 512 clocks (117 kbaud).

The derivation is in the docstring of `sw/margin/uart.py`, and `rx_limits` and `eye_limits` compute the boundaries from it. For a receiver that detects the start bit up to delta clocks late, the slowest period is limited by the stop bit and the fastest by data bit 7. One input to the formula comes from a measurement: delta, the receiver's detection phase, is read from one run at nominal settings (`sw/margin/plot.py:28`). Everything else comes from the model.

| Model | Derived period range (clocks) | Measured | Tolerance |
|---|---|---|---|
| A, 16x centre | 484..540 | 484..540 | −5.47 % / +5.47 % |
| B, 16x off centre | 477..533 | 477..533 | −6.84 % / +4.10 % |
| C, 8x centre | 488..544 | 488..544 | −4.69 % / +6.25 % |

Measured equals derived at every start phase tried (three per model). The boundary moves by up to 2 clocks with phase, and both models move together.

### Two axes at once

The chip transmits at bit period T, the device echoes the bits back, and the chip samples the echo at offset S. Device A with echo edges 16 clocks late gives a shmoo. The text grid below is a coarse illustration: `#` means the frame decodes, `.` means it fails, T runs across in clocks, and S runs down.

```
T:  476 ... 548 in steps of 4
S     476 480 484 488 ... 536 540 544 548
  0    .   .   .   .  ...  .   .   .   .
 32    .   .   #   #  ...  #   #   .   .
 ...
511    .   .   #   #  ...  #   #   .   .
```

The derived pass region is T in (484, 540) and S in (16, 511), and the measurement is the same. The empty row at S = 0 comes from the echo delay: a sample in the first 16 clocks sees the previous bit.

The figure in the README uses a finer grid: 30 values of T (468 to 555 in steps of 3) by 33 values of S, which is 990 cells. Every cell is measured and none disagrees with the derived region. `python3 -m margin.plot` redraws it and takes about 3 minutes.

### Fine rate

The lane's bit period is an integer number of clocks, which is a step of 2.5 % for low-speed USB at 40 clocks. To get finer steps, I restart the lane once per symbol with loop lengths dithered by a 32-bit pattern. The period resolution becomes 1/32 clock (0.08 %), at the cost of about one clock of added edge jitter. The next table is low-speed USB (universal serial bus) through a device decoder that resynchronizes on every edge:

| Receiver | Derived (clocks) | Measured last pass (1/32 clock) | Range |
|---|---|---|---|
| Chip lane 1 (loopback, P = 40) | 37.625..42.857 | 1204..1368 = 37.625..42.750 | −5.94 % / +6.88 % |
| Edge-resynchronizing device decoder | 37.143..42.857 | 1193..1372 = 37.281..42.875 | −6.80 % / +7.19 % |

Measured equals a rule model that applies the dither pattern edge by edge, in all four boundaries. The continuous derivation is the limit without dither. Dither moves a boundary by less than 1/N clock, where N is the code's longest run without a transition (7 for USB NRZI, so 0.143 clock).

### Drift

Drift means the bit period changes by d/32 clock on every bit, centred on nominal, so a packet sweeps through a range of periods. The table gives the first failing d:

| Code | Period | Symbols | d > 0 measured / model | d < 0 measured / model |
|---|---|---|---|---|
| USB NRZI | 40 | 103 | 4 / 4 | 4 / 4 |
| CAN stuffing | 60 | 74 | 6 / 6 | 6 / 6 |
| Manchester | 60 | 64 | 12 / 12 | 16 / 16 |

## M3: certified fault injection

A fault is a minimal change to a certified transmit table, or, for the end-of-packet width, to the engine program. The receive side stays the clean table, as a conforming device would implement it. The certifier that proves the clean tables (`sw/lct.py`) runs again on the faulty one. Independent rule checkers (stuffing bound, mid-bit transition, end-of-packet width) also run, and each returns the input sequence that reaches the violation. A fault is accepted only if exactly one cause fails. A fault that breaks nothing, or two rules, is rejected. Each accepted fault therefore carries a machine-checked statement of the rule it breaks and a counterexample.

| Fault | Cause found by the certifier |
|---|---|
| USB: drop the 2nd stuff bit | stuffing bound: 8 equal symbols |
| USB: one extra 0 after the 2nd stuff bit | round trip: receiver emits a bit never sent |
| USB: stuff after five 1s | round trip |
| USB: stuff after seven 1s | stuffing bound: 8 equal symbols |
| USB: invert one line symbol | round trip: one decoded bit flips |
| USB: stuff bit is a 1 (no transition) | stuffing bound |
| USB: stuff after every stuff (K = 0) | liveness: the transmitter can insert symbols forever |
| USB: end of packet one bit time (40 clocks) | EOP width |
| USB: end of packet three bit times (120 clocks) | EOP width |
| CAN: drop the 2nd stuff bit | stuffing bound: 6 equal symbols |
| CAN: stuff after four equal bits | round trip |
| CAN: stuff after six equal bits | stuffing bound |
| Manchester: flip the first half of bit 20 | no mid-bit transition |
| Manchester: flip the second half of bit 20 | no mid-bit transition |
| Manchester: opposite polarity for bit 20 | round trip: one decoded bit flips |

Rejected candidates are a change to a table entry no input reaches and a K rewritten with its clean value (both break nothing), and K = 0 with a stuff bit that has no transition (two causes). The RTL transmits every accepted fault, and the independent decoder reports the named violation at the named position. The sigrok USB decoder also flags the stuffing and CRC faults.

## M4: the chip's receiver against its proof

Lane 0 transmits at period T and lane 1 receives at period P on the same chip. The line-code proof gives the longest run N. With the receiver's resynchronization rule, N predicts the receive range without simulation.

| Code | P | Longest run N | Predicted T range | Measured |
|---|---|---|---|---|
| USB NRZI | 40 | 7 | 38..42 | 38..42 |
| USB NRZI | 200 | 7 | 188..214 | 188..214 |
| CAN stuffing | 200 | 5 | 184..219 | 184..219 |
| Manchester | 100 | 2 | 84..124 | 84..124 |

Writing the predictor found an error in the first draft of the rule: the fast side is not symmetric with the slow side. An edge within one period of the last taken edge is ignored. On the fast side the span is therefore N + 1 symbols when the code allows a one-symbol run before a run of N. The slow side is Tmax = P + floor((S − 1)/N). Manchester decodes again at T = 126..144, aliased onto the half-bit, so boundaries are searched outward from nominal.

## M5: bit-error counting at line rate

The CRC unit fed with zeros is a Galois linear-feedback shift register. With a primitive polynomial and a non-zero seed it generates a maximal-length sequence: PRBS7, PRBS15, and PRBS31 with the bit order of ITU-T O.150. Engine 0 generates the sequence and corrupts one word in K. Engine 1 regenerates it independently and counts mismatching words. An interrupt aligns the two engines, and they are connected inside the chip.

| Sequence | Bits per word | Words per second | Inject every | Compared | Injected | Counted |
|---|---|---|---|---|---|---|
| PRBS31 | 32 | 1.875 M | none | 10,099 | 0 | 0 |
| PRBS31 | 32 | 1.875 M | 97 | 10,099 | 104 | 104 |
| PRBS31 | 32 | 1.875 M | 1000 | 10,099 | 10 | 10 |
| PRBS15 | 28 | 2.143 M | none | 10,099 | 0 | 0 |
| PRBS15 | 28 | 2.143 M | 97 | 10,099 | 104 | 104 |
| PRBS15 | 28 | 2.143 M | 1000 | 10,099 | 10 | 10 |

Both run at 60 Mbit/s. A host-fed PRBS15 stream of 3,200 bits through the USB loopback has no errors from 37.625 to 42.688 clocks per bit, and 33 to 100 % word errors outside that range. A slipped bit shifts every later bit, so the boundary is a cliff, at the place the rule model puts it.

## How to run

```
cd sw
python3 -m unittest margin.test_margin margin.test_faults margin.test_m5 margin.test_feasibility
python3 -m margin.report         # M1, M2, M4 sweeps (about 2 minutes)
python3 -m margin.fine_report    # fine rate, drift, PRBS
python3 -m margin.plot           # redraws the UART shmoo figure (about 3 minutes)
cd ../test && make -B SIM_BUILD=sim_build_margin COCOTB_TEST_MODULES=test_margin   # RTL subset, 7 tests
```

## Limits

- Rate and sample point are set between runs. The lane period is writable only while its engine is halted.
- Dithered fine rate adds about one clock of edge jitter. A rate shmoo at fine resolution states it as a confound.
- Fine-rate packets are limited to about 100 symbols by the 256-word instruction memory, and lane slots to 95 clocks.
- The instruction set has no XOR, so the on-chip counter counts word errors. Bit-error counts come from the host-fed stream.
- The RTL runs a subset of each sweep (boundary cells in both directions). The full sweeps run on the ISS, which the RTL matches cycle for cycle.
- The derived boundary uses one measured input, the receiver detection phase delta from a nominal run.
- All devices here are models. Measurements of real devices need the hardware build.
