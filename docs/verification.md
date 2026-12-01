# Verification

## How to read this

This is a solo entry, and no field-programmable gate array (FPGA) board is available yet, so all pre-silicon confidence comes from simulation, formal proof, and checks on the final netlist. The chip has not run in hardware.

I check the chip in layers. Each layer catches a kind of mistake the layer before it cannot. The flow section explains the layers in order and defines each technique when it first appears. The later sections give the details: the method, the results (measured between 2026-11-22 and 2026-11-29; each log's date is in `signoff/results/README.md`), what the tests found, the open items, and how I used AI.

Two terms appear throughout. The register-transfer level (RTL) is the hardware description, written in SystemVerilog. The instruction-set simulator (ISS) is a Python model of the chip, written from the specification and not from the RTL, so the two can catch each other's mistakes.

## Summary

| Layer | Question it answers | Result |
|---|---|---|
| Specification and ISS | What should the chip do, cycle by cycle? | `spec.md` (R1–R28), audited before any RTL; cycle-exact ISS written from it |
| Block benches | Does each block match its model every cycle? | 8 blocks and the top level: `MISMATCHES 0`, no coverage gaps |
| Top-level lockstep bench | Does the whole chip match the ISS on random programs? | 4 configurations, `MISMATCHES 0`, no coverage gaps |
| Mutation testing | Would the benches notice a bug? | 741 of 776 mutants killed; the 35 survivors reviewed as equivalent (2 confirmed by proof) |
| Formal proofs | Does a property hold for every input sequence, not only the tested ones? | Host SPI port, FIFO, and lane proved unbounded (for all time), except `lane_bmc8` (bounded to 8 cycles); open items below |
| Line-code table proofs | Does each line code decode what it encodes, at what clock error? | 7 tables: round trip, run length, clock tolerance, liveness proved |
| Protocol scenarios | Does each protocol work on the chip against an independent decoder? | 50 protocol families; ISS 586 tests, RTL 291 tests; ISS and RTL observables identical |
| Third-party decoding | Does a decoder nobody on the project wrote agree? | sigrok decodes 48 of 50 RTL cases; the 2 others are decoder limits |
| Third-party software | Does unmodified host software drive the chip? | OpenOCD 0.12 scans a two-TAP chain through the chip on the ISS and RTL; Linux 7.3 enumerates and configures the low- and full-speed USB devices over USB/IP, and resolves the chip's address by ARP over a TAP interface (ISS) |
| Margin measurements | Does the chip measure tolerances it can predict? | Every measured boundary equals its derived rule model; RTL subset 7 of 7 equal to the ISS ([margin.md](margin.md)) |
| Code coverage | Which RTL lines does the `test/test.py` suite (29 tests) not reach? | Line 96.1 %, branch 93.6 %, toggle 77.4 % |
| Netlist equivalence | Is the synthesized netlist of the floorplan run 11 design the RTL? | 551 of 552 partitions proved, 0 disproved; the last is too large for induction, not a mismatch |
| Gate-level simulation | Does the final layout's netlist run the protocol suite? | 29 of 29 with zero delay (CI, frozen layout); 29 of 29 with slow-corner delays from a standard delay format (SDF) file (run 11 netlist) |
| Physical sign-off (local LibreLane 3.1, floorplan run 11) | Does the layout meet timing at 60 MHz and pass design-rule checks (DRC) and layout-versus-schematic (LVS) checks? | Slow-corner setup slack +1.096 ns; route DRC 0; LVS 0; antenna 0 |

## The flow

```mermaid
flowchart TD
  spec["Specification + ISS"] --> blocks["Block benches"]
  blocks --> top["Top-level lockstep bench"]
  top --> mut["Mutation testing"]
  top --> formal["Formal proofs and table proofs"]
  top --> proto["Protocol scenarios, sigrok, Linux, OpenOCD"]
  proto --> cov["Code coverage"]
  mut --> net["Netlist equivalence"]
  formal --> net
  cov --> net
  net --> gl["Gate-level and SDF simulation"]
  gl --> phys["Timing and layout sign-off"]
```

1. **Specification and ISS.** Tests need something to compare against. Before any RTL exists, I write the specification and a cycle-exact model from it.
2. **Block and top-level lockstep tests.** In lockstep testing, the RTL and the ISS receive the same random inputs and I compare their outputs every clock cycle. Any difference is a bug in one of them. This catches mistakes in the hardware, but it cannot say whether the tests are strong enough.
3. **Mutation testing.** I put a small bug into the RTL on purpose, such as a swapped operator, and check that the tests fail. A test suite that passes may simply not look. This layer measures how good the tests are.
4. **Formal proofs.** Tests try some inputs. A formal proof checks a rule for all inputs. This catches rare corner cases that random tests miss. The line-code table proofs do the same for the encoding tables.
5. **Protocol scenarios and outside tools.** Matching the ISS shows only that the RTL agrees with my own model. Decoders written from each protocol's standard, sigrok, Linux, and OpenOCD check that the behaviour is also right for the outside world. Margin measurements ([margin.md](margin.md)) then check that the chip measures tolerances I can predict.
6. **Code coverage.** This shows which RTL lines the tests never reached, so I know what remains unchecked.
7. **Netlist equivalence.** The RTL is not what is built. Synthesis turns it into a netlist of gates, and a tool could introduce a fault. Equivalence checking compares the netlist with the RTL.
8. **Gate-level and SDF simulation.** Equivalence checking is partly incomplete (one partition is unproved), and a netlist can behave differently once cell delays apply. Simulating the netlist runs the real protocols on it.
9. **Physical sign-off.** Simulation cannot show that the layout is fast enough or manufacturable. Static timing analysis (STA), DRC, LVS, and antenna checks cover that.

## Specification and ISS

`spec.md` was written first and audited twice for ambiguity before any RTL existed. Each ambiguity was classified as blocking or defaultable; every default taken is recorded in the specification's Decisions. The ISS (`sw/iss.py`) is written from the specification, not from the RTL. One call to `Chip.step()` is one clock cycle, and it is the reference for every later comparison.

## Block benches and the top-level lockstep bench

A testbench (bench) is a simulation program that drives a design and checks its outputs. Each RTL block (`blocks/<block>/`) has its own specification, plan, Python reference model, vector generator, and SystemVerilog bench. The bench replays the model's vectors, compares every cycle with `!==` (so an unknown value, `x`, fails), and reports `MISMATCHES <n>`. Functional-coverage bins are recounted from the device's own signals, and an empty bin fails the run. A bin is one situation the spec names, such as "FIFO full", and the run must reach it.

The top-level bench (`blocks/pe_top`) runs the whole chip in lockstep with the ISS on random programs, random host traffic, and random resets (during a transaction, while idle, and while an engine runs). It runs four configurations of FIFO depth and line-code state count (4/8, 2/16, 4/16, 2/8). Every configuration ends with `MISMATCHES 0` and `COVER_GAPS 0`.

## Mutation testing

Mutation testing changes the design in one small place (a mutant) and runs the tests. If the tests still pass, they would also miss a real bug of that kind. A mutant that the tests fail on is killed.

`blocks/mutate.py` makes 780 single-point mutants of the 8 sub-block RTL files (operator swaps, negated conditions, flipped constants), runs each against its block bench, and runs block survivors again against the top-level bench.

| Block | Mutants | Killed by the block bench |
|---|---|---|
| pe_sync2 | 4 | 4 |
| pe_fifo | 22 | 20 |
| pe_crossbar | 24 | 22 |
| pe_chipregs | 24 | 21 |
| pe_imem | 9 | 5 |
| pe_host_spi | 100 | 99 |
| pe_engine | 378 | 364 |
| pe_lane | 219 | 205 |

Four mutants do not build (they break a parameter guard). The top-level bench kills one more (a reset value in the engine), for 741 killed of 776. Each of the 35 survivors was reviewed and is equivalent: it cannot change any output. They fall into five groups: reductions into lint-only sink signals (10), test pins of the SRAM macro that are ignored while its test mode is off (4), default values that every path overwrites (7), comparisons that saturate to the same value at the boundary (3), and reset values that are overwritten or masked before use (11). The two FIFO survivors were confirmed equivalent by the FIFO proof below, which still passes with each mutant in place. The score is 741 of 741 behaviour-changing mutants (95.5 % of all valid mutants).

## Formal proofs

A formal proof uses a solver instead of test inputs. It shows that a property (a rule such as "the FIFO never overflows") holds for every possible input sequence. A bounded proof covers all inputs up to a fixed number of clock cycles. An unbounded proof covers all time. It works by induction: show that the property holds in the starting state, and that if it holds in any state it still holds after one more cycle. That implies it holds forever.

SymbiYosys with the ABC property-directed reachability engine proves each property for all time (unbounded), except the lane check `lane_bmc8`, which is bounded to 8 cycles. Properties are written from the block specifications. A reach goal (a cover) asks the solver to find a run that reaches an interesting situation. Reaching it confirms that the assumptions do not rule out all behaviour, which would make a proof vacuous.

| Block | Properties proved | Reach goals |
|---|---|---|
| Host SPI port (`blocks/pe_host_spi/formal`) | at least 7 cycles between bus strobes; read and pop never together; bus address equal to a reference model of the address rules at every strobe; word-aligned address; each strobe exactly when the model expects one | 5 of 5 reached |
| FIFO (`blocks/pe_fifo/formal`), depth 2 and 4 | level, full, and empty; drops on push-when-full and pop-when-empty; data order for any word; head is the oldest word. Resets may occur at any time | 6 of 6 reached at each depth |
| Lane (`blocks/pe_lane/formal`), 8 and 16 states | line-code table access (host reads, step lookup, out-of-range writes); one lane step for any table contents: next state, output symbol, shift and count, underrun, events | 12 of 12 reached; 4 injected faults caught |

The host SPI proof assumes the host timing contract of R1 and a reset at start-up only.

## Line-code table proofs

A line code is the rule that turns data bits into line symbols, and the lane applies it from a loaded table. `sw/lct.py` and `sw/lct_more.py` check every table in the line-code library by exhaustive search over the product states of transmitter and receiver. The search shows that the receiver always recovers what was sent (round trip). A failed proof prints a counterexample trace, and broken tables are caught (`sw/test_lct.py`). The tool's step model is itself checked against the ISS lane on random data.

| Table | Round trip | Longest run | Clock tolerance |
|---|---|---|---|
| USB low speed (NRZI and stuffing) | proved, 18 states | 7 symbols | ±6.43 % at 40 clocks per symbol |
| CAN stuffing | proved, 15 states | 5 symbols | ±9.33 % at 60 clocks per symbol |
| CAN stuffing, open drain | proved, 15 states | 5 symbols | ±9.33 % at 60 clocks per symbol |
| HDLC (NRZI and stuffing, flag and abort events) | proved, 16 states | 6 symbols | ±7.78 % at 60 clocks per symbol |
| Manchester | proved, 3 states | 2 symbols | ±21.67 % at 30 clocks per symbol |
| Biphase mark | proved, 6 states | 2 symbols | ±21.67 % at 30 clocks per symbol |
| NRZ (reference) | proved, 1 state | unbounded | none |

The longest run is the most symbols the line can go without an edge, and it sets the clock tolerance. Every table also has a liveness proof (the receiver never gets stuck) and a worst-case stuffing overhead (USB: at most 1 inserted bit in 6). For HDLC, flag detection is checked against all 8,191 data prefixes up to 12 bits.

## Protocol scenarios

A scenario is one complete protocol exchange run on the chip. Each protocol has firmware, a device model, and an independent decoder written from the protocol's standard, never from the firmware. Where no copy of the standard was available, the decoder follows the standard as recalled or a secondary description, and the catalogue in [protocols.md](protocols.md) says so for that row. A scenario runs on the ISS, and the same scenario runs on the RTL under cocotb (a Python framework for driving simulators); the RTL must return the same observables as the ISS. The protocols and the standards behind their decoders are listed in [protocols.md](protocols.md).

Scenario suites: `sw/test_protocols*.py` on the ISS (573 scenario tests; `cd sw && python3 -m unittest` runs them with the assembler, ISS, and prover tests, 674 in all), and `sw/trial/test_*.py` for the three trial protocols (13 tests); `test/test.py`, `test/test_protocols_lane.py`, `test/test_protocols_bitbang.py`, `test/test_protocols_serial.py`, `test/test_protocols_pulse.py`, `test/test_protocols_usbdev.py`, `test/test_protocols_eth.py`, `test/test_protocols_storage.py`, `test/test_protocols_mgmt.py`, `test/test_protocols_1553.py`, `test/test_protocols_biss.py`, `test/test_protocols_dcc.py`, `test/test_protocols_sdi12.py`, `test/test_protocols_arinc429.py`, `test/test_protocols_i3c.py`, `test/test_protocols_quad.py`, `test/test_protocols_sbus.py`, `test/test_protocols_usbfs.py`, the ten `test/test_protocols_{usbpd,spacewire,rc5,sirc,ltc,irig,microwire,unio,psi5,ppm}.py`, and `test/test_trial_*.py` on the RTL (29 + 8 + 4 + 20 + 14 + 5 + 10 + 10 + 9 + 15 + 20 + 14 + 7 + 8 + 9 + 13 + 6 + 14 + 10 + 7 + 7 + 6 + 7 + 4 + 5 + 8 + 10 + 8 + 4 tests). Forty-five of the 50 families were added after the RTL was finished, in firmware only.

sigrok is an open-source signal decoder. The RTL pin waveforms are also decoded by sigrok, whose decoders share no code with the project: 48 of 50 cases decode to the expected data, and the 2 others are limits of the PS/2 and LIN decoders (details in [protocols.md](protocols.md)).

Two bridges put a stock Linux kernel on the other end of the ISS. `sw/interop/usbip_dev.py` is a USB/IP server (USB packets carried over a network): Linux attaches it with its own client (vhci-hcd), and each request block becomes the packets a host controller sends, with every reply checked against the turnaround window and any data packet longer than the room left reported as an overflow, as a host controller reports babble. `sw/interop/eth_tap.py` joins the 10BASE-T ARP responder to a TAP interface through the Manchester encoder and the independent decoder. Logs: `sw/interop/usbip_linux_low.log`, `sw/interop/usbip_linux_full.log`, `sw/interop/eth_linux.log`. The kernel runs in a virtual machine; the chip side is the ISS, which the RTL matches cycle for cycle.

Corner cases covered in the main suite include receive resynchronization with the line period off by ±3 % across synchronization modes, edges, jump widths, and phases; every sticky error; host partial words; reset during a run; and a walk through every line-code state.

## Code coverage

Code coverage records which lines, branches, and signal toggles of the RTL the tests execute. Code that no test runs is unchecked. Verilator measured the RTL suite (`test.py`): line 96.1 %, branch 93.6 %, toggle 77.4 %. About 40 reachable lines are not reached by that suite (engine single-step, some configuration errors, some lane operations).

## Netlist equivalence

Synthesis turns the RTL into a netlist of standard cells, and I want proof that it did not change the function. Equivalence checking does this without simulation: eqy, a tool in the Yosys suite, splits the design into partitions, and for each partition it proves that the RTL and the netlist compute the same outputs from the same inputs. A partition is the logic that drives one group of outputs, together with all the inputs and registers it depends on. Small partitions are easy to prove, and large ones can exceed what the solver can do.

`signoff/eqy/run.sh` checks the synthesized netlist against the RTL with eqy. Standard cells become their Liberty functions (the cell library's logic descriptions), the SRAM macros are black boxes on both sides, and the RTL side follows the same synthesis passes as the flow so that recoded state machines get matching names. 551 of 552 partitions are proved equivalent and none are disproved. Three settings close six partitions that eqy's defaults leave open:

- Induction depth 12 instead of 4.
- `amend` on each instruction memory's enable net, so a partition that drives the SRAM pins includes the enable logic instead of taking the enable as a free input.
- The same for engine 0's SRAM write-enable gate, whose output net synthesis leaves unnamed on both sides, so the script names it before amending it.

The one unproved partition, engine 0 divider bit 1, is not a mismatch but a partition too large to prove. About 900 netlist flip-flops have no matching RTL name (synthesis stores some inverted, because they reset to 1 and the cell resets only to 0), so eqy cannot cut the design at them and merges every output that depends on them into one partition of 1,045 output bits and 2,128 input bits. Induction to depth 12 neither finds a mismatch nor closes: its step starts from states that reset cannot reach. Two further attempts did not close it. Re-matching the inverted flip-flops to their RTL registers did not split the partition, and a whole-chip sequential miter from reset (`signoff/eqy/seq_552/`, ABC PDR) ran 4 hours without converging. The logic in this partition is exercised only by the gate-level simulations below, which run the 29 tests of `test/test.py` on the same netlist.

## Gate level

Gate-level simulation runs the same protocol tests on the netlist instead of the RTL. The standard delay format (SDF) file adds each cell's delay, so the simulation can show timing-dependent faults.

The protocol suite (`test/test.py`, 29 tests) runs on the gate-level netlist with zero-delay cell models in Tiny Tapeout CI (`gl_test`, 29 of 29, frozen layout) and with cell delays from the SDF file at the slow corner (`signoff/sdf/`). The floorplan run 11 netlist passes 29 of 29 with slow-corner SDF delays (120 minutes). Icarus Verilog applies SDF cell delays but not setup and hold checks, and the SDF run leaves out interconnect delays and the SRAM timing arcs, which Icarus cannot parse in reasonable time; timing closure rests on static timing analysis.

## Physical sign-off

The Tiny Tapeout continuous-integration (CI) flow builds the layout from source on each push; on the first frozen layout it passed gds, precheck, and the gate-level test. The tag `hw-freeze` marks the current floorplan, which passes gds, precheck, and the gate-level test (29 of 29) in CI, with slow-corner setup slack +2.483 ns. Its first CI run failed precheck on two 0.52 µm power pins and on filler layers in the die art; both were fixed without changing the logic or the placement. The current floorplan (run 11) was run locally with LibreLane 3.1 in the CI source-file order: slow-corner (`nom_slow_1p08V_125C`) setup slack is +1.096 ns at 60 MHz, 6.6 % of the 16.667 ns period, which implies a slow-corner maximum frequency of about 64.2 MHz; typical setup slack is +7.06 ns and fast +10.36 ns; worst hold slack is +0.078 ns (fast corner); route DRC 0; LVS 0; antenna 0 (detailed-routing antenna repair, 10 iterations). 24,036 standard cells at 41.3 % standard-cell utilization (53.3 % including the SRAM macros). The static power-grid checker counts about one million unconnected shapes on the intermediate grid, before the flow adds the via stack over the SRAM pins; the final grid is connected (worst IR drop 0.7 mV, 0.06 %), and LVS confirms it. The slow corner also reports 3,830 maximum-slew warnings and 19 maximum-capacitance warnings (22 across corners), which the Tiny Tapeout flow does not treat as failures; static timing uses those slews, but cell delays beyond the characterized slew range are extrapolated, so slow-corner setup slack is the main physical risk.

## Floorplan and die art

Both SRAM macros are placed with orientation FS, mirrored about the die's vertical axis at x = 14.60 um and x = 1295.96 um. The die art has two blocks, neither with pins or power. `nuntius_cat` is a picture of Sprint, my host family's cat, on Metal2 (dithered, 200 by 312 pixels at 1.35 um) with Metal1 and Activ filler to hold the global density minimums, and the name "KHOI NGUYEN" on Metal3 under it, in one block at the die centre. `nuntius_art` is the line "NUNTIUS  JS PROTOCOL EMULATOR CHALLENGE 2027" on Metal3 between the two SRAMs at the bottom edge. The generator is `art/make_art.py`; positions are in `src/config.json`.

## Findings the tests produced

- **Top-level bench, first run:** 201 mismatching cycles per configuration, both from the bench: the ISS read unloaded instruction memory as 0 where the RTL model returns X, and the vector generator ran a program in a halted engine. The generator now loads every word and asserts no fetch outside loaded words. The RTL was correct.
- **Mutation:** one mutant (a reset value in the engine) survived its block bench and was killed only by the top-level bench.
- **`fifo_own`** failed on the RTL and not on the ISS: a lane left enabled in the scenario filled its FIFO during the real host latency, which the ISS does not model. The scenario now halts that engine; the RTL was correct.
- **USB transmit** failed on the RTL: data words were sent after the engine started, each costing a host read, so the lane underran on the first byte. The scenario now prefills the FIFO. Earlier, the same latency showed that a byte-per-word USB feed underruns, so streaming scenarios pack four bytes per word.
- **Congestion** in the first routing runs was traced to the line-code read multiplexers and the synthesis strategy. The host read of a line-code table now returns 0 while its lane is enabled (R8), and synthesis used `SYNTH_STRATEGY` `AREA 0`; the current floorplan uses `DELAY 0`, which also has fewer cells and gives more slow-corner setup slack.
- **sigrok** showed that the I2C target firmware, when stretching the clock, drove the first data bit after releasing SCL: SDA changed while SCL was high, which a bus reads as a repeated START. The firmware now sets the bit while SCL is held low, and the bus model fails any target SDA change while SCL is high.
- **The margin predictor** showed that the first written receive-tolerance rule was wrong on the fast side (an edge within one period of the last is ignored, so the span is N + 1 symbols); the measured boundaries matched only after the rule was corrected.
- **Slow-corner setup** failed in the first CI run (−1.23 ns) because CI routes only to Metal4; registering the host bus address, with timing-driven placement and a global-routing setup margin, fixed it.
- **Linux as the USB host** found two defects the specification-written host models had passed, because those models issue only the requests the firmware was written for. The low-speed device stalled SET_CONFIGURATION, so Linux left it unconfigured; the firmware now accepts configurations 0 and 1, and Linux configures it. The full-speed device ignored wLength, so Linux's 9-byte read of the configuration descriptor overflowed and enumeration failed; the firmware now answers that read with an 8-byte and a 1-byte packet, and the host model fails over-long packets as a host controller does.

## Open items

- Equivalence: the unproved partition, and a separate proof of the state-machine recoding, which did not converge.
- The ARP responder answers only broadcast requests.
- Formal: the lane bit timer and counter values are not proved; the host SPI and lane proofs do not include a reset during a run (the FIFO proof does).
- Three reset-value mutants are equivalent only because later logic masks them; a bench check of the state right after reset would make this explicit.
- A host FIFO write during a WS2812 LED-boundary pop stalls the engine for about 200 clocks on the RTL (the ISS host write takes one cycle). The scenario avoids it; the cause is not confirmed.
- FIFO depth 2 is allowed by the specification, but four scenarios whose line rate needs a refill sooner than the host's roughly 900 clocks per word stall at that depth. The chip uses depth 4.
- The chip has not run in hardware yet. An FPGA build is planned.

## Use of AI

I built the design with Claude Code (Anthropic), and I directed the work. I set the goals, made each architectural decision, and approved changes such as the congestion and timing fixes. The AI did the following:

- **Specification and ISS.** Drafted `spec.md` and the ISS, and ran the ambiguity audits.
- **Block RTL and benches.** Built the blocks through a phased workflow with separate agents: a specification auditor, a planner, an RTL generator, a testbench generator, a mismatch judge, debuggers, and an auditor. The testbench generator never reads the RTL or the plan, so the bench is an independent oracle. The RTL generator never reads the model. A judge decides, for each mismatch, whether the RTL, the bench, or the specification is at fault. Debuggers keep an edit only if the mismatch count does not increase.
- **Verification beyond simulation.** Wrote the mutation runner, the formal property wrappers, the equivalence and SDF scripts, and the line-code prover, and ran them.
- **Chip-level tests, tooling, and documentation.** Wrote the protocol firmware, device models, decoders, the assembler, and these documents.
- **Flexibility trial.** Ran the draw and implemented the three drawn protocols (firmware, device models, checkers, tests). I fixed the rules and the pool before the draw.

Controls against AI error: the specification is audited before generation; tests and RTL come from separate contexts; protocol decoders are written from the standards, independent of the firmware under test; each block ends with a fresh-context audit; mutation testing measures whether the benches detect faults; formal proofs check properties for every input; and a block is not done until lint is clean, mismatches are zero, and coverage gaps are zero. Limits: an AI-written test can share a misreading of the specification with the AI-written RTL. Decoders written from the published standards, formal properties written from the block specifications, and mutation testing reduce that risk but do not remove it.
