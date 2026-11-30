![](../../workflows/gds/badge.svg) ![](../../workflows/docs/badge.svg) ![](../../workflows/test/badge.svg) ![](../../workflows/fpga/badge.svg)

# Nuntius: one chip that speaks many protocols

By Khoi Nguyen, for the Jane Street open-source protocol-emulator ASIC competition. The chip is built for the Tiny Tapeout IHP CMOS5L shuttle and uses 8x4 tiles.

## The idea

Devices talk over wires using protocols: agreed rules for what the bits on the wire look like. UART, I2C, and USB are examples. Most chips build each protocol into their hardware. Nuntius builds in none. It has two small processors (I call them engines) that drive the chip's pins at 60 MHz and run one instruction per clock, so the timing of every edge is exact. A protocol is a program that a computer loads into the chip over SPI. A new protocol needs a new program, not a new chip.

Because the program controls timing exactly, the chip can also test how robust a link is. It can send bits a little too fast or too slow, sample a bit early or late, or break one rule of the protocol on purpose, then find where the other device stops working. This is called margin testing.

## What it can do

- **50 protocol families.** These range from UART and I2C to USB, which Linux accepts as a real 1.5 and 12 Mbit/s device, and 10 Mbit/s Ethernet. Only 5 were planned when the hardware was designed. The other 45 were added later as programs, with no hardware change. Full list: [docs/protocols.md](docs/protocols.md).
- **A random test it could not prepare for.** After the hardware was frozen, a public random number chose three protocols from a list fixed in advance: Qi, HDMI-CEC, and SD bus mode. All three work as programs alone ([results](docs/flexibility_trial_results.md)).
- **Margin plots.** The plot below shows where a UART link passes and fails as the bit length (T) and the sampling time (S) change. I calculated the dashed boundary before measuring, and all 990 measured points fall on the correct side. More measurements: [docs/margin.md](docs/margin.md).
- **Encoding tables that are proved correct.** Many protocols change the bits before sending them (USB, for example, flips the line for every 0). The chip does this with a small lookup table, and a script proves for each table that the receiver gets back exactly what was sent.

![UART link shmoo: chip transmit bit period against sample offset, measured cell by cell, with the derived pass region drawn dashed](docs/img/shmoo_uart.svg)

## Try it

`make demo` runs nine protocols (UART, I2C, CAN, 1-Wire, JTAG, low- and full-speed USB, Ethernet ARP, and Qi) on a Python model of the chip and checks each one. It takes about ten seconds and needs only Python 3.

## How I checked it

The chip has not been manufactured yet, so every result here comes from simulation, mathematical proof, or analysis tools. The model in the table is a Python simulator of the chip that is exact to the clock cycle (the ISS); the RTL is the hardware description in SystemVerilog.

| Check | Result |
|---|---|
| Tests comparing each block, and the whole chip, against the model | 0 mismatches |
| Bugs inserted on purpose, to see if the tests catch them | 741 of 741 caught |
| Formal proofs that the SPI port, FIFO, and lane always behave correctly | all proved |
| Encoding tables | 7 of 7 proved |
| Protocol tests | 50 families; 586 tests on the model and 291 on the RTL give the same results; sigrok decodes 48 of 50 |
| Unmodified software using the simulated chip | OpenOCD (JTAG); Linux USB and Ethernet ARP |
| Random three-protocol trial | 3 of 3 pass |
| Lines and branches of RTL run by the tests | 96.1 % and 93.6 % |
| Gate netlist matches the RTL (eqy) | 551 of 552 parts proved, none different ([why not 552](docs/verification.md#netlist-equivalence)) |
| Gate-level simulation with slowest-case delays | 29 of 29 pass |
| Timing at 60 MHz, slowest corner | +1.096 ns to spare; no layout rule errors (DRC), layout matches circuit (LVS) |

The hardware is frozen at tag `hw-freeze`. Logs for each row are in [signoff/results/](signoff/results/). Method, open items, and how I used AI: [docs/verification.md](docs/verification.md).

## Power

Estimated from gate-level simulation of the final netlist: OpenSTA reads every signal change from the simulation plus the extracted wire capacitance, at the typical corner (1.2 V, 25 °C, 60 MHz). Core only; pad power is not included.

| Protocol | Line rate | Power | Above idle |
|---|---|---|---|
| Idle (clock running, engines stopped) | | 14.0 mW | |
| UART transmit | 115,200 baud | 14.8 mW | +0.8 mW |
| SPI master, mode 0 | | 14.5 mW | +0.5 mW |
| I2C | 400 kHz | 14.5 mW | +0.5 mW |
| Low-speed USB transmit | 1.5 Mbit/s | 14.1 mW | +0.1 mW |
| Manchester (the 10BASE-T line code) | 10 Mbit/s | 14.0 mW | +0.0 mW |

Most of the 14 mW is the clock: all 3,166 flip-flops are clocked every cycle (about 10 mW) and the clock tree takes 3.9 mW, so a protocol adds under 1 mW, mostly instruction-memory reads. Clock gating would be the way to cut it. Each measurement window also includes setup and readback, which understates the protocol's share, most for USB and Manchester. Details and commands: [signoff/power/results.md](signoff/power/results.md).

## Layout

The two memory blocks (SRAMs) sit in the bottom corners. My cat is in the middle, drawn in the Metal2 layer.

![Full die](docs/img/layout_die.png)

<img src="docs/img/layout_cat.png" alt="Die art: the cat on Metal2 with the name on Metal3" width="400">

Closer in. Left: placed flip-flops and gates with everything above Metal1 hidden; the bands between the rows are power rails. Right: one NAND2 gate, with two PMOS transistors in the n-well at the top and two NMOS below. The red strips are the polysilicon gates. The standard cells and SRAM are from the IHP CMOS5L open PDK (IHP PDK Authors, Apache License 2.0).

<img src="docs/img/layout_cells.png" alt="Placed standard cells, layers above Metal1 hidden" width="520"> <img src="docs/img/layout_nand2.png" alt="One NAND2 gate" width="240">

## Where things are

| Path | Contents |
|---|---|
| [docs/info.md](docs/info.md) | How the chip works, its registers and instructions, and how to use it |
| [docs/protocols.md](docs/protocols.md) | Every protocol, its standard, and what it uses on the chip |
| [docs/margin.md](docs/margin.md) | Margin testing |
| [docs/verification.md](docs/verification.md) | How it was checked |
| [spec.md](spec.md) | The chip specification |
| `src/` | The hardware (SystemVerilog) and the layout flow settings |
| `blocks/` | Each hardware block with its spec, tests, and proofs |
| `sw/` | Assembler, chip model (`iss.py`), protocol programs (`examples/`), and margin tester |
| `test/` | Simulations of the hardware and of the final gate netlist |
| `signoff/` | Final checks of the netlist |

## Quick start

```
cd sw
python3 -m unittest                      # model, proofs, protocols, assembler
python3 lct.py                           # prove the encoding tables
python3 -m margin.report                 # margin sweeps on the model
python3 asm.py examples/uart_tx.asm      # assemble an example program
cd ../test && make -B                    # hardware simulation (needs cocotb and Icarus Verilog)
```

To run a program on the chip: assemble it, write it to the chip's instruction memory over SPI, choose which pins it uses, set the clock divider, and start the engine. Details: "How to test" in [docs/info.md](docs/info.md).
