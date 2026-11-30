![](../../workflows/gds/badge.svg) ![](../../workflows/docs/badge.svg) ![](../../workflows/test/badge.svg) ![](../../workflows/fpga/badge.svg)

# Nuntius: one chip that speaks many protocols

Most chips that talk to other devices have each protocol built into their hardware, so they can only speak the protocols their designers planned for. Nuntius has no protocol built in. It learns them as programs, so it can speak a protocol that was not invented, or not chosen, when the chip was made.

By Khoi Nguyen, for the Jane Street open-source protocol-emulator ASIC competition. Built for the Tiny Tapeout IHP CMOS5L shuttle (8x4 tiles). Not manufactured yet: every result below comes from simulation, mathematical proof, or analysis tools.

<p>
  <img src="docs/img/sprint.jpg" alt="Photo of Sprint, my host family's cat" width="300">
  <img src="docs/img/layout_cat.png" alt="The same cat drawn in the chip's Metal2 layer, with the name on Metal3" width="300">
</p>

*Left: Sprint, my host family's cat. Right: the same picture drawn in metal at the centre of the chip.*

**Project page, with an interactive 3D model of the layout:** [akln0401.github.io/portfolio/projects/nuntius](https://akln0401.github.io/portfolio/projects/nuntius/index.html)

## Highlights

- **50 protocol families on hardware designed around 5.** The other 45 were added later as programs, with no hardware change.
- **A random test after the hardware was frozen.** A public random number picked three protocols from a list fixed in advance: wireless charging (Qi), TV remote control over HDMI (HDMI-CEC), and SD cards. All three pass, with the hardware unchanged.
- **Real software accepts it.** In simulation, unmodified Linux sets the chip up as a USB device, and OpenOCD, a standard debugging tool, uses it as a JTAG adapter.
- **Proved, not only tested.** Several blocks and all seven library encoding tables have mathematical proofs that hold for every input, not only the inputs the tests tried.
- **Ready for layout.** 60 MHz timing met with 1.096 ns to spare at the slowest corner; DRC and LVS clean.

## The idea in one minute

Devices talk over wires using protocols: agreed rules for what the voltage on a wire should do. UART, I2C and USB are examples.

Nuntius has two small processors, which I call engines, that switch the chip's pins on and off. Each engine runs one instruction per clock at 60 MHz, so the time of every edge on a pin is known exactly; I call this cycle-exact. A protocol is a program that a computer loads into the chip over SPI. A new protocol needs a new program, not a new chip.

Because the program controls timing exactly, the chip can also test how robust a link is: send bits a little too fast or slow, read them a little early or late, or break one rule on purpose, and find where the other device stops working. This is called margin testing.

## The random test

A chip that can learn any protocol should handle one its designer did not prepare. To test this fairly, I first fixed the rules and a list of candidate protocols the chip had not yet run, and committed them. After the hardware was frozen, a public random number (the drand beacon, round 34331812) picked three from the list.

| Drawn protocol | What it is used for | Result |
|---|---|---|
| Qi | Wireless phone charging | PASS |
| HDMI-CEC | TVs and players controlling each other over HDMI | PASS |
| SD bus mode | Talking to SD memory cards | PASS |

Each passed on the hardware design and on the final gate-level circuit, and sigrok, an open-source decoder that shares no code with this project, decoded each one without warnings. Rules: [docs/flexibility_trial.md](docs/flexibility_trial.md). Results and timeline: [docs/flexibility_trial_results.md](docs/flexibility_trial_results.md).

## How the chip works

```mermaid
flowchart LR
  host["Host computer"] -- "SPI: load programs, move data" --> port["Host port"]
  port --> mem["Instruction memory (SRAM)"]
  port <--> fifo["FIFOs (data in and out)"]
  mem --> eng["Engine: runs the program"]
  fifo <--> eng
  eng <--> lane["Lane: encoding table, CRC, bit timer"]
  eng <--> xbar["Crossbar"]
  lane <--> xbar
  xbar <--> pins["Chip pins"]
```

There are two copies of everything from the memory to the lane, one per engine.

- **Host port.** A computer writes programs, settings and data into the chip over SPI, a simple 4-wire serial link.
- **Instruction memory.** Each engine has its own 256-word SRAM for its program.
- **Engine.** A tiny processor with 11 instructions (wait for a pin, shift bits out, jump, and so on). Every instruction takes a fixed number of clock ticks, so the timing of a program is known before it runs.
- **Lane.** Helper hardware next to each engine for fast protocols: a shift register, a CRC unit (the checksum many protocols add to each packet), a bit timer that follows a sender whose clock is slightly off, and an encoding table (explained below).
- **FIFOs.** Small queues (first in, first out) that carry data between the host and each engine.
- **Crossbar.** A switch that connects any engine signal to any pin.

Full details: [docs/info.md](docs/info.md). The complete rules the hardware must follow: [spec.md](spec.md). Every protocol: [docs/protocols.md](docs/protocols.md).

## See it work

A screenshot of the Surfer waveform viewer showing a simulation of the real hardware design (RTL). The top rows are the chip's pins; the bottom row, `pc_q`, is the program counter of engine 0, so you can see the program stepping while the pins move.

UART sending the byte 0xA5. The line (`uo_0`) idles high, drops for the start bit, sends the 8 data bits lowest bit first (1,0,1,0,0,1,0,1), then the stop bit. `pc_q` steps between 04 and 05: the two-instruction loop that sends one bit.

![UART in Surfer](docs/img/surfer_uart_tx_115200.png)

<details>
<summary><b>Four more waveforms: I2C, SPI, USB, Manchester</b></summary>

Pin names: `uo_*` are output pins, `uio_out_*` and `uio_oe_*` are the value and output-enable of a two-way pin, and `uio_in_*` and `ui_in_*` are what the chip reads. The test bench runs its clock at 20 ns instead of the chip's 16.67 ns (60 MHz), so every time on these axes is 1.2 times longer than on the real chip; the number of clock cycles is the same.

I2C at 400 kHz: the start of a write to the device at address 0x50. I2C wires are open-drain: the chip pulls a line low by turning its driver on (`uio_oe_*` = 1) and otherwise lets a resistor pull it high; `uio_in_*` is the level on the wire. Line 1 is the clock (SCL), line 0 is the data (SDA).

![I2C in Surfer](docs/img/surfer_i2c_400khz.png)

SPI, mode 0: chip select (`uo_2`) goes low, the clock (`uo_1`) pulses 8 times, and the chip sends 0xA5 on MOSI (`uo_0`) while reading 0x5A on MISO (`ui_in_3`). Each bit is read on a rising clock edge.

![SPI in Surfer](docs/img/surfer_spi_master_mode0.png)

Low-speed USB: one data packet on the two wires D+ (`uio_out_0`) and D− (`uio_out_1`), which always carry opposite levels while the chip drives them (`uio_oe_0` = 1).

![USB in Surfer](docs/img/surfer_usb_tx.png)

Manchester, the Ethernet 10BASE-T line code: every bit has an edge in its middle, so the receiver can recover the clock from the data. Here `pc_q` stays at 01 the whole time: the lane's encoding table sends every bit while the engine only waits (technique 2 below). It runs at 10 Mbit/s on the 60 MHz chip.

![Manchester in Surfer](docs/img/surfer_manchester_10mbit.png)

sigrok decodes these simulations as 0xA5 (UART), a write of 0x12 and 0x34 to 0x50 with acknowledges (I2C), 0xA5 out and 0x5A in (SPI), and a DATA0 packet with a correct CRC16 (USB). `signoff/sigrok/surfer_shots.py` takes the screenshots.

</details>

## Try it in ten seconds

`make demo` runs nine protocols (UART, I2C, CAN, 1-Wire, JTAG, low- and full-speed USB, Ethernet ARP and Qi) on the chip model and checks each one. It needs only Python 3.

## Three new techniques

### 1. Protocols as cycle-exact programs

- **What:** every protocol is software running on the engines, not hardware.
- **Why:** a protocol nobody planned for can be added after the chip is made.
- **How:** instructions take fixed time, so I can count clocks to get exact bit timing. A Python model of the chip (the instruction-set simulator, or ISS) runs the same programs, so I can develop and test them without the hardware.
- **Evidence:** the hardware was designed around five protocols (UART, SPI, I2C, low-speed USB and 10 Mbit/s Manchester). 45 more protocol families were later added as programs, with no hardware change, and the random test above passed 3 of 3.

### 2. Encoding as a table, and a proof that each table is correct

- **What:** many protocols change the bits before sending them. USB, for example, flips the line for every 0 and adds an extra bit after six 1s so the receiver never loses track of time. On Nuntius, this encoding is not fixed hardware: it is a small lookup table (a state machine) the host loads into the lane.
- **Why:** a new encoding is new table contents, not new hardware, and the engine is free for other work.
- **How:** a script (`sw/lct.py`) tries every possible state of the transmitter and receiver together and proves the receiver always gets back exactly what was sent. It also works out the longest stretch without an edge, and from that how much clock error the receiver can tolerate.
- **Evidence:** 7 tables in the library are proved: USB, CAN (two forms), HDLC, Manchester, biphase mark, and plain NRZ as a reference. The clock tolerance predicted by the proof equals the tolerance measured on the chip model. Some protocols build their own tables in their programs; those are tested, not proved.

### 3. Margin boundaries worked out before measuring

- **What:** a margin test runs a link many times while changing timing, and marks each run pass or fail. The result is a shmoo plot: a map of where the link works.
- **Why:** a plot alone does not tell you whether it is right. If the pass/fail boundary is predicted from the protocol's rules first, the measurement checks the prediction.
- **How:** for each test I wrote down a formula for the boundary from the standard, then let the chip's firmware sweep the timing, then compared.
- **Evidence:** in the UART plot below, the chip sends to a model of a UART receiver at bit length T and reads the echo back at time S. All 990 points fall on the predicted side of the dashed line. One input to the formula, the receiver's reaction delay, is taken from a single run at normal settings. The points come from the chip model (the ISS); the hardware simulation agrees on the subset it ran. More: [docs/margin.md](docs/margin.md).

![UART link shmoo: chip transmit bit period against sample offset, measured cell by cell, with the derived pass region drawn dashed](docs/img/shmoo_uart.svg)

## How I checked it

The RTL is the hardware description, written in SystemVerilog. The ISS is the Python model of the chip, written from the specification, not from the RTL, so the two can catch each other's mistakes.

| Check | The question it answers | Result |
|---|---|---|
| Lockstep tests | Does the hardware do exactly what the model does, clock by clock, on random programs? | 0 mismatches, for each block and the whole chip |
| Mutation testing | If I put a small bug into the hardware on purpose, do the tests notice? | 741 of 776 bugs caught. I checked the other 35 by hand: none can change any output, and 2 of these are also proved |
| Formal proofs | Does a rule hold for every possible input, not only the tested ones? | Host port and FIFO: proved. Lane: proved, except one check limited to 8 clock cycles and the values of its bit timer and counter. The host-port and lane proofs do not include a reset in the middle of a run |
| Encoding tables | Does the receiver always recover what was sent? | 7 of 7 library tables proved |
| Protocol tests | Do the protocols work on both the model and the hardware? | 50 families; 586 tests on the model and 291 on the hardware give identical results |
| Independent decoding | Does an outside tool agree? | sigrok, an open-source decoder, reads 48 of 50 of the test waveforms it supports; the other 2 hit decoder limits |
| Real software | Do unmodified programs accept the simulated chip? | OpenOCD uses it as a JTAG adapter. Linux sets it up as a USB device over USB/IP (USB packets carried over a network, which tests the protocol logic but not electrical timing) and finds it with Ethernet ARP |
| Random three-protocol trial | Can it handle protocols I did not prepare? | 3 of 3 pass |
| Code coverage | How much of the hardware do the tests reach? | The 29 tests of `test/test.py` reach 96.1 % of lines and 93.6 % of branches |
| Netlist equivalence | Does the gate-level circuit match the RTL? | 551 of 552 parts proved, none different. The last part is large (1,045 output bits) and is checked only by simulation |
| Gate-level simulation | Does the final circuit run, also with slowest-case delays? | The 29 tests of `test/test.py` pass, with and without delays |
| Timing and layout | Is it fast enough, and is the layout legal? | 60 MHz met with +1.096 ns to spare at the slowest corner; DRC, LVS and antenna clean. The tools also give 3,830 slow-edge (max slew) warnings, which Tiny Tapeout does not count as failures |

The layout numbers come from a local run of the same flow Tiny Tapeout uses; the official CI run on this layout is still to come. Logs for each row: [signoff/results/](signoff/results/). Method, open items, and how I used AI: [docs/verification.md](docs/verification.md).

## Layout

The two memory blocks (SRAMs) sit in the bottom corners, and Sprint is in the middle.

![Full die](docs/img/layout_die.png)

Closer in. Left: placed flip-flops and gates with everything above Metal1 hidden; the bands between the rows are power rails. Right: one NAND2 gate, with two PMOS transistors in the n-well at the top and two NMOS below. The red strips are the polysilicon gates. The standard cells and SRAM are from the IHP CMOS5L open PDK (IHP PDK Authors, Apache License 2.0).

<img src="docs/img/layout_cells.png" alt="Placed standard cells, layers above Metal1 hidden" width="520"> <img src="docs/img/layout_nand2.png" alt="One NAND2 gate" width="244">

## Power

Estimated from gate-level simulation of the final circuit: OpenSTA reads every signal change and the wire capacitance, at 1.2 V, 25 °C and 60 MHz. Chip core only; the pads are not included.

| Protocol | Rate | Power | Above idle |
|---|---|---|---|
| Idle (clock running, engines stopped) | | 14.0 mW | |
| UART transmit | 115,200 baud | 14.8 mW | +0.8 mW |
| SPI master, mode 0 | | 14.5 mW | +0.5 mW |
| I2C | 400 kHz | 14.5 mW | +0.5 mW |
| Low-speed USB transmit | 1.5 Mbit/s | 14.1 mW | +0.1 mW |
| Manchester (the 10BASE-T line code) | 10 Mbit/s | 14.0 mW | +0.0 mW |

Most of the 14 mW is the clock: all 3,166 flip-flops are clocked every cycle (about 10 mW) and the clock wiring takes 3.9 mW, so a protocol adds under 1 mW. Turning the clock off for idle parts (clock gating) would save the most. Each measurement also includes setup and readback, which makes the protocol's share look smaller than it is, most for USB and Manchester. Details: [signoff/power/results.md](signoff/power/results.md).

## Quick start

```
cd sw
python3 -m unittest                      # model, proofs, protocols, assembler
python3 lct.py                           # prove the encoding tables (5 here, 2 more in lct_more.py)
python3 -m margin.report                 # margin sweeps on the model
python3 asm.py examples/uart_tx.asm      # assemble an example program
cd ../test && make -B                    # hardware simulation (needs cocotb and Icarus Verilog)
```

To run a program on the chip: assemble it, write it to the chip's instruction memory over SPI, choose which pins it uses, set the clock divider, and start the engine. Details: "How to test" in [docs/info.md](docs/info.md).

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
| `signoff/` | Final checks of the netlist, and power |
