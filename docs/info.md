## How it works

Nuntius is a reprogrammable protocol emulator by Khoi Nguyen, an entry in the Jane Street open-source protocol-emulator ASIC competition. A protocol is a set of rules for what the voltage on a wire does over time. UART, I2C, and USB are examples. Most chips build each protocol into fixed hardware. Nuntius builds in none. It implements pin-level protocols as programs (firmware), which a host computer loads over a serial peripheral interface (SPI) port after power-up. The chip loses its program when deselected, so the host reloads it each time. Design target: 60 MHz, 8x4 tiles, IHP CMOS5L.

### The architecture in plain terms

The chip has two small processors, called engines. Each engine runs a program that switches pins on and off. Every instruction takes a known number of clock ticks, so the time of each edge on a pin is known exactly. This property is called cycle-exact. Cycle-exact timing is what lets a program make a UART, an SPI link, or a USB signal with the right bit lengths.

Around each engine sit these parts:

- **Instruction memory.** A 256-word static random-access memory (SRAM) that holds the engine's program.
- **Lane.** Helper hardware for fast protocols. It holds a shift register, a checksum unit, a bit timer, and an encoding table (all explained below).
- **FIFOs.** First-in, first-out queues that pass data words between the host and the engine.
- **Crossbar.** A switch, shared by both engines, that connects any engine signal to any pin.

The host writes programs, settings, and data over SPI, and the engines do the rest.

### How a program controls a pin with exact timing

Each engine has a clock divider (DIV). The engine advances only on a divider tick, which happens once every DIV clock cycles. One instruction takes one tick, plus 0 to 31 extra delay ticks that the program asks for with `delay=n`. A pin therefore changes at a time the programmer can count.

The example `sw/examples/uart_tx.asm` sends bytes with a universal asynchronous receiver-transmitter (UART) at 8 data bits, no parity, 1 stop bit (8N1). A UART line idles high. A byte is sent as one low start bit, 8 data bits (least significant first), and one high stop bit. Each bit lasts the same time. The program uses 4 engine ticks per bit.

```
  SET pins, 1              ; line idles high
next: PULL                 ; take one byte from the transmit FIFO into OSR
  SET x, 7                 ; X counts 8 data bits (7 down to 0)
  SET pins, 0 delay=3      ; start bit: line low for 1 + 3 = 4 ticks
bit: OUT pins, 1 delay=2   ; send one data bit: 1 + 2 = 3 ticks
  JMP x--, bit             ; 1 tick; loop while X was not 0, then subtract 1
  SET pins, 1 delay=2      ; stop bit: line high
  JMP always, next         ; go back for the next byte
```

- `SET pins, 1` drives logical pin 0 high. This is the idle level.
- `PULL` loads a byte from the engine's transmit FIFO into the output shift register (OSR). If the FIFO is empty, the engine waits.
- `SET x, 7` loads scratch register X with 7.
- `SET pins, 0 delay=3` drives the pin low for the start bit. The instruction takes 1 tick plus 3 delay ticks, so the start bit lasts 4 ticks.
- `OUT pins, 1 delay=2` shifts one bit out of the OSR onto the pin. It takes 1 + 2 = 3 ticks. The next instruction, `JMP x--, bit`, takes 1 tick. Each data bit therefore lasts 3 + 1 = 4 ticks.
- `JMP x--, bit` jumps back to `bit` while X is not zero, then decrements X. The loop runs 8 times, once per data bit.
- `SET pins, 1 delay=2` and `JMP always, next` return the line high for the stop bit, which also lasts at least 4 ticks, and then start the next byte.

Every bit lasts 4 ticks, so the bit time is 4 x DIV clock cycles. At 60 MHz with DIV = 130, one tick lasts 130 / 60 MHz = 2.167 microseconds. One bit lasts 4 x 130 = 520 clock cycles = 8.667 microseconds, which gives 60,000,000 / 520 = 115,385 baud. This is 0.16 % away from the standard 115,200 baud, well inside what a UART receiver accepts. The Python model reproduces this timing exactly, because the model and the hardware count ticks the same way.

### Engine details

- Two cycle-exact engines. Each has its own 256-word instruction memory (one `RM_IHPSG13_1P_256x32_c2_bm_bist` SRAM macro) and runs an 11-opcode instruction set (JMP, WAIT, IN, OUT, PUSH, PULL, MOV, SET, ADD, LANE, IRQ). One instruction takes one divider tick plus 0–31 delay ticks, so pin timing is exact and repeatable. An engine has two scratch registers (X, Y), input and output shift registers (ISR, OSR) with autopush and autopull, a timeout register, and a timestamp.
- One lane per engine. A lane holds a 32-bit lane shift register (LSR), a bit timer with clock recovery, a programmable cyclic redundancy check (CRC) unit (1–32 bits, any polynomial), and a line-code transducer (LCT). A CRC is the checksum that many protocols append to a packet. The LCT is explained in the next section.
- Receive timing: the bit timer resynchronizes to edges (hard or bounded by a synchronization jump width), so a receiver tracks a sender whose clock differs from its own.
- A static crossbar maps each engine's 8 logical pins to the 7 protocol outputs and 8 bidirectional pads, and 5 protocol inputs plus the 8 bidirectional pads to the engines' inputs. A bidirectional pad with output value 0 and the output enable as data gives open-drain signalling (I2C). In open-drain signalling, a device only pulls the wire low or lets go of it, and a pull-up resistor makes the wire high.
- Four word FIFOs (a transmit and a receive FIFO per engine, 4 words each) connect the engines to the host. A lane attached to a FIFO moves whole 32-bit words to and from it without engine instructions.
- Two engines can cooperate through interrupt flags and by pushing words into each other's FIFOs. This is how a lane-based receiver hands bytes to a lane-based transmitter (UART bridge).

### The line-code transducer (LCT)

Many protocols do not send the data bits as they are. They change the bits first, so that the receiver can keep its clock aligned with the sender. This change is called a line code. A line code needs memory of what came before, so it is a small state machine: the output depends on the current state and the current input, and the state is updated each step.

The LCT is that state machine, stored as a table. It is a Mealy machine (output depends on state and input) with 8 states. The table is indexed by the current state and three select inputs. Each table entry gives five things: the next state, an output symbol, whether to consume a data bit, a counter operation, and an event flag. The host writes the table into the lane over SPI. Bit stuffing, non-return-to-zero inverted (NRZI), Manchester, biphase mark, and CAN stuffing are table contents, not hardware. A new line code is a new table, not new hardware.

Example: low-speed USB uses NRZI with bit stuffing.

- NRZI: a data 0 flips the line level, and a data 1 keeps it.
- Bit stuffing: after six 1s in a row, the sender inserts an extra 0, which forces a flip. The receiver then sees a level change at least every 7 symbols and can stay synchronized. The receiver removes the stuffed 0.

The table's state is just the current line level. The lane's counter counts the 1s in a row, and one of the table's select inputs says whether the counter has reached 6. The transmitter table in words (`usb_nrzi` in `sw/lct.py`):

| State | Condition | Output | Next state | Counter | Consume data bit |
|---|---|---|---|---|---|
| level L | counter reached 6 | flip (the stuffed 0) | opposite level | clear | no, the data bit waits for the next step |
| level L | data bit 1 | stay at L | level L | add 1 | yes |
| level L | data bit 0 | flip | opposite level | clear | yes |

Sending the bits 1 1 1 1 1 1 1 produces six symbols at the same level, then a flipped symbol (the stuffed 0), then the seventh data bit is sent after it. Because the table is plain data, a script (`sw/lct.py`) can try every combination of transmitter and receiver state and prove that the receiver always recovers exactly what was sent.

The complete contract is `spec.md` in the repository (draft 3, requirements R1–R28). The instruction encoding is `sw/isa.py`; the instruction-set simulator (ISS) in `sw/iss.py` is cycle-exact against it.

### Pins

| Pin | Function |
|---|---|
| `ui[0]`, `ui[1]`, `ui[2]` | host SCK, CS_n, MOSI |
| `uo[7]` | host MISO |
| `ui[7:3]` | protocol inputs 0–4 |
| `uo[6:0]` | protocol outputs 0–6 |
| `uio[7:0]` | protocol bidirectional pads 7–14 (inputs 5–12) |

Any pad can be driven by either engine's logical pin 0–7, and any engine input can read any input pad, set through the crossbar registers.

### Host interface

SPI mode 0, SCK at most `clk/8` (7.5 MHz at 60 MHz). A transaction is CS_n low, a command byte, a 16-bit byte address, then data. Commands: `0x02` write, `0x03` read (one dummy byte, then data), `0x05` read status. Addresses auto-increment. All words are 32-bit, little-endian. A word commits when its fourth byte is written.

| Address | Contents |
|---|---|
| `0x0000 + 0x1000·e` | Instruction memory of engine e (256 words), writable while the engine is halted |
| `0x2000 + 0x1000·e` | LCT table of lane e (128 entries of 10 bits; 64 used) |
| `0x4000 + 0x100·e` | Engine e: CTRL (run, halt, step), PC, DIV, SHIFTCFG; debug registers X, Y, T, OSR, ISR |
| `0x5000 + 0x100·e` | Lane e: TIMER, SYNC, LCTCFG, OUTMAP, CRCPOLY, CRCW, LSRCFG; debug registers |
| `0x6000` | Crossbar: OWNER per pad, INSEL per engine input |
| `0x7000 + 0x10·e` | Engine e FIFOs: `+0` TX port (write), `+4` RX port (read) |
| `0x8000` | Chip: STATUS, ERR (sticky errors, write 1 to clear), IRQ, LEVELS, TIME |

The host moves one FIFO word in about 900 clock cycles, so streaming protocols pack data into 32-bit words.

### Instruction set

Instruction format: `op[31:27] delay[26:22] side[21:19] operand[18:0]`. Side-set drives logical outputs 0 and 1 at the end of the instruction's first tick.

| Op | Mnemonic | Operation |
|---|---|---|
| 0 | `JMP cond, addr` | Conditions: always, X==0, X--, Y==0, Y--, X!=Y, pin, OSR not empty, timeout, lane event |
| 1 | `WAIT pol, src, idx [, tmo]` | Stall until a pin, interrupt flag, or lane flag equals `pol`; optional timeout |
| 2 | `IN src, n` | Shift n bits from pins, X, Y, zeros, or the timestamp into ISR |
| 3 | `OUT dst, n` | Shift n bits from OSR to pins, pin directions, X, Y, discard, or PC |
| 4 | `PUSH [iffull] [block] [other]` | ISR to the own RX FIFO, or the other engine's TX FIFO |
| 5 | `PULL [ifempty] [block]` | OSR from the own TX FIFO |
| 6 | `MOV dst, op, src` | Copy with optional invert or bit-reverse between X, Y, ISR, OSR, pins, T, CRC, timestamp, status, LCT state, LSR |
| 7 | `SET dst, imm16` | Load an immediate into pins, pin directions, X, Y, or T |
| 8 | `ADD dst, simm16` | Add a signed immediate to X or Y |
| 9 | `LANE op [, arg]` | Disable, enable TX or RX, set LCT state, clear counter, event, CRC, or underrun, CRC feed on or off |
| 10 | `IRQ op, idx` | Set, clear, or set and wait for clear |

### Toolchain and example programs

`sw/asm.py` assembles text programs and `sw/disasm.py` turns instruction words back into text. `sw/examples/` holds 100 programs covering 47 of the 50 protocol families (the catalogue in [protocols.md](protocols.md) names them per protocol); each file's header gives the engine, lane and pin setup, and `sw/test_asm.py` checks that each assembles to the firmware the protocol tests run. `sw/protocols*.py` hold that firmware with its device models and decoders; [protocols.md](protocols.md) lists every protocol demonstrated. `sw/lct.py` holds the line-code library (USB NRZI with stuffing, CAN stuffing, Manchester, biphase mark, NRZ) and proves each table.

Each table in the library comes with machine-checked guarantees: an exhaustive round-trip proof over all product states (with a counterexample trace on failure), the longest run without a transition and the clock tolerance it implies, transmitter liveness, and the worst-case stuffing overhead. For example, the USB low-speed table has at most 7 equal symbols in a row, tolerates ±6.43 % clock error at 40 clocks per symbol, and inserts at most 1 stuff bit in 6.

### Verification

See `docs/verification.md` for method, results, and the disclosure of AI use.

## How to test

Hold `ui[1]` (CS_n) high through reset. Over SPI mode 0:

1. Assemble a program (`python3 sw/asm.py sw/examples/uart_tx.asm`) and write its words to instruction memory at `0x0000`.
2. Assign a pad to a logical pin: write `{logical pin[2:0], owner[1:0]}` to `0x6000 + 4·pad`, with owner 1 for engine 0 and 2 for engine 1. For the UART example, pad 0 with logical pin 0 on engine 0 is the value `1`.
3. Set the engine divider (DIV at `0x4008`) so that 4 engine ticks make one bit time. At 60 MHz and 115 200 baud, DIV is 130.
4. Write the byte to `0x7000` and start the engine with `1` at `0x4000`.

The cocotb tests in `test/` do this for every protocol: each scenario runs on both the ISS and the register-transfer-level (RTL) design, and the results must be identical. The 29 tests of `test/test.py` also run on the gate-level netlist of the final layout.

## External hardware

An SPI host (the RP2350 on the Tiny Tapeout demo board) loads programs and exchanges data. Each protocol's target device is wired to the protocol pads, for example a UART adapter on `uo[0]` and `ui[3]`, or an I2C device on two `uio` pads with pull-up resistors. Demo-board I/O is 3.3 V.
