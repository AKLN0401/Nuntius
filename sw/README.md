# sw: toolchain

- `isa.py`: instruction encoding, the single source for the assembler, the ISS, and the instruction table in the docs (spec.md R14–R15).
- `asm.py`, `disasm.py`: text assembler and its inverse. `examples/` holds one program per protocol family; `test_asm.py` checks each against the tested firmware.
- `iss.py`: cycle-accurate chip model written from `spec.md`; one `Chip.step()` is one clock cycle. It is the reference the RTL is compared against.
- `test_iss.py`: unit tests against published CRC check values and independent protocol decoders.
- `lct.py`: line-code table library (USB NRZI with stuffing, CAN stuffing, Manchester, biphase mark, NRZ) and certificates: exhaustive round-trip proof with counterexample traces, longest run without a transition and the clock tolerance it implies, transmitter liveness, and worst-case stuffing overhead. `python3 lct.py` certifies the library.
- `test_lct.py`: the library certifies, broken tables are caught, and the tool's step model matches the ISS lane on random data.

Run the tests with `cd sw && python3 -m unittest -v` (Python 3.9, standard library only).
