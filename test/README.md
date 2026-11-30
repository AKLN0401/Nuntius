# Chip tests (cocotb)

cocotb tests of the protocol scenarios, margin cells, and flexibility-trial protocols on the RTL of `tt_um_akln0401_nuntius`, and on the gate-level netlist. Each test runs the same scenario as its ISS counterpart in `sw/` and must return the same observables.

## Setting up

Needs Icarus Verilog (12 or later) and cocotb in a Python virtual environment:

```sh
python3 -m venv .venv && . .venv/bin/activate && pip install -r requirements.txt
```

## How to run

RTL simulation of the default suite (`test.py`):

```sh
make -B
```

One protocol module, for example the full-speed USB device:

```sh
make -B COCOTB_TEST_MODULES=test_protocols_usbfs
```

Gate-level simulation: copy the hardened netlist to `gate_level_netlist.v`, then

```sh
make -B GATES=yes
```

The slow-corner SDF simulation is in `signoff/sdf/`.
