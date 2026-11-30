# Nuntius vector-based power, run 11 (margin5) final layout

Corner nom_typ_1p20V_25C (std-cell and SRAM liberty typ_1p20V_25C), 1.20 V, 60 MHz (SDC 16.67 ns; sim clock 16.666 ns), SPEF nom, netlist `final/nl`. OpenSTA 2.7.0 `read_vcd -scope tb/user_project`; every run annotated 86606 of 86606 pin activities (0 unannotated). Powers in mW.

| Case | Line rate | VCD window (whole test) | Total | Internal | Switching | Leakage | Seq | Comb | Clock | Macro |
|---|---|---|---|---|---|---|---|---|---|---|
| idle (reset + 5000 clocks) | - | 83.7 us | 14.00 | 11.7 | 2.28 | 0.035 | 10.04 | 0.039 | 3.93 | 0.0003 |
| UART TX | 115385 baud (div 260, 60 MHz) | 552.8 us | 14.8 | 12.5 | 2.28 | 0.035 | 10.1 | 0.040 | 3.93 | 0.765 |
| SPI master mode 0 | not derived (div 4, h 6 in protocols.py) | 563.4 us | 14.5 | 12.1 | 2.31 | 0.035 | 10.1 | 0.074 | 3.93 | 0.394 |
| I2C fast | 400 kHz | 1102.2 us | 14.5 | 12.2 | 2.30 | 0.035 | 10.1 | 0.068 | 3.93 | 0.435 |
| USB TX | 1.5 Mbit/s (USB_P 40) | 1798.1 us | 14.1 | 11.7 | 2.29 | 0.035 | 10.1 | 0.052 | 3.93 | 0.004 |
| Manchester TX | 10 Mbit/s (p 3) | 1369.8 us | 14.0 | 11.7 | 2.28 | 0.035 | 10.1 | 0.049 | 3.93 | 0.002 |
| vectorless (default activity) | - | - | 14.6 | 11.9 | 2.67 | 0.035 | 10.2 | 0.490 | 3.93 | 0.041 |

Active minus idle: UART +0.8, SPI +0.5, I2C +0.5, USB +0.1, Manchester +0.0 mW (mostly SRAM macro reads).

## Caveats
- The VCD covers the whole cocotb test: reset, host SPI programming of the engine, the protocol, readback. The protocol burst is a fraction of the window, so protocol-specific activity is diluted; this understates it, most for short bursts (the USB and Manchester differences are inside noise of the reporting precision).
- Power is dominated by a constant ~14 mW: sequential internal 10.1 mW (3166 flops, clock-pin energy every cycle; no clock gating) and clock network 3.93 mW. Combinational power is under 0.1 mW in every case. Total changes by under 6% between idle and any protocol.
- Macro group: SRAM liberty has power data (idle 0.0003 mW, active 0.002 to 0.77 mW), so SRAM read/write power is included; it depends on how much of the window is imem fetch. Pad/IO power is not included (Pad group 0; core netlist only). `nuntius_art`/`nuntius_cat` are empty black boxes (no power).
- SPEF-based switching power; no IR or SDF timing in the sim (zero-delay GL sim with cell UDP models, SRAM `-DFUNCTIONAL` behavioural model). Glitches are not modelled.
- Sim clock was patched to 16.666 ns (60 MHz) via `work/rig_cocotb.py` (copy of test/rig_cocotb.py, which hard-codes 20 ns) so line rates match the scenarios' 60 MHz assumptions. No tracked file changed.
- Single-corner typical only; "top 5 consumers" was not produced (this OpenSTA has no `report_power -limit`).

## Commands
    signoff/power/run_sim.sh test_<name> <name>                 # e.g. test_uart_tx_115200 uart_tx_115200
    MOD=idle_test signoff/power/run_sim.sh test_idle idle
    signoff/power/run_power.sh <name>                           # OpenSTA, power.tcl, logs/power_<name>.log
    signoff/power/run_power.sh idle novcd                       # vectorless (log copied to power_vectorless.log)
