# Flexibility trial results

Rules: [flexibility_trial.md](flexibility_trial.md). All three drawn protocols PASS.

## Draw

The draw was run late, at 2026-11-28 15:12 UTC, about 22 hours after the round was published. The picks depend only on the round's randomness, so the delay does not change them; it shortens the 7-day window. `python3 sw/trial/draw.py` fetched round 34331812 and checked that its randomness is the SHA-256 of the signature:

```
round 34331812 at unix 1795798800, randomness 2ac3e479c9f3c145f5c505abbd318d8c5bf5a2f5cf0668cc3769a659a3d43ca5
qi                   payload bb93d3d35edf6889
cec                  payload 8bbbab0f3cb1ad63
sdcard_sd            payload e2403cde33fe4128
```

All three passed by 15:39 UTC the same day. The hardware is unchanged: the RTL under `src/` is the frozen logic, and the gate-level runs use the netlist of floorplan run 11 (`src/runs/margin5/final/nl/tt_um_akln0401_nuntius.nl.v`), whose layout the `hw-freeze` tag now marks (it passes gds, precheck, and the gate-level test in CI). The tag and commit named in the rules (`159b284`) are those at the time the rules were fixed.

This public repository starts from a single clean commit, so its history does not show when the rules were written. The rules and the pool were first committed on 2026-11-25 at 00:32 UTC (commit `1b336c0`), about two and a half days before the draw round was published (2026-11-27 17:00 UTC). That commit, and `159b284`, are in my earlier development repository, which I can show on request.

Four undrawn pool protocols (mdio, microwire, usb_power_delivery, ir_rc5) were implemented after the round was published at 2026-11-27 17:00 UTC; none of them was drawn, and the rules' exclusion of demonstrated protocols applied when the pool was fixed.

## Results

| Protocol | Transaction | sigrok decode | Gate level | Time scale | Grade |
|---|---|---|---|---|---|
| qi | Chip sends one Qi packet: 16 preamble bits, header 0x86, the payload as the 8-byte message, checksum 0xce; 2 kbit/s differential bi-phase, each byte start, 8 data bits, odd parity, stop | `86`, payload bytes, `ce`, `Checksum OK` | PASS, capture identical to RTL | 1:100 | PASS |
| cec | Chip as initiator sends a directed Vendor Command (header 0x40, opcode 0x89, the payload as 8 operands, 10 blocks); a follower model acknowledges every block and the chip reads each ACK bit | `HDR: Playback_1, TV \| OPC: VENDOR_COMMAND \| OPS: 0x8b, 0xbb, 0xab, 0x0f, 0x3c, 0xb1, 0xad, 0x63 \| R: ACK` | PASS, capture identical to RTL | 1:100 | PASS |
| sdcard_sd | Chip as SD host on CMD at 308 kHz: CMD0, CMD8, CMD55/ACMD41, CMD2, CMD3, CMD7, then CMD32 and CMD33 carrying the payload as their two arguments; a card model answers every command (R1, R2, R3, R6, R7) | `ERASE_WR_BLK_START (32)` argument `0xe2403cde`, `ERASE_WR_BLK_END (33)` argument `0x33fe4128` | PASS, capture identical to RTL | none | PASS |

No decoder output contains a warning or error annotation. The decoder output is in `signoff/sigrok/out/trial_*.sigrok.txt`; the `test/test_trial_*.py` benches regenerate it.

## Notes per protocol

- **qi.** The Qi header byte sets the message length, so the payload's first byte could not serve as the header: 0xbb implies a longer message. Header 0x86 (8-byte message range) was chosen; the decoder names it "Unknown", so it is not one of the decoder's assigned packet types. The checker's header-to-size table was written from memory of the Qi specification and agrees with the decoder on every conclusive probe (seven headers; one probe at 0x4a was inconclusive). The decoder annotates the last byte only after a following edge, so the firmware sends two more preamble one-bits after the checksum.
- **cec.** Timing at 60 MHz: start bit low 3.7 ms of a 4.5 ms period, data bit period 2.4 ms, logical 1 low 0.6 ms, logical 0 low 1.5 ms, measured on the rescaled capture. A second test addresses a follower that is absent; no block is acknowledged and the chip reports an ACK word of 0x3FF.
- **sdcard_sd.** The `sdcard_sd` decoder reads only CLK and CMD, so the payload is carried in command arguments rather than a data block on DAT0-DAT3, which are not driven. The card model stores the erase addresses without range checks (CMD38 is not modelled).

## Pre-draw code used

Every trial reuses the assembler (`Prog`), the ISS and cocotb rigs, and the ISS-against-RTL harness pattern. cec also reuses the open-drain bus idiom and edge helpers from `sw/protocols_serial.py`; sdcard_sd reuses `sd_crc7` and `sd_command_frame` from the SD SPI-mode code in `sw/protocols_storage.py`. Device models and checkers were written from the protocol descriptions; no decoder source was read.

## Running

```
cd sw/trial && PYTHONPATH=.. python3 -m unittest test_qi test_cec test_sdcard_sd
cd test && PATH=../.venv/bin:$PATH make -B COCOTB_TEST_MODULES=test_trial_<id> SIM_BUILD=sim_build_trial_<id>
```
