# Flexibility trial

This document fixes, before the draw, how three protocols that Nuntius was not designed for are chosen and how their implementations are judged. The commit that adds this file precedes the draw round; the commit timestamp is the project's own, not an outside record. Results go in `docs/flexibility_trial_results.md`, whatever they are.

## Hardware

The silicon is frozen: tag `hw-freeze` (commit `159b284`), checked on every push by `.github/workflows/freeze.yaml`, which fails if `src/` or `info.yaml` differ from the tag. Every drawn protocol is implemented in firmware and host software only.

## Pool

The pool is every protocol decoder in sigrok-cli 0.7.2 (libsigrokdecode as packaged by Homebrew) that takes logic channels as input and decodes a communication protocol, minus the following:

| Excluded | Reason |
|---|---|
| can, dali, dmx512, i2c, i2s, ir_nec, jtag, onewire_link, ps2, rgb_led_ws281x, spdif, spi, swd, uart, usb_signalling, wiegand | Already demonstrated by Nuntius (`docs/protocols.md`) |
| st7735 | Its physical layer is SPI, already demonstrated |
| ac97, lpc | The standard fixes a bit clock above 10 MHz (12.288 MHz, 33 MHz); the chip samples at 60 MHz through a two-flop synchronizer |
| gpib, ieee488 | Sixteen bidirectional lines; the chip has eight |
| aud, mcs48, z80 | Processor bus or trace port, not a link protocol |
| counter, graycode, guess_bitrate, jitter, ook, parallel, pwm, seven_segment, signature, stepper_motor, timing | Signal measurement or display, not a protocol with frames |

The 25 protocols in the pool, by sigrok decoder ID:

am230x, avr_pdi, cec, dcf77, dsi, em4100, em4305, flexray, iec, ir_rc5, ir_rc6, maple_bus, mdio, microwire, miller, morse, qi, rc_encode, sda2506, sdcard_sd, swim, t55xx, tdm_audio, tlc5620, usb_power_delivery.

## Draw

- Randomness: drand quicknet beacon (chain hash `52db9ba70e0cc0f6eaf7803dd07447a1f5477735fd3f661792ba94600c84e971`), round 34331812, published at 2026-11-27 17:00:00 UTC.
- Selection: `sw/trial/draw.py`. With seed = the round's randomness bytes and the pool sorted by ID, draw i = 0, 1, 2 removes the entry at index SHA-256(seed ‖ i) mod (entries left).
- Each drawn protocol's test payload is the first 8 bytes of SHA-256(seed ‖ "payload" ‖ ID), so the data is not chosen by the implementer.
- No redraw for any reason. A protocol that cannot be done is reported as a failure with the reason.

## Pass criteria

For each drawn protocol:

1. The chip, in RTL simulation of the frozen design (cocotb, `test/`), takes part in at least one complete transaction that carries the payload. Where the protocol has a responding party (for example an MDIO read or an SD command response), the transaction includes the response from a device model written from the protocol's specification.
2. The pin waveform is decoded by the named sigrok decoder with default options except those that state the protocol's own parameters (rate, polarity, channel mapping). The decoded data must equal the payload, and the decoder must emit no warning or error annotation.
3. The same test passes on the gate-level netlist of the frozen tag.
4. Protocols with a nominal bit time of 100 µs or longer may be simulated time-scaled; the scale factor is stated in the results and the capture is rescaled before decoding.

Each protocol is graded PASS (criteria 1 to 3 met), PARTIAL (stated subset met, with the reason), or FAIL.

## Window

Implementation starts after the draw. Results, the firmware, the tests, and the decoder output are committed and pushed within 7 days of the draw round (by 2026-12-04 17:00 UTC). Work committed after the window is reported separately and does not change the grade.

## Note added 2026-11-29

The rules above are unchanged since they were fixed. The commit `159b284` they name, and the commit that added these rules (`1b336c0`, 2026-11-25 00:32 UTC), are in my earlier development repository; this public repository starts from a single clean commit. See [flexibility_trial_results.md](flexibility_trial_results.md).
