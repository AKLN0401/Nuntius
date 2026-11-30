; PSI5 ECU receiver, n = 10, crc3 (psi5_rx_prog).
; PSI5 as recalled, not checked against the specification (sw/protocols_psi5.py). Manchester: a 0 is high then low, a 1 is low then high; frame S1 S2 (0 0), data
; LSB first, then a 3-bit CRC (x^3 + x + 1, preset 111, sent MSB first) or one even-parity bit.
; Setup as in scn_psi5_rx: engine 0 DIV 12 (or 8), SHIFTCFG 1 << 13 (ISR shifts left); logical input 0 = ui_in[3]; lane 0 with the NRZ table as a check calculator: P = 1,
; LSR threshold n + check bits (13), MSB first, CRC width 3 polynomial 3.
; After the rising edge of S1 each bit is sampled once in the middle of its second half (the bit value). Per frame two words are pushed: the data and check bits as received
; (first bit highest), then remainder << 2 | start bits; a valid frame gives 0 in the second word. Bit samples are 40 ticks apart (the delay field holds 31, a no-op the rest).
  LANE crcon
  LANE tx
L2: WAIT 0, pin, 0
  WAIT 1, pin, 0
  SET x, 14 delay=28
L5: IN pins, 1 delay=31
  SET t, 0 delay=6
  JMP x--, L5
  MOV osr, isr
  OUT null, 13
  OUT y, 2
  MOV osr, isr
  OUT x, 13
  SET t, 7
  MOV crc, t
  MOV isr, x
  IN null, 19
  MOV lsr, isr
  WAIT 1, lane, lsr_empty
  MOV isr, x
  PUSH
  MOV isr, crc
  IN y, 2
  PUSH
  JMP always, L2
