; PSI5 sensor, asynchronous mode, n = 10, crc3, frames 300 us apart (psi5_tx_prog with period_ticks).
; PSI5 as recalled, not checked against the specification (sw/protocols_psi5.py). Manchester: a 0 is high then low, a 1 is low then high; frame S1 S2 (0 0), data
; LSB first, then a 3-bit CRC (x^3 + x + 1, preset 111, sent MSB first) or one even-parity bit.
; Setup as in scn_psi5_tx: engine 0 DIV 12 (half bit 20 ticks of 12 clocks, bit 8 us, 125 kbit/s; DIV 8 gives 187.5 kbit/s), SHIFTCFG (frame bits) | 1 << 13 (OSR threshold = frame bits, ISR shifts left);
; lane 0 with the NRZ transmit table (lct.nrz()) as a check calculator: P = 1, LSR threshold n (data bits) LSB first, CRC unit width 3 polynomial 3 (parity: width 1 polynomial 1).
; Pad 0 (uo_out[0]) is logical pin 0, idle low. FIFO word: the data field in the low n bits (n = 10 here; the program takes n and the check type as assembly parameters).
; The program feeds the data to the CRC unit, builds S1 S2 data check in the OSR (check MSB first through a bit reverse) and sends it LSB first, two half bits per bit.
  SET pins, 0
  LANE crcon
  LANE tx
L3: PULL
  MOV x, osr
  SET y, 7
  MOV crc, y
  MOV lsr, x
  WAIT 1, lane, lsr_empty
  MOV osr, ::crc
  OUT null, 29
  OUT y, 3
  MOV isr, y
  IN x, 10
  IN null, 2
  MOV osr, isr
L16: OUT y, 1
  MOV pins, ~y delay=19
  MOV pins, y delay=17
  JMP !osre, L16
  SET y, 0
  SET pins, 0
  SET x, 882
L23: JMP x--, L23
  JMP always, L3
