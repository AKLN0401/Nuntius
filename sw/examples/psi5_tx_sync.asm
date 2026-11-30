; PSI5 sensor, synchronous mode, n = 10, crc3, answering 40 us after the rising edge of an ECU sync pulse (psi5_tx_prog with slot_ticks).
; PSI5 as recalled, not checked against the specification (sw/protocols_psi5.py). Manchester: a 0 is high then low, a 1 is low then high; frame S1 S2 (0 0), data
; LSB first, then a 3-bit CRC (x^3 + x + 1, preset 111, sent MSB first) or one even-parity bit.
; Setup as in scn_psi5_tx: engine 0 DIV 12 (half bit 20 ticks of 12 clocks, bit 8 us, 125 kbit/s; DIV 8 gives 187.5 kbit/s), SHIFTCFG (frame bits) | 1 << 13 (OSR threshold = frame bits, ISR shifts left);
; lane 0 with the NRZ transmit table (lct.nrz()) as a check calculator: P = 1, LSR threshold n (data bits) LSB first, CRC unit width 3 polynomial 3 (parity: width 1 polynomial 1).
; Pad 0 (uo_out[0]) is logical pin 0, idle low. FIFO word: the data field in the low n bits (n = 10 here; the program takes n and the check type as assembly parameters).
; The program feeds the data to the CRC unit, builds S1 S2 data check in the OSR (check MSB first through a bit reverse) and sends it LSB first, two half bits per bit.
; Logical input 0 is ui_in[3] (the sync pulse): the program waits for a low level, then a rising edge, then counts the slot delay (about 40 us less the loop overhead).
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
  WAIT 0, pin, 0
  WAIT 1, pin, 0
  SET x, 196
L19: JMP x--, L19
L20: OUT y, 1
  MOV pins, ~y delay=19
  MOV pins, y delay=17
  JMP !osre, L20
  SET y, 0
  SET pins, 0
  JMP always, L3
