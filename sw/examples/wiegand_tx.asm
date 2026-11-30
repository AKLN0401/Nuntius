; Wiegand 26-bit transmitter, open drain (SIA AC-01, format H10301: even parity bit over the first 12 data bits, 8-bit facility code, 16-bit card
; number, odd parity bit over the last 12 data bits). Setup as in scn_wiegand_tx with the first frame set (50 us pulses, 400 us bit
; period; the other frames use 20 and 200, and only the delay counts in the loops change): lane 0 with the NRZ transmit table (lct.nrz()) used
; as a parity calculator: P = 1, LSR threshold 12 MSB first, CRC unit polynomial 1 width 1 (XOR), pins 6 and 7 unowned; engine 0 DIV 60 (one
; tick per microsecond), SHIFTCFG 0x2038 (OSR threshold 24, OSR and ISR shift left). D0 is logical pin 0 on uio[0] (pad 7) and D1 is logical
; pin 1 on uio[1] (pad 8); both are pulled low through pindirs (bit 0 for D0, bit 1 for D1), the level stays 0, and the lines idle high with pull-ups.
; FIFO word: the 24 data bits in 31:8 and, in bit 7, a flag that inverts the odd parity bit (error injection). The lane's CRC register gives the even
; parity bit from the first 12 bits and the odd parity bit as the complement of the XOR of the last 12. A 0 is a low pulse on D0 and a 1 a low pulse on
; D1; every bit is one pulse followed by a gap that makes the bit last 400 us.
  SET pins, 0
  SET pindirs, 0
  LANE crcon
  LANE tx
  ; Word: flag in y, 24 data bits in the OSR (left-aligned).
main: PULL
  MOV isr, osr
  OUT null, 24
  OUT y, 1
  ; Even parity: XOR of the first 12 data bits, held in t.
  MOV osr, isr
  LANE clrcrc
  MOV lsr, osr
  WAIT 1, lane, lsr_empty
  MOV t, crc
  ; Odd parity: the complement of the XOR of the last 12 data bits (or its inverse if flagged); kept in the ISR.
  OUT null, 12
  LANE clrcrc
  MOV lsr, osr
  WAIT 1, lane, lsr_empty
  MOV osr, isr
  JMP !y, odd_plain
  MOV x, crc
  JMP always, odd_join
odd_plain: MOV x, ~crc
odd_join: IN null, 32
  IN x, 1
  ; x = even parity bit: the first bit sent.
  MOV x, t
  ; Bits sent from x, the next data bit is fetched in the gap; the loop ends when the OSR is empty.
data_bit: JMP !x, data_zero
  SET pindirs, 2
  SET y, 0
data_one_pulse: JMP y--, data_one_pulse delay=31
  SET y, 0 delay=15
  SET pindirs, 0
  SET y, 9
data_one_gap: JMP y--, data_one_gap delay=31
  SET y, 0 delay=24
  OUT x, 1
  JMP !osre, data_bit
  JMP always, last_bit
data_zero: SET pindirs, 1
  SET y, 0
data_zero_pulse: JMP y--, data_zero_pulse delay=31
  SET y, 0 delay=15
  SET pindirs, 0
  SET y, 9
data_zero_gap: JMP y--, data_zero_gap delay=31
  SET y, 0 delay=24
  OUT x, 1
  JMP !osre, data_bit
  SET t, 0
  ; The last data bit; the odd parity bit is fetched into x in its gap.
last_bit: JMP !x, last_zero
  SET pindirs, 2
  SET y, 0
last_one_pulse: JMP y--, last_one_pulse delay=31
  SET y, 0 delay=15
  SET pindirs, 0
  SET y, 9
last_one_gap: JMP y--, last_one_gap delay=31
  SET y, 0 delay=24
  MOV x, isr
  JMP always, parity_bit
last_zero: SET pindirs, 1
  SET y, 0
last_zero_pulse: JMP y--, last_zero_pulse delay=31
  SET y, 0 delay=15
  SET pindirs, 0
  SET y, 9
last_zero_gap: JMP y--, last_zero_gap delay=31
  SET y, 0 delay=25
  MOV x, isr
  ; The odd parity bit, then the next word.
parity_bit: JMP !x, parity_zero
  SET pindirs, 2
  SET y, 0
parity_one_pulse: JMP y--, parity_one_pulse delay=31
  SET y, 0 delay=15
  SET pindirs, 0
  SET y, 9
parity_one_gap: JMP y--, parity_one_gap delay=31
  SET y, 0 delay=24
  SET t, 0
  JMP always, main
parity_zero: SET pindirs, 1
  SET y, 0
parity_zero_pulse: JMP y--, parity_zero_pulse delay=31
  SET y, 0 delay=15
  SET pindirs, 0
  SET y, 9
parity_zero_gap: JMP y--, parity_zero_gap delay=31
  SET y, 0 delay=24
  SET t, 0
  JMP always, main
