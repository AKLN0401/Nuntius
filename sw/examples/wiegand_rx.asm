; Wiegand 26-bit receiver (SIA AC-01, format H10301). Setup as in scn_wiegand_rx: lane 0 with the NRZ transmit table (lct.nrz()) as parity
; calculator: P = 1, LSR threshold 13 MSB first, CRC unit polynomial 1 width 1; engine 0 DIV 60 (one tick per microsecond), SHIFTCFG 0x2020 (OSR and
; ISR shift left). D0 and D1 are logical inputs 0 and 1 on uio[0] and uio[1] (INSEL 0 = pad 5, INSEL 1 = pad 6), idle high; a low pulse is a bit,
; D0 for a 0 and D1 for a 1 (20 to 100 us wide, at least 200 us apart).
; Each pulse shifts one bit into the ISR; after 26 bits the frame (the first bit received in bit 25) is pushed, then a status word
; 2 * x + y, where x is the lane's 1-bit CRC register over the first 13 bits (even parity bit included), 0 for even parity, and y is the register
; over the last 13 bits, 1 for odd parity: a good frame gives status 1.
  LANE crcon
  LANE tx
  ; y counts the 26 bits.
main: SET y, 25
  ; Poll D0 and D1 for a low level.
poll: JMP pin, c1
  SET x, 0
  JMP always, got
c1: JMP pin, poll pin=1
  SET x, 1
got: IN x, 1
  ; Wait for the pulse to end on both lines.
  WAIT 1, pin, 0
  WAIT 1, pin, 1
  JMP y--, poll
  ; Frame word to the host.
  MOV osr, isr
  PUSH
  ; Even parity check over the first 13 bits through the CRC unit.
  OUT null, 6
  LANE clrcrc
  MOV lsr, osr
  WAIT 1, lane, lsr_empty
  MOV x, crc
  ; Odd parity check over the last 13 bits.
  OUT null, 13
  LANE clrcrc
  MOV lsr, osr
  WAIT 1, lane, lsr_empty
  MOV y, crc
  IN null, 32
  IN x, 1
  IN y, 1
  PUSH
  JMP always, main
