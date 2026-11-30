; ARINC 429 receiver, 12.5 kbit/s (sw/protocols_arinc429.py, rx_prog). Engine 1, lane 1 (parity calculator as in the transmitter, LSR threshold 32).
; HI rail ui[3] = logical input 0 (INSEL pad 0), LO rail ui[4] = logical input 1 (INSEL pad 1). Engine: DIV 6, a bit is 800 ticks, SHIFTCFG 0x2020
; (OSR and ISR shift left). Per word attempt two FIFO words are pushed: the 32 bits (bit n - 1 is ARINC bit n) and a status (bit 0 parity
; error, bit 1 gap under 4 bit times, bit 2 framing: next pulse later than 1.5 bit times, partial word); status 0 is an accepted word.
  LANE crcon
  LANE tx
  SET y, 31
  JMP always, L31
L4: SET x, 5
L5: JMP x--, L5 delay=31
  SET x, 0 delay=4
  IN pins, 1
  SET x, 11
L9: JMP x--, L9 delay=31
  SET x, 0 delay=12
  JMP y--, L35
  MOV isr, ::isr
  MOV osr, isr
  PUSH
  LANE clrcrc
  MOV lsr, osr
  WAIT 1, lane, lsr_empty
  MOV y, crc
  MOV x, t
  JMP !y, L22
  JMP always, L23
L22: ADD x, 1
L23: MOV isr, x
  PUSH
  SET t, 2
  SET y, 31
  SET x, 1125
L28: JMP pin, L4
  JMP pin, L4 pin=1
  JMP x--, L28
L31: SET t, 0
L32: JMP pin, L4
  JMP pin, L4 pin=1
  JMP always, L32
L35: SET x, 199
L36: JMP pin, L4
  JMP pin, L4 pin=1
  JMP x--, L36
  PUSH
  MOV x, t
  ADD x, 4
  JMP always, L23
