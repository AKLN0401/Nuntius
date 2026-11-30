; ARINC 429 transmitter, 12.5 kbit/s (sw/protocols_arinc429.py, tx_prog). Engine 0, lane 0 (NRZ transmit table used as a parity calculator:
; P = 1, LSR threshold 32 MSB first, CRC width 1 polynomial 1). HI rail pad 7 (uio[0]) = logical pin 0, LO rail pad 8 (uio[1]) = logical
; pin 1, both always driven (NULL = both low). Engine: DIV 6 (a tick is 100 ns, a bit is 800 ticks), SHIFTCFG 0x3F (OSR threshold 31, OSR shifts left).
; FIFO word: bit n - 1 is ARINC bit n (bit 1 is sent first; the label is bit-reversed by the host as the standard defines it); bit 31 = 1 inverts the
; parity bit. A HI pulse (bit 1) or LO pulse (bit 0) of half a bit is followed by NULL; the gap before the next word is 4 bit times plus setup.
  SET pins, 0
  SET pindirs, 3
  LANE crcon
  LANE tx
L4: SET y, 0
  PULL
  MOV osr, ::osr
  LANE clrcrc
  MOV lsr, osr
  WAIT 1, lane, lsr_empty
  MOV x, crc
  JMP !x, L14
  SET t, 0
  JMP always, L15
L14: SET t, 1
L15: OUT x, 1
L16: JMP !x, L22
  SET pins, 1
  SET x, 11
L19: JMP x--, L19 delay=31
  SET x, 0 delay=12
  JMP always, L26
L22: SET pins, 2
  SET x, 11
L24: JMP x--, L24 delay=31
  SET x, 0 delay=13
L26: SET pins, 0
  JMP !osre, L33
  JMP !y, L38
  SET x, 110
L30: JMP x--, L30 delay=31
  SET x, 0 delay=26
  JMP always, L4
L33: SET x, 11
L34: JMP x--, L34 delay=31
  SET x, 0 delay=9
  OUT x, 1
  JMP always, L16
L38: SET y, 1
  SET x, 11
L40: JMP x--, L40 delay=31
  SET x, 0 delay=7
  MOV x, t
  JMP always, L16
