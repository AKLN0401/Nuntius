; SpaceWire data-strobe transmit (sw/protocols_spacewire.py, sw_tx_prog; the standard was recalled, not read).
; Setup as in spw_setup: engine 0 DIV 1, SHIFTCFG 0x2000 (ISR shifts left); lane 0 as a parity register: NRZ table, P = 1, LSR threshold 8, least significant bit first,
; CRC width 1 polynomial 1; logical pins 0 and 1 own uo[0] (D) and uo[1] (S); n = 6: 6 clocks per bit, 10 Mbit/s.
; FIFO words: 0..0xFF an N-char, 0x100 | a | b << 1 a control character (FCT 0x100, EOP 0x102, EEP 0x101, ESC 0x103); an empty FIFO makes a NULL.
; Four blocks of code, one per (D, S) value, set the pins with side-set and choose the next block from the next bit.
init: LANE crcon
  LANE tx
  LANE clrcrc
  SET t, 9
  JMP always, chend
a00: MOV x, x
b00: SET t, 9 delay=1 side=0,0
  JMP x--, c00
  JMP always, chend
f00: MOV osr, isr
c00: OUT y, 1
  JMP !y, a01
  JMP always, b10
a10: MOV x, x
b10: SET t, 17 delay=1 side=1,0
  JMP x--, c10
  JMP always, chend
f10: MOV osr, isr
c10: OUT y, 1
  JMP !y, a00
  JMP always, b11
a01: MOV x, x
b01: SET t, 25 delay=1 side=0,1
  JMP x--, c01
  JMP always, chend
f01: MOV osr, isr
c01: OUT y, 1
  JMP !y, a00
  JMP always, b11
a11: MOV x, x
b11: SET t, 33 delay=1 side=1,1
  JMP x--, c11
  JMP always, chend
f11: MOV osr, isr
c11: OUT y, 1
  JMP !y, a01
  JMP always, b10
chend: SET x, 512
  PULL noblock
  OUT x, 8
  OUT y, 2
  IN x, 8
  MOV x, crc
  LANE clrcrc
  MOV lsr, isr
  JMP !y, dchar
  ADD y, -1
  JMP !y, cchar
  ADD x, 46
  MOV isr, x
  SET x, 7
  JMP always, go
dchar: IN null, 1
  JMP !x, dp1
  IN null, 1
  JMP always, dn
dp1: SET y, 1
  IN y, 1
dn: SET x, 9
  JMP always, go
cchar: SET y, 1
  IN y, 1
  JMP !x, cp0
  IN y, 1
  JMP always, cn
cp0: IN null, 1
cn: SET x, 3
go: MOV osr, t
  OUT pc, 8
