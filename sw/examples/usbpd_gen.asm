; USB Power Delivery packet generator, engine 1 (sw/protocols_usbpd.py, usbpd_gen_prog; the specification was recalled, not read).
; Setup as in pd_setup: DIV 1, SHIFTCFG 5 (OSR threshold 5: one symbol); lane 1: NRZ table used only to feed the CRC unit, P = 1, LSR threshold 8,
; least significant bit first, CRC polynomial 0x04C11DB7 width 32 (the register is preset to all ones by MOV crc). Start with the PC at label init (address 16).
; FIFO words: the header and data object bytes of one packet, bit 8 set on the last byte. The program pushes to engine 0 (PUSH other): one word per bit (1 = 0, 2 = 1),
; 64 preamble bits, the SOP K-codes, 4b5b symbols through the jump table at addresses 0 to 15, the CRC-32 (bit-reversed, inverted register), the EOP K-code,
; then operation 3 (line low) and operation 4 with the 1 ms receive timeout, so the chip listens for the GoodCRC.
  JMP always, sym0
  JMP always, sym1
  JMP always, sym2
  JMP always, sym3
  JMP always, sym4
  JMP always, sym5
  JMP always, sym6
  JMP always, sym7
  JMP always, sym8
  JMP always, sym9
  JMP always, sym10
  JMP always, sym11
  JMP always, sym12
  JMP always, sym13
  JMP always, sym14
  JMP always, sym15
init: LANE crcon
  LANE tx
main: PULL
  MOV t, osr
  SET y, 31
pre: SET x, 1
  MOV isr, x
  PUSH other
  SET x, 2
  MOV isr, x
  PUSH other
  JMP y--, pre
  SET x, 31
  SET y, 24
  JMP always, send5
sop1: SET x, 34
  SET y, 24
  JMP always, send5
sop2: SET x, 37
  SET y, 24
  JMP always, send5
sop3: SET x, 40
  SET y, 17
  JMP always, send5
start: SET x, 0
  MOV x, ~x
  MOV crc, x
  MOV osr, t
  MOV lsr, osr
  JMP always, bytego
send5: MOV osr, y
s5: OUT y, 1
  ADD y, 1
  MOV isr, y
  PUSH other
  JMP !osre, s5
  MOV osr, x
  OUT pc, 8
bytego: SET x, 57
  MOV osr, t
  OUT pc, 4
lo: SET x, 61
  MOV osr, t
  OUT null, 4
  OUT pc, 4
hi: MOV osr, t
  OUT null, 8
  OUT y, 4
  JMP !y, next
  ADD y, -1
  JMP !y, crc0
  ADD y, -1
  JMP !y, crc1
  ADD y, -2
  JMP !y, crc2
  ADD y, -2
  JMP !y, crc3
  SET x, 108
  SET y, 13
  JMP always, send5
next: PULL
  MOV lsr, osr
  MOV t, osr
  JMP always, bytego
crc0: MOV y, ::crc
  MOV y, ~y
  LANE disable
  MOV lsr, y
  MOV osr, lsr
  OUT y, 8
  MOV lsr, osr
  ADD y, 512
  MOV t, y
  JMP always, bytego
crc1: MOV osr, lsr
  OUT y, 8
  MOV lsr, osr
  ADD y, 1024
  MOV t, y
  JMP always, bytego
crc2: MOV osr, lsr
  OUT y, 8
  MOV lsr, osr
  ADD y, 1536
  MOV t, y
  JMP always, bytego
crc3: MOV osr, lsr
  OUT y, 8
  MOV lsr, osr
  ADD y, 2048
  MOV t, y
  JMP always, bytego
fin: SET y, 3
  MOV isr, y
  PUSH other
  SET y, 4
  MOV isr, y
  PUSH other
  SET y, 15000
  MOV isr, y
  PUSH other
  JMP always, main
sym0: SET y, 30
  JMP always, send5
sym1: SET y, 9
  JMP always, send5
sym2: SET y, 20
  JMP always, send5
sym3: SET y, 21
  JMP always, send5
sym4: SET y, 10
  JMP always, send5
sym5: SET y, 11
  JMP always, send5
sym6: SET y, 14
  JMP always, send5
sym7: SET y, 15
  JMP always, send5
sym8: SET y, 18
  JMP always, send5
sym9: SET y, 19
  JMP always, send5
sym10: SET y, 22
  JMP always, send5
sym11: SET y, 23
  JMP always, send5
sym12: SET y, 26
  JMP always, send5
sym13: SET y, 27
  JMP always, send5
sym14: SET y, 28
  JMP always, send5
sym15: SET y, 29
  JMP always, send5
