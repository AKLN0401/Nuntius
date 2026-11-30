; SD card in SPI mode, engine 1: CMD0, CMD8 (check pattern 0x1AA), CMD55 + ACMD41 (HCS) until idle clears, CMD58, then CMD17 of
; block 5 with a start token poll, 512 data bytes and CRC16-CCITT check (SD Physical Layer Simplified Specification, SPI mode).
; Setup as in scn_sd_read: DIV 1, SHIFTCFG 0x2020. Commands go to engine 0 (sd_spi.asm) through PUSH other and responses come back
; through this engine's TX FIFO. Lane 1 is a TX lane on an NRZ table with p = 1, LSR threshold 8, MSB first, CRC unit width 16 and
; polynomial 0x1021, on unused logical pins 6 and 7; every received data and CRC byte is fed to it and the register ends at 0.
; Words to the host: OCR, init status, then if 0 the read status, then if 0 128 data words and the CRC verdict (0 good, 1 bad).
  LANE clrcrc
  LANE crcon
  LANE tx
  SET x, 8271
  MOV isr, x
  PUSH other
  SET x, 4096
  MOV isr, x
  PUSH other
  SET x, 16384
  IN x, 16
  SET x, 0
  IN x, 16
  PUSH other
  SET x, 149
  IN x, 16
  PUSH other
  PULL
  OUT x, 1
  JMP !x, L22
  SET y, 1
  JMP always, L189
L22: OUT x, 7
  ADD x, -1
  JMP !x, L27
  SET y, 2
  JMP always, L189
L27: SET x, 4096
  MOV isr, x
  PUSH other
  SET x, 18432
  IN x, 16
  SET x, 1
  IN x, 16
  PUSH other
  SET x, 43655
  IN x, 16
  PUSH other
  PULL
  OUT x, 8
  ADD x, -1
  JMP !x, L44
  SET y, 3
  JMP always, L189
L44: SET x, 3
  MOV isr, x
  PUSH other
  SET y, 3
L48: PULL
  OUT x, 8
  IN x, 8
  JMP y--, L48
  MOV x, isr
  ADD x, -426
  JMP !x, L57
  SET y, 3
  JMP always, L189
L57: SET t, 20
L58: SET x, 4096
  MOV isr, x
  PUSH other
  SET x, 30464
  IN x, 16
  SET x, 0
  IN x, 16
  PUSH other
  SET x, 101
  IN x, 16
  PUSH other
  PULL
  OUT x, 8
  JMP !x, L76
  ADD x, -1
  JMP !x, L76
  SET y, 4
  JMP always, L189
L76: SET x, 4096
  MOV isr, x
  PUSH other
  SET x, 26944
  IN x, 16
  SET x, 0
  IN x, 16
  PUSH other
  SET x, 119
  IN x, 16
  PUSH other
  PULL
  OUT x, 8
  JMP !x, L101
  ADD x, -1
  JMP !x, L94
  SET y, 4
  JMP always, L189
L94: MOV x, t
  JMP !x, L99
  ADD x, -1
  MOV t, x
  JMP always, L58
L99: SET y, 4
  JMP always, L189
L101: SET x, 4096
  MOV isr, x
  PUSH other
  SET x, 31232
  IN x, 16
  SET x, 0
  IN x, 16
  PUSH other
  SET x, 253
  IN x, 16
  PUSH other
  PULL
  OUT x, 8
  ADD x, 0
  JMP !x, L118
  SET y, 5
  JMP always, L189
L118: SET x, 3
  MOV isr, x
  PUSH other
  SET y, 3
L122: PULL
  OUT x, 8
  IN x, 8
  JMP y--, L122
  MOV osr, isr
  PUSH
  OUT x, 2
  ADD x, -3
  JMP !x, L133
  SET y, 5
  JMP always, L192
L133: SET x, 0
  MOV isr, x
  PUSH
  SET x, 4096
  MOV isr, x
  PUSH other
  SET x, 20736
  IN x, 16
  SET x, 0
  IN x, 16
  PUSH other
  SET x, 1295
  IN x, 16
  PUSH other
  PULL
  OUT x, 8
  ADD x, 0
  JMP !x, L153
  SET y, 1
  JMP always, L192
L153: SET y, 64
L154: SET x, 0
  MOV isr, x
  PUSH other
  PULL
  OUT x, 1
  JMP !x, L166
  OUT null, 6
  OUT x, 1
  JMP !x, L168
  JMP y--, L154
  SET y, 3
  JMP always, L192
L166: SET y, 2
  JMP always, L192
L168: SET x, 0
  MOV isr, x
  PUSH
  LANE clrcrc
  SET x, 12801
  MOV isr, x
  PUSH other
  SET y, 513
L176: PULL
  MOV lsr, osr
  OUT x, 8
  IN x, 8
  PUSH iffull
  WAIT 1, lane, lsr_empty
  JMP y--, L176
  MOV x, crc
  JMP !x, L186
  SET x, 1
L186: MOV isr, x
  PUSH
  JMP always, L194
L189: SET x, 0
  MOV isr, x
  PUSH
L192: MOV isr, y
  PUSH
L194: SET x, 8199
  MOV isr, x
  PUSH other
L197: JMP always, L197
