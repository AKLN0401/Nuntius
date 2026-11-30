; SD card in SPI mode, engine 0: SPI master commanded from its TX FIFO by engine 1 (sd_read.asm). Setup as in scn_sd_read: DIV 3,
; SHIFTCFG 0x2020 (OSR and ISR shift left). Logical outputs: pin 0 MOSI (pad 0), pin 1 SCK (pad 1), pin 2 CS_n (pad 2); logical
; input 0 is MISO (INSEL pad 0, ui_in[3]). Mode 0, MSB first. Slow rate: 65 ticks per bit, 308 kHz; fast rate: 7 ticks per bit, 2.9 MHz.
; Command header word: kind in bits 13:12, operand below. SLOW 0 and FAST 3 read n + 1 bytes of 0xFF (n in bits 11:0) and push each
; to engine 1 in bits 31:24. FRAME 1 takes two more words (command byte and argument bits 31:8; argument bits 7:0 and CRC7 byte in
; bits 15:0), sends the six bytes, polls up to nine bytes for the R1 response (MSB 0) and pushes the last byte polled. IDLE 2
; holds CS_n high for n + 1 clocks.
  SET pindirs, 7
  SET pins, 5
L2: PULL
  OUT null, 18
  OUT y, 2
  JMP !y, L20
  ADD y, -1
  JMP !y, L40
  ADD y, -1
  JMP !y, L91
  OUT x, 12
L11: SET y, 7
L12: SET pins, 3 delay=1
  IN pins, 1
  SET pins, 1 delay=1
  JMP y--, L12
  IN null, 24
  PUSH other
  JMP x--, L11
  JMP always, L2
L20: OUT x, 12
L21: SET y, 0
  MOV osr, ~y
  OUT null, 24
L24: OUT y, 1
  JMP !y, L31
  SET pins, 1 delay=30
  SET pins, 3 delay=29
  IN pins, 1
  JMP !osre, L24
  JMP always, L35
L31: SET pins, 0 delay=30
  SET pins, 2 delay=29
  IN pins, 1
  JMP !osre, L24
L35: SET pins, 1 delay=30
  IN null, 24
  PUSH other
  JMP x--, L21
  JMP always, L2
L40: PULL
L41: OUT y, 1
  JMP !y, L48
  SET pins, 1 delay=30
  SET pins, 3 delay=29
  IN pins, 1
  JMP !osre, L41
  JMP always, L52
L48: SET pins, 0 delay=30
  SET pins, 2 delay=29
  IN pins, 1
  JMP !osre, L41
L52: SET pins, 1 delay=30
  PULL
  OUT null, 16
L55: OUT y, 1
  JMP !y, L62
  SET pins, 1 delay=30
  SET pins, 3 delay=29
  IN pins, 1
  JMP !osre, L55
  JMP always, L66
L62: SET pins, 0 delay=30
  SET pins, 2 delay=29
  IN pins, 1
  JMP !osre, L55
L66: SET pins, 1 delay=30
  SET x, 8
L68: SET y, 0
  MOV osr, ~y
  OUT null, 24
L71: OUT y, 1
  JMP !y, L78
  SET pins, 1 delay=30
  SET pins, 3 delay=29
  IN pins, 1
  JMP !osre, L71
  JMP always, L82
L78: SET pins, 0 delay=30
  SET pins, 2 delay=29
  IN pins, 1
  JMP !osre, L71
L82: SET pins, 1 delay=30
  MOV osr, isr
  OUT null, 24
  OUT y, 1
  JMP !y, L88
  JMP x--, L68
L88: IN null, 24
  PUSH other
  JMP always, L2
L91: OUT x, 12
  SET pins, 5 delay=30
L93: SET pins, 7 delay=30
  SET pins, 5 delay=29
  JMP x--, L93
  JMP always, L2
