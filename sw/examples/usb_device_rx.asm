; Low-speed USB device, engine 0 (receiver and service). Setup as in protocols_usbdev.configure:
; lane 0 with table protocols_usbdev.rx_table() RX, P = 40, sample at 20, hard sync on either edge,
; K = 6 (sel1 = counter hit), sel2 = pin B, no FIFO attach, MSB-first LSR, CRC 0x8005 width 16;
; engine DIV 2, SHIFTCFG 18 (OSR threshold for the length clamp). D+ on uio_in[0], D- on uio_in[1]
; (INSEL of engine 0 inputs 0 and 1 = pads 5 and 6).
; The lane decodes NRZI, drops stuff bits, and turns SE0 into one decoded 1 with the event flag; between
; packets, SE0 for six bit times is a bus reset, which the engine forwards as a packet with PID byte 0. The
; engine reads each decoded bit from the LSR, cuts the packet into 16-bit words, and pushes them to
; engine 1: low 16 bits tag (0 chunk, 0x100 + 15 - r trailer), high 16 bits payload. After the trailer it
; serves engine 1: 0 re-arms, 1..254 returns a descriptor halfword or runs a routine (save: the next word
; goes to T; restore: T is returned), 255 then two words (clamped wLength, request) parses the SETUP data.
; T holds engine 1's committed data-stage state, so a repeated IN after a lost ACK resends the same packet.
L0: LANE disable
  LANE state, 2
  LANE clrcnt
  LANE clrevent
  LANE crcoff
  SET x, 0
  MOV isr, x
  LANE rx
  SET y, 15
L9: WAIT 0, lane, lsr_empty
  JMP event, L121
  MOV x, lsr
  MOV lsr, x
  IN x, 1
  JMP y--, L9
  PUSH other
  SET x, 65535
  MOV crc, x
  LANE crcon
L19: SET y, 15
L20: WAIT 0, lane, lsr_empty
  JMP event, L28
  MOV x, lsr
  MOV lsr, x
  IN x, 1
  JMP y--, L20
  PUSH other
  JMP always, L19
L28: MOV x, y
  ADD x, -15
  JMP !x, L35
  MOV x, y
L32: IN null, 1
  JMP x--, L32
  PUSH other
L35: MOV x, y
  ADD x, 256
  IN x, 16
  MOV x, crc
  IN x, 16
  PUSH other
L41: PULL
  OUT x, 8
  JMP !x, L0
  ADD x, -255
  JMP !x, L49
  ADD x, 255
  MOV osr, x
  OUT pc, 8
L49: PULL
  MOV t, osr
  PULL
  OUT x, 8
  OUT y, 8
  JMP !x, L59
  ADD x, -128
  JMP !x, L60
  SET y, 255
  JMP always, L60
L59: ADD y, 64
L60: MOV x, y
  ADD x, -6
  JMP !x, L91
  ADD x, -63
  JMP !x, L82
  ADD x, -4
  JMP !x, L70
L67: SET x, 7
  MOV isr, x
  JMP always, L116
L70: OUT y, 8
  OUT x, 8
  JMP !x, L74
  JMP always, L67
L74: MOV x, y
  JMP !x, L79
  ADD x, -1
  JMP !x, L79
  JMP always, L67
L79: SET x, 6
  MOV isr, x
  JMP always, L116
L82: OUT y, 8
  OUT x, 8
  JMP !x, L86
  JMP always, L67
L86: SET x, 4
  IN x, 16
  MOV x, y
  IN x, 16
  JMP always, L116
L91: OUT x, 8
  JMP !x, L94
  JMP always, L67
L94: OUT x, 8
  ADD x, -1
  JMP !x, L100
  ADD x, -1
  JMP !x, L102
  JMP always, L67
L100: SET x, 2
  JMP always, L103
L102: SET x, 8194
L103: MOV y, t
  MOV osr, x
L105: JMP !y, L110
  ADD y, -1
  ADD x, 8
  OUT null, 1
  JMP !osre, L105
L110: ADD x, 1
  MOV t, x
  ADD x, -1
  IN x, 16
  SET x, 0
  IN x, 16
L116: PUSH other
  JMP always, L41
L118: MOV isr, y
  PUSH other
  JMP always, L41
L121: SET x, 0
  MOV isr, x
  PUSH other
  SET x, 256
  MOV isr, x
  PUSH other
  JMP always, L41
  PULL
  MOV t, osr
  JMP always, L41
  MOV y, t
  JMP always, L118
  SET y, 274
  JMP always, L118
  SET y, 272
  JMP always, L118
  SET y, 0
  JMP always, L118
  SET y, 2048
  JMP always, L118
  SET y, 4617
  JMP always, L118
  SET y, 1
  JMP always, L118
  SET y, 256
  JMP always, L118
  SET y, 0
  JMP always, L118
  SET y, 256
  JMP always, L118
  SET y, 521
  JMP always, L118
  SET y, 18
  JMP always, L118
  SET y, 257
  JMP always, L118
  SET y, 32768
  JMP always, L118
  SET y, 2354
  JMP always, L118
  SET y, 4
  JMP always, L118
  SET y, 0
  JMP always, L118
  SET y, 255
  JMP always, L118
  SET y, 0
  JMP always, L118
