; Low-speed USB device, engine 1 (device state and transmitter). Setup as in protocols_usbdev.configure:
; lane 1 with table protocols_usbdev.tx_table() TX, P = 40, K = 6, LSR threshold 8, CRC 0x8005 width 16;
; engine DIV 2. D+ and D- on pads 7 and 8 (uio[0], uio[1]), engine 1 logical pins 0 and 1.
; ISR holds the control-transfer state, T the device address (see dev_prog in protocols_usbdev.py). The
; engine reads packets from its TX FIFO as pushed by engine 0, decides, waits out the turnaround, and
; sends ACK, NAK, STALL, or a DATA packet whose bytes it fetches from engine 0's table. A host ACK
; commits the state to engine 0 and applies a pending address; an IN in the data stage first restores the
; committed state, so a lost ACK makes the device resend the same packet with the same toggle. A bus
; reset (PID byte 0 from engine 0) returns it to address 0 and idle. The EOP is sent
; by the lane through states 2 to 4 of the transmit table.
L0: PULL
  OUT null, 16
  OUT null, 8
  OUT x, 8
  ADD x, -45
  JMP !x, L30
  ADD x, -60
  JMP !x, L46
  ADD x, -120
  JMP !x, L38
  ADD x, 30
  JMP !x, L73
  ADD x, 120
  JMP !x, L120
  ADD x, -135
  JMP !x, L237
  ADD x, 210
  JMP !x, L252
L18: PULL
  OUT x, 16
  JMP !x, L18
L21: MOV y, isr
  SET x, 0
  MOV isr, x
  PUSH other
  MOV isr, y
  JMP always, L0
L27: SET x, 0
  MOV isr, x
  JMP always, L21
L30: PULL
  OUT null, 16
  OUT x, 11
  MOV y, t
  JMP x!=y, L18
  SET x, 1
  MOV isr, x
  JMP always, L18
L38: PULL
  OUT null, 16
  OUT x, 11
  MOV y, t
  JMP x!=y, L18
  SET x, 5
  MOV isr, x
  JMP always, L18
L46: PULL
  OUT null, 16
  OUT x, 11
  MOV y, t
  JMP x!=y, L18
  PULL
  OUT x, 16
  ADD x, -271
  JMP !x, L56
  JMP always, L21
L56: MOV osr, isr
  OUT x, 3
  ADD x, -2
  JMP !x, L69
  ADD x, -1
  JMP !x, L145
  ADD x, -1
  JMP !x, L150
  ADD x, -3
  JMP !x, L143
  ADD x, 1
  JMP !x, L150
  JMP always, L141
L69: MOV x, isr
  ADD x, 1
  MOV isr, x
  JMP always, L141
L73: MOV osr, isr
  OUT x, 3
  ADD x, -1
  JMP !x, L78
  JMP always, L18
L78: PULL
  OUT x, 16
  JMP x--, L27
  OUT x, 16
  IN x, 16
  PULL
  OUT x, 16
  JMP x--, L27
  OUT x, 16
  IN x, 16
  PULL
  OUT x, 16
  JMP x--, L27
  PULL
  OUT x, 16
  JMP x--, L27
  OUT y, 8
  OUT x, 8
  JMP !x, L98
  SET y, 255
L98: PULL
  OUT x, 16
  JMP x--, L27
  PULL
  OUT x, 16
  ADD x, -271
  JMP !x, L106
  JMP always, L27
L106: OUT x, 16
  ADD x, -26
  JMP !x, L110
  JMP always, L27
L110: MOV osr, isr
  SET x, 255
  MOV isr, x
  PUSH other
  MOV isr, y
  PUSH other
  MOV isr, osr
  PUSH other
  SET x, 466
  JMP always, L157
L120: MOV osr, isr
  OUT x, 3
  ADD x, -5
  JMP !x, L125
  JMP always, L18
L125: PULL
  OUT x, 16
  JMP x--, L21
  PULL
  OUT x, 16
  ADD x, -271
  JMP !x, L133
  JMP always, L21
L133: OUT x, 16
  ADD x, -26
  JMP !x, L137
  JMP always, L21
L137: SET x, 0
  MOV isr, x
  SET x, 210
  JMP always, L157
L141: SET x, 90
  JMP always, L157
L143: SET x, 30
  JMP always, L157
L145: SET x, 131
  MOV isr, x
  PUSH other
  PULL
  MOV isr, osr
L150: MOV osr, isr
  OUT null, 11
  OUT x, 1
  JMP !x, L156
  SET x, 195
  JMP always, L157
L156: SET x, 75
L157: SET y, 1
L158: JMP y--, L158 delay=31
  SET y, 128
  MOV osr, y
  MOV lsr, osr
  LANE tx
  WAIT 1, lane, lsr_empty
  MOV osr, x
  MOV lsr, osr
  OUT y, 1
  JMP !y, L171
  SET x, 65535
  MOV crc, x
  JMP always, L202
L171: OUT null, 7
  OUT y, 1
  JMP !y, L176
  PULL
  MOV isr, osr
L176: WAIT 1, lane, lsr_empty
  JMP always, L232
L178: WAIT 1, lane, lsr_empty
  LANE crcon
  MOV osr, x
  MOV lsr, osr
  MOV x, isr
  ADD x, 248
  MOV isr, x
  MOV osr, isr
  OUT null, 3
  OUT x, 5
  JMP !x, L221
  WAIT 1, lane, lsr_empty
  MOV osr, y
  MOV lsr, osr
  MOV x, isr
  ADD x, 248
  MOV isr, x
  MOV osr, isr
  OUT null, 3
  OUT x, 5
  MOV osr, isr
  OUT null, 8
  OUT x, 3
  JMP !x, L221
L202: MOV osr, isr
  OUT null, 3
  OUT x, 5
  JMP !x, L221
  MOV osr, isr
  OUT null, 8
  OUT x, 5
  OUT y, 1
  ADD x, 133
  JMP !y, L213
  ADD x, 18
L213: MOV y, isr
  MOV isr, x
  PUSH other
  MOV isr, y
  PULL
  OUT x, 8
  OUT y, 8
  JMP always, L178
L221: WAIT 1, lane, lsr_empty
  LANE crcoff
  MOV osr, ::crc
  OUT null, 16
  OUT x, 16
  MOV osr, ~x
  MOV lsr, osr
  WAIT 1, lane, lsr_empty
  OUT null, 8
  MOV lsr, osr
  WAIT 1, lane, lsr_empty
L232: LANE state, 2
  SET x, 0 delay=31
  SET x, 0 delay=31
  LANE disable
  JMP always, L21
L237: MOV y, isr
  SET x, 128
  MOV isr, x
  PUSH other
  MOV isr, y
  PUSH other
  MOV isr, y
  MOV osr, isr
  OUT x, 3
  ADD x, -4
  JMP !x, L249
  JMP always, L18
L249: MOV osr, isr
  OUT null, 16
  OUT x, 16
L252: MOV t, x
  SET x, 0
  MOV isr, x
  JMP always, L18
