; MIDI 1.0 receiver with running status, 31 250 baud (MIDI 1.0 Detailed Specification). Setup as in scn_midi_rx: engine 0 DIV 128
; (15 ticks per bit), SHIFTCFG 0 (ISR shifts right); INSEL 0 = ui_in[3]. Reassembles channel messages with two data bytes and pushes
; status << 24 | data2 << 16 | data1 << 8 (low byte unspecified). A new status byte discards a partly received message, and data bytes
; before the first status byte are ignored. T holds 0x100 | the low 7 bits of the running status, or 0 if there is none.
; A byte: wait for the stop bit of the previous byte (line high), then the falling edge of the start bit, then sample 20 ticks later
; (mid-bit of data bit 0) and every 15 ticks; the byte ends in bits 31:24 of the ISR.
  ; No running status.
  SET t, 0
  ; First byte of a message: a status byte sets running status, a data byte repeats it.
first: WAIT 1, pin, 0
  WAIT 0, pin, 0
  SET x, 6 delay=19
byte1_bit: IN pins, 1 delay=13
  JMP x--, byte1_bit
  IN pins, 1
  ; Split the byte: y = status flag (bit 7), x = low 7 bits.
  MOV osr, isr
  OUT null, 24
  OUT x, 7
  OUT y, 1
  JMP !y, d1
  ; Status byte: T = 0x100 | low 7 bits; start a new message.
  ADD x, 256
  MOV t, x
  JMP always, first
  ; Data byte 1: ignored if there is no running status.
d1: MOV x, t
  JMP !x, first
  ; Second byte; a status byte here replaces running status and restarts.
byte2: WAIT 1, pin, 0
  WAIT 0, pin, 0
  SET x, 6 delay=19
byte2_bit: IN pins, 1 delay=13
  JMP x--, byte2_bit
  IN pins, 1
  MOV osr, isr
  OUT null, 24
  OUT x, 7
  OUT y, 1
  JMP !y, d2
  ADD x, 256
  MOV t, x
  JMP always, first
  ; Data byte 2: push the message with the running status in bits 31:24 (status << 24 | data2 << 16 | data1 << 8).
d2: MOV x, t
  IN x, 7
  SET x, 1
  IN x, 1
  PUSH
  JMP always, first
