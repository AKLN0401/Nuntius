; MIDI 1.0 transmitter with running status, 31 250 baud (MIDI 1.0 Detailed Specification, Transport and Data Format). Setup as in
; scn_midi_tx: engine 0 DIV 128 (15 ticks of 128 clocks per bit, 1920 clocks), SHIFTCFG 0; logical pin 0 owns uo_out[0] (pad 0), push-pull,
; idle high. FIFO word: status | data1 << 8 | data2 << 16 (two-data-byte channel messages). The status byte is sent only when it differs
; from the previous one, so a repeated status runs as running status; T holds the last status and 0 never occurs as a status.
; Each byte is 8N1: a low start bit, eight data bits LSB first, a high stop bit; the three byte routines are written out.
  ; Line idle high; T = no running status.
  SET pins, 1
  SET t, 0
  ; Next message word; y = status, x = last status.
loop: PULL
  MOV isr, osr
  OUT y, 8
  MOV x, t
  ; Same status as before: skip it (running status).
  JMP x!=y, send_status
  JMP always, data1
  ; Send the status byte.
send_status: MOV t, y
  MOV osr, isr
  SET x, 7
  SET pins, 0 delay=14
status_bit: OUT pins, 1 delay=13
  JMP x--, status_bit
  SET pins, 1 delay=13
  ; Send data byte 1, then data byte 2.
data1: SET x, 7
  SET pins, 0 delay=14
data1_bit: OUT pins, 1 delay=13
  JMP x--, data1_bit
  SET pins, 1 delay=13
  SET x, 7
  SET pins, 0 delay=14
data2_bit: OUT pins, 1 delay=13
  JMP x--, data2_bit
  SET pins, 1 delay=13
  JMP always, loop
