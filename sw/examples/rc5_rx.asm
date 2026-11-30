; Philips RC-5 infrared receiver (sw/protocols_rc5.py, rc5_rx_prog; description from memory, no Philips document read).
; Setup as in scn_rc5_rx: engine 0 DIV 127, SHIFTCFG 1 << 13 (ISR shifts left); INSEL 0 = ui_in[3], an active-high envelope. Time is scaled by 1/10.
; The rising edge in the middle of S1 starts a frame; after each mid-bit edge the firmware waits 1.5 half bits, samples the first half of the next bit
; (the inverse of the bit) and waits up to one more half bit for the next mid-bit edge. After 14 bits it pushes the frame bits (S1, S2, toggle, address,
; command) or 0xFFFFFFFF if an edge is missing, then waits for 3 half bits of low line.
L0: SET t, 125
  WAIT 1, pin, 0, tmo
  JMP to, L4
  JMP always, L0
L4: WAIT 1, pin, 0
  SET x, 1
  IN x, 1
  SET y, 12
L8: SET t, 0 delay=31
  SET t, 0 delay=25
  JMP pin, L18
  SET x, 1
  IN x, 1
  SET t, 42
  WAIT 1, pin, 0, tmo
  JMP to, L25
  JMP y--, L8
  JMP always, L23
L18: IN null, 1
  SET t, 42
  WAIT 0, pin, 0, tmo
  JMP to, L25
  JMP y--, L8
L23: PUSH
  JMP always, L0
L25: SET x, 0
  MOV isr, ~x
  PUSH
  JMP always, L0
