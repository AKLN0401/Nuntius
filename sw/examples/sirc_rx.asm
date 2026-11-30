; Sony SIRC infrared receiver (sw/protocols_sirc.py, sirc_rx_prog; description from memory, no Sony document read).
; Setup as in scn_sirc_rx: engine 0 DIV 120, SHIFTCFG 0; INSEL 0 = ui_in[3], an active-high envelope. Time is scaled by 1/10.
; A rising edge starts a frame; the line must be high 3 units later and fall within 2 more (start mark). Each later mark is sampled 1.5 units after its rising
; edge (high is a 1, which must fall within 1.5 more units); a space of 2 units ends the frame. The program pushes bit count << 24 | bits (first bit in bit 0),
; or 0xFFFFFFFF for a fault (followed by 3 units of low line). More than 23 bits is a fault.
L0: SET t, 89
  WAIT 1, pin, 0, tmo
  JMP to, L4
  JMP always, L0
L4: WAIT 1, pin, 0
  SET t, 0 delay=31
  SET t, 0 delay=31
  SET t, 0 delay=23
  JMP pin, L10
  JMP always, L29
L10: SET t, 60
  WAIT 0, pin, 0, tmo
  JMP to, L29
  SET x, 0
  SET y, 23
L15: SET t, 60
  WAIT 1, pin, 0, tmo
  JMP to, L33
  SET t, 0 delay=31
  SET t, 0 delay=9
  JMP pin, L23
  IN null, 1
  JMP always, L27
L23: IN pins, 1
  SET t, 45
  WAIT 0, pin, 0, tmo
  JMP to, L29
L27: ADD x, 1
  JMP y--, L15
L29: SET x, 0
  MOV isr, ~x
  PUSH
  JMP always, L0
L33: IN null, 1
  JMP y--, L33
  IN x, 8
  PUSH
  JMP always, L4
