; SMPTE linear timecode reader, 30 fps (sw/protocols_ltc.py, ltc_rx_prog; description from memory of SMPTE ST 12-1, time scaled 1/10).
; Setup as in scn_ltc_rx: engine 0 DIV 50 (50 ticks per cell), SHIFTCFG 0x7000 (ISR shifts left, autopush after 16 bits), logical input 0 = ui_in[3].
; After the first edge, an interval to the next edge that exceeds the WAIT timeout (0.75 cell less 6 ticks of program overhead) is a long interval and decodes as 0; two short intervals decode as 1 (Y remembers the first).
; Each decoded bit is shifted into the ISR; every 16 bits one word is pushed, first bit in bit 15. The host finds the sync word 0011111111111101 in the bit stream. One block per line level, L for waiting on a low line and H for a high one.
  SET y, 0
  WAIT 1, pin, 0
L2: SET t, 31
  WAIT 0, pin, 0, tmo
  JMP to, L12
  JMP !y, L10
  SET y, 0
  SET x, 1
  IN x, 1
  JMP always, L16
L10: SET y, 1
  JMP always, L16
L12: WAIT 0, pin, 0
  SET y, 0
  IN null, 1
  JMP always, L16
L16: SET t, 31
  WAIT 1, pin, 0, tmo
  JMP to, L26
  JMP !y, L24
  SET y, 0
  SET x, 1
  IN x, 1
  JMP always, L2
L24: SET y, 1
  JMP always, L2
L26: WAIT 1, pin, 0
  SET y, 0
  IN null, 1
  JMP always, L2
