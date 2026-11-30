; IRIG-B time code reader, unmodulated B00x (sw/protocols_irig.py, irig_rx_prog; description from memory of IRIG Standard 200, time scaled 1/100).
; Setup as in scn_irig_rx: engine 0 DIV 75, SHIFTCFG 0x7400 (ISR shifts left, autopush after 20 bits), logical input 0 = ui_in[3] (pulse high).
; After each rising edge the WAIT timeout classifies the pulse width: about 3.6 ms or less is 0, up to 6.7 ms is 1, up to 9.1 ms is a position marker (2), longer is 3. The symbol is shifted into the ISR; every ten symbols one word
; is pushed, first symbol in bits 19:18. The host finds a frame at the second of two consecutive markers.
L0: WAIT 1, pin, 0
  SET t, 26
  WAIT 0, pin, 0, tmo
  JMP to, L6
  SET x, 0
  JMP always, L18
L6: SET t, 22
  WAIT 0, pin, 0, tmo
  JMP to, L11
  SET x, 1
  JMP always, L18
L11: SET t, 16
  WAIT 0, pin, 0, tmo
  JMP to, L16
  SET x, 2
  JMP always, L18
L16: SET x, 3
  WAIT 0, pin, 0
L18: IN x, 2
  JMP always, L0
