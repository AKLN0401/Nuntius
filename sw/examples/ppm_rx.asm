; RC PPM (CPPM) sum-signal capture (sw/protocols_ppm.py, ppm_rx_prog; description from memory, no standard document).
; Setup as in scn_ppm_rx: engine 0 DIV 1, SHIFTCFG 0; logical input 0 = ui_in[3], idle high. Per separator pulse two words are pushed: the clock timestamp
; of the falling edge and then of the rising edge. The host decoder takes differences: channel = fall to fall, separator width = fall to rise, an interval
; above 2.7 ms is the sync gap that closes the frame.
L0: WAIT 0, pin, 0
  IN time, 32
  PUSH
  WAIT 1, pin, 0
  IN time, 32
  PUSH
  JMP always, L0
