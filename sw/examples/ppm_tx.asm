; RC PPM (CPPM) sum-signal generator (sw/protocols_ppm.py, ppm_tx_prog; description from memory, no standard document).
; Setup as in scn_ppm_tx: engine 0 DIV 60 (one tick is 1 us at 60 MHz), SHIFTCFG 0; pad 0 (uo_out[0]) is logical pin 0, idle high (low pulses, 350 us wide).
; FIFO word: the interval in us from this pulse start to the next (a channel value of 1000 to 2000, or the sync gap: 22500 minus the channel sum, computed by the host).
; The two count-down loops are the interval: 350 us low, then the rest high; the constants 5 and 4 are the instructions around the loops, so a word of w us
; gives an interval of exactly w us while the FIFO is not empty. Frame: 8 channel words then the sync-gap word.
  SET pins, 1
L1: PULL
  SET pins, 0
  MOV x, osr
  ADD x, -354
  SET y, 345
L6: JMP y--, L6
  SET pins, 1
L8: JMP x--, L8
  JMP always, L1
