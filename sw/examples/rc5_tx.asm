; Philips RC-5 infrared transmitter (sw/protocols_rc5.py, rc5_tx_prog; description from memory, no Philips document read).
; Setup as in scn_rc5_tx: engine 0 DIV 127 (42 ticks = 5334 clocks per half bit), SHIFTCFG 1 << 5 (OSR shifts left); logical pin 0 owns uo_out[0], idle low,
; carrying the envelope only (no 36 kHz carrier). Time is scaled by 1/10 (889 us is 88.9 us). FIFO word: toggle in bit 11, address in bits 10:6, command in bits 5:0.
; The firmware sends S1 and S2 (both 1) and the 12 bits most significant first: a 1 is low then high, a 0 is high then low. Frame starts are 5386 ticks apart
; (684 022 clocks, 114.004 ms at the real scale) while the FIFO holds words.
  SET pins, 0
L1: PULL
  OUT null, 20
  SET y, 11
  SET pins, 0 delay=31
  SET t, 0 delay=9
  SET pins, 1 delay=31
  SET t, 0 delay=9
  SET pins, 0 delay=31
  SET t, 0 delay=9
  SET pins, 1 delay=31
  SET t, 0 delay=7
L12: OUT x, 1
  JMP !x, L19
  SET pins, 0 delay=31
  SET t, 0 delay=9
  SET pins, 1 delay=31
  SET t, 0 delay=5
  JMP always, L23
L19: SET pins, 1 delay=31
  SET t, 0 delay=9
  SET pins, 0 delay=31
  SET t, 0 delay=6
L23: JMP y--, L12
  SET t, 0 delay=1
  SET pins, 0
  SET x, 4203
L27: JMP x--, L27
  JMP always, L1
