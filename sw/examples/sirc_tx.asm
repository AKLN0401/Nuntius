; Sony SIRC infrared transmitter (sw/protocols_sirc.py, sirc_tx_prog; description from memory, no Sony document read).
; Setup as in scn_sirc_tx: engine 0 DIV 120 (30 ticks = 3600 clocks per unit), SHIFTCFG 0; logical pin 0 owns uo_out[0], idle low, carrying the envelope only
; (no 40 kHz carrier). Time is scaled by 1/10 (600 us is 60 us). FIFO word: the frame bits, first bit in bit 0, and a 1 above the last bit (12, 15 or 20 bits).
; The start is a 4-unit mark and a 1-unit space; a 0 is a 1-unit mark, a 1 is a 2-unit mark, each followed by a 1-unit space. Y holds the units left of the
; 75-unit period after the start (69 with the 6 units of start and the spacing code): 2 are taken per 0 and 3 per 1, and the idle after the frame is what is left.
  SET pins, 0
L1: PULL
  SET y, 69
  SET pins, 1 delay=31
  SET t, 0 delay=31
  SET t, 0 delay=31
  SET t, 0 delay=22
  JMP always, L19
L8: MOV x, osr
  ADD x, -1
  JMP !x, L21
  OUT x, 1
  JMP !x, L17
  ADD y, -3
  SET pins, 1 delay=31
  SET t, 0 delay=26
  JMP always, L19
L17: ADD y, -2
  SET pins, 1 delay=29
L19: SET pins, 0 delay=22
  JMP always, L8
L21: SET t, 0 delay=28
  JMP y--, L21
  JMP always, L1
