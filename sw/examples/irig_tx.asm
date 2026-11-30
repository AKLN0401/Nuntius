; IRIG-B time code generator, unmodulated B00x (sw/protocols_irig.py, irig_tx_prog; description from memory of IRIG Standard 200, time scaled 1/100).
; Setup as in scn_irig_tx: engine 0 DIV 75 (80 ticks per position, 6000 clocks: 10 000 positions per second at 60 MHz), SHIFTCFG 0x54 (OSR shifts right, autopull after 20 bits); logical pin 0 owns uo_out[0], idle low.
; FIFO words: ten symbols of 2 bits each, first symbol in bits 1:0 (0 = 2 ms pulse, 1 = 5 ms, 2 = 8 ms position marker). A pulse is high for 16 + 24 x ticks. Y starts at 2 and falls with X in the high loop, so the low loop
; runs 2 - X passes of 24 ticks and the position is 80 ticks for every symbol.
  SET pins, 0
L1: OUT x, 2
  SET y, 2
  SET pins, 1 delay=14
L4: JMP !x, L8
  ADD y, -1
  ADD x, -1 delay=20
  JMP always, L4
L8: SET pins, 0 delay=12
L9: JMP !y, L1
  ADD y, -1 delay=21
  JMP always, L9
