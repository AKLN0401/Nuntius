; SMPTE linear timecode generator, 30 fps (sw/protocols_ltc.py, ltc_tx_prog; description from memory of SMPTE ST 12-1, time scaled 1/10).
; Setup as in scn_ltc_tx: engine 0 DIV 50 (50 ticks per cell, 2500 clocks: 24000 bit/s at 60 MHz), SHIFTCFG 0x50 (OSR shifts right, autopull after 16 bits); logical pin 0 owns uo_out[0], idle low.
; FIFO words: the 80-bit frame as five 16-bit words, bit 0 of the frame first. X holds the line level: every cell toggles it at the cell start, a 1 toggles it again half a cell later.
  SET pins, 0
  SET x, 0
L2: OUT y, 1
  MOV x, ~x
  MOV pins, x delay=22
  JMP !y, L9
  MOV x, ~x
  MOV pins, x delay=21
  JMP always, L2
L9: JMP always, L2 delay=23
