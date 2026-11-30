; WS2812 LED chain. Setup as in scn_ws2812: DIV 1, SHIFTCFG 0x78 (OSR threshold 24, shift left,
; autopull); one FIFO word per LED, its three colour bytes in bits 31:8, sent from bit 31.
; 800 kHz at 60 MHz: 75 clocks per bit; high 24 clocks for 0, 48 for 1. Engine divider 1. The next bit
; is fetched while the line is low, so an empty FIFO stalls the engine with the line low.
  SET pins, 0
  OUT y, 1
bit: SET pins, 1
  JMP !y, zero
  SET t, 0 delay=31
  SET t, 0 delay=13
  SET pins, 0 delay=23
  JMP always, tail
zero: SET t, 0 delay=21
  SET pins, 0 delay=31
  SET t, 0 delay=16
tail: OUT y, 1
  JMP always, bit
