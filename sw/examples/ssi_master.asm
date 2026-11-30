; SSI master: 13-bit word, MSB first, 1 MHz clock (half period 30 ticks), 25 us wait between reads.
; Logical output 0 is the clock (idle high), logical input 0 the data line. One token (any word) in the TX
; FIFO starts one read of 14 clock pulses; the first pulse only latches the encoder. Data is sampled at the
; end of each low phase; the word is pushed to the RX FIFO. SHIFTCFG: ISR shifts left, no autopush.
  SET pins, 1
L1: PULL
  SET x, 12
  SET pins, 0 delay=29
  SET pins, 1 delay=29
L5: SET pins, 0 delay=28
  IN pins, 1
  SET pins, 1 delay=28
  JMP x--, L5
  PUSH
  SET y, 1500
L11: JMP y--, L11
  JMP always, L1
