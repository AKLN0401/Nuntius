; Qi receiver-to-transmitter packet, differential bi-phase at 2 kbit/s time-scaled by 100 (sw/trial/qi.py). Setup as in scn_qi_tx: engine 0 DIV 5,
; SHIFTCFG 0x20 (OSR shifts left, MSB first), logical pin 0 owns uo_out[0]. A FIFO word is 32 half-bit levels (1 = high), first half bit in bit 31;
; a half bit is 30 ticks. The last OUT of a word is shortened by the JMP, PULL, and SET that follow it.
  SET pins, 0
main: PULL
  SET y, 30
loop: OUT pins, 1 delay=28
  JMP y--, loop
  OUT pins, 1 delay=26
  JMP always, main
