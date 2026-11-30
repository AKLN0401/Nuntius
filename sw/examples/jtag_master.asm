; JTAG master. Setup as in scn_jtag: DIV 5; TDO on logical input 0.
; Commands from the TX FIFO: a header (bits 4:0 = clocks - 1, bit 5 = push the sampled TDO bits), then
; one word per 16 clocks holding (TMS, TDI) pairs, TMS in the even bit. Logical outputs: 0 TMS, 1 TDI,
; 2 TCK; logical input 0 is TDO, sampled while TCK is high. TCK idles low.
  SET pins, 0
cmd: PULL
  SET y, 0
  MOV isr, y
  OUT x, 5
  OUT y, 1
  MOV t, y
  OUT null, 26
clk: PULL ifempty
  OUT y, 2
  MOV pins, y delay=1
  ADD y, 4
  MOV pins, y delay=1
  IN pins, 1
  ADD y, -4
  MOV pins, y
  JMP x--, clk
  MOV y, t
  JMP !y, cmd
  PUSH
  JMP always, cmd
