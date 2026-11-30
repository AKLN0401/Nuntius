; JTAG bridge for the remote_bitbang interop demo (sw/interop/jtag_bridge.py). Setup: DIV 5, SHIFTCFG 0x4000
; (ISR autopush at 32 bits); TCK pad 0 is logical output 2, TMS pad 1 is output 0, TDI pad 2 is output 1;
; TDO is logical input 0.
; Commands from the TX FIFO: a header (bits 15:0 = clocks - 1, bit 16 = push the partial result word at the
; end), then one word per 16 clocks holding (TMS, TDI) pairs, TMS in the even bit. TDO is sampled while TCK
; is high; full 32-sample words are autopushed, a partial last word is pushed by the header's flag.
  SET pins, 0
cmd: PULL
  SET y, 0
  MOV isr, y
  OUT x, 16
  OUT y, 1
  MOV t, y
  OUT null, 15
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
