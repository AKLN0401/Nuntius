; Quadrature move generator on engine 1: logical outputs 0, 1, 2 = A, B, Z (owners: uo_out[0..2]), DIV 1, SHIFTCFG 0. TX FIFO words: N, then M (each at
; least 1). Emits N forward counts (A leads B), then M backward counts, one count every 4 ticks (SET delay = period - 2; the count after the reversal comes
; 2 ticks later). Z is high exactly in state 11. Each state is a SET pins / JMP x-- pair, so the program counter holds the state index.
  SET pins, 0
  PULL
  OUT x, 32
  PULL
  OUT y, 32
  ADD x, -1
  ADD y, -1
  JMP always, L12
L8: SET pins, 0 delay=2
  JMP x--, L12
  MOV x, y
  JMP always, L33
L12: SET pins, 1 delay=2
  JMP x--, L16
  MOV x, y
  JMP always, L24
L16: SET pins, 7 delay=2
  JMP x--, L20
  MOV x, y
  JMP always, L27
L20: SET pins, 2 delay=2
  JMP x--, L8
  MOV x, y
  JMP always, L30
L24: SET pins, 0 delay=2
  JMP x--, L33
  JMP always, L36
L27: SET pins, 1 delay=2
  JMP x--, L24
  JMP always, L36
L30: SET pins, 7 delay=2
  JMP x--, L27
  JMP always, L36
L33: SET pins, 2 delay=2
  JMP x--, L30
  JMP always, L36
L36: JMP always, L36
