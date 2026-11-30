; UART bridge, engine 1: send each byte that engine 0 pushed, 8N1 at 8 ticks per bit. Setup as in
; scn_uart_bridge: engine 1 DIV 40, SHIFTCFG 0. OUT null, 24 drops the zeros below the byte in bits 31:24.
  SET pins, 1
next: PULL
  OUT null, 24
  SET x, 7
  SET pins, 0 delay=7
bit: OUT pins, 1 delay=6
  JMP x--, bit
  SET pins, 1 delay=6
  JMP always, next
