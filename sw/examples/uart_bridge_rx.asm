; UART bridge, engine 0: receive 8N1 at 8 ticks per bit and PUSH each byte to engine 1's TX FIFO.
; Setup as in scn_uart_bridge: engine 0 DIV 5, SHIFTCFG 0 (byte lands in ISR bits 31:24). Pair with
; uart_bridge_tx.asm on engine 1.
idle: WAIT 0, pin, 0
  SET x, 7 delay=10
bit: IN pins, 1 delay=6
  JMP x--, bit
  PUSH other
  JMP always, idle
