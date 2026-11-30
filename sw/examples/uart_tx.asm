; 8N1 UART transmitter on logical output pin 0, 4 engine ticks per bit.
; Bytes come from the TX FIFO (low byte first). Set the engine DIV so that 4 ticks are one bit time.
  SET pins, 1
next: PULL
  SET x, 7
  SET pins, 0 delay=3
bit: OUT pins, 1 delay=2
  JMP x--, bit
  SET pins, 1 delay=2
  JMP always, next
