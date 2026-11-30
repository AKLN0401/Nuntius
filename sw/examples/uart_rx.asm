; 8N1 UART receiver on logical input pin 0, 4 engine ticks per bit.
; SHIFTCFG: ISR threshold 8, shift right, autopush (each byte lands in the own RX FIFO, bits 31:24).
idle: WAIT 0, pin, 0
  SET x, 7 delay=4
bit: IN pins, 1 delay=2
  JMP x--, bit
  JMP always, idle
