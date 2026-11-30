; SPI master, mode 0, MSB first, one byte per chip select. Logical outputs: pin 0 MOSI, pin 1 SCK,
; pin 2 CS_n; logical input 0 is MISO. Half a bit is about 6 ticks.
; SHIFTCFG: OSR and ISR shift left, ISR threshold 8, autopush. The TX byte goes in bits 31:24.
  SET pins, 4
main: PULL
  SET x, 7
  SET pins, 0 delay=5
bit: OUT y, 1
  JMP !y, b0
b1: SET pins, 1 delay=5
  IN pins, 1
  SET pins, 3 delay=4
  JMP x--, bit
  JMP always, fin
b0: SET pins, 0 delay=5
  IN pins, 1
  SET pins, 2 delay=4
  JMP x--, bit
fin: SET pins, 0 delay=5
  SET pins, 4
  JMP always, main
