; Quad SPI flash read, Fast Read Quad Output (6Bh), mode 0, engine 0 (Winbond W25Q datasheet). Setup as in scn_qspi_read: DIV 1,
; SHIFTCFG 0x6820 (OSR and ISR shift left, autopush at 8), half period 4 ticks (SCK 7.5 MHz). Logical outputs: pins 0-3 IO0-IO3
; (uio[0..3], pads 7-10), pin 4 SCK (pad 0), pin 5 CS_n (pad 1). Logical inputs 0-3 are IO0-IO3 (INSEL pads 5-8).
; Per read the host writes two TX words: data clocks minus 1 (two per byte), then the instruction in bits 31:24 and the 24-bit address.
; Instruction and address go out on IO0, eight dummy clocks follow with the IO lines released, then each clock samples four bits
; late in the high time, high nibble first; autopush delivers bytes to the RX FIFO.
  SET pindirs, 61
  SET pins, 44
L2: PULL
  OUT x, 32
  PULL
  SET pindirs, 61
  SET pins, 12 delay=3
L7: OUT y, 1
  JMP !y, L14
  SET pins, 13 delay=3
  SET pins, 29 delay=3
  SET pins, 13
  JMP !osre, L7
  JMP always, L18
L14: SET pins, 12 delay=3
  SET pins, 28 delay=3
  SET pins, 12
  JMP !osre, L7
L18: SET pindirs, 48
  SET y, 7
L20: SET pins, 28 delay=3
  SET pins, 12 delay=2
  JMP y--, L20
L23: SET pins, 28 delay=2
  IN pins, 4
  SET pins, 12 delay=2
  JMP x--, L23
  SET pins, 44 delay=3
  JMP always, L2
