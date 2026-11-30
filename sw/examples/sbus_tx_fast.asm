; Futaba S.BUS transmitter, 7 ms frame period (high-speed mode). Same as sbus_tx.asm except for the idle time after the frame.
  SET pins, 0
  LANE crcon
  LANE tx
L3: PULL
  LANE clrcrc
  MOV lsr, osr
  SET pins, 1 delay=22
  MOV x, crc
L8: OUT y, 1
  MOV pins, ~y delay=22
  JMP !osre, L8
  JMP !x, L14
  SET pins, 0 delay=23
  JMP always, L15
L14: SET pins, 1 delay=24
L15: SET pins, 0 delay=24
  SET pins, 0 delay=19
  OUT y, 1
  JMP !y, L3
  SET x, 9997
L20: JMP x--, L20
  JMP always, L3
