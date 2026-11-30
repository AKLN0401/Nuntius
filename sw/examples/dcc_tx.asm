; NMRA DCC command station (sw/protocols_dcc.py, dcc_tx_prog). Engine 0, DIV 60 (one tick is 1 us), lane 0 with
; CRC width 8 polynomial 1 (running XOR), SHIFTCFG 0x2028 (OSR threshold 8, shift left). Logical pins 0 and 1 drive the
; two rails (pads 0 and 1): side=1,0 is rail A high. One bit is 58+58 us (one) or 100+100 us (zero). Per packet the host
; queues a control word (bit 4 idle, bit 3 corrupt the error byte, bits 2:0 data byte count 1 to 4) and the data bytes
; left-justified; with an empty FIFO the engine sends idle packets.
  SET pindirs, 3
  LANE crcon
  LANE tx
  JMP always, L11 side=1,0
L4: OUT x, 1 side=1,0
  JMP !x, L48
  MOV y, y delay=31
  MOV y, y delay=23
  MOV y, y delay=31 side=0,1
  JMP !osre, L4 delay=25
  JMP y--, L59 side=1,0
L11: SET y, 14 delay=30
L12: MOV y, y delay=25
  MOV y, y delay=31 side=0,1
  JMP y--, L47 delay=25
  SET x, 18 side=1,0
  PULL noblock
  OUT null, 27
  OUT x, 1
  MOV t, x
  OUT x, 1
  MOV isr, x
  OUT y, 3
  MOV x, t
  JMP !x, L28
  SET x, 255
  MOV osr, ::x
  JMP always, L29
L28: PULL delay=2
L29: LANE clrcrc
  MOV lsr, osr
  WAIT 1, lane, lsr_empty
  MOV x, isr
  JMP !x, L36
  MOV x, ~crc
  JMP always, L37
L36: MOV x, crc delay=1
L37: MOV isr, x
  IN null, 24
  MOV y, y delay=31
  MOV y, y delay=31
  MOV y, y delay=13
  MOV y, y delay=31 side=0,1
  MOV y, y delay=31
  MOV y, y delay=31
  MOV y, y delay=2
  JMP always, L4
L47: JMP always, L12 delay=31 side=1,0
L48: MOV y, y delay=31
  MOV y, y delay=31
  MOV y, y delay=31
  MOV y, y delay=1
  MOV y, y delay=31 side=0,1
  MOV y, y delay=31
  MOV y, y delay=31
  JMP !osre, L4 delay=3
  JMP y--, L59 side=1,0
  SET y, 14 delay=29
  JMP always, L12
L59: JMP !y, L70
  MOV osr, osr
  MOV y, y delay=31
  MOV y, y delay=31
  MOV y, y delay=31
  MOV y, y
  MOV y, y delay=31 side=0,1
  MOV y, y delay=31
  MOV y, y delay=31
  MOV y, y delay=2
  JMP always, L4
L70: MOV osr, isr
  MOV y, y delay=31
  MOV y, y delay=31
  MOV y, y delay=31
  MOV y, y
  MOV y, y delay=31 side=0,1
  MOV y, y delay=31
  MOV y, y delay=31
  MOV y, y delay=2
  JMP always, L4
