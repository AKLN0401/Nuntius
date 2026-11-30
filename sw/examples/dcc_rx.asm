; NMRA DCC decoder (sw/protocols_dcc.py, dcc_rx_prog, address 3). Engine 1, DIV 1, lane 1 with CRC width 8
; polynomial 1, SHIFTCFG 0x202A (OSR threshold 10, shift left), logical input 0 = track comparator. Half periods are
; classified by WAIT timeouts: one 52..64 us, zero 90..10000 us. An accepted packet pushes its bytes and a status word
; (code in 31:28: 1 addressed, 2 broadcast, 12 bad error byte, 14 timing, 15 over 4 bytes; byte count in 3:0).
  LANE crcon
L1: SET x, 0
  MOV lstate, x
  MOV osr, osr
  WAIT 0, pin, 0
  WAIT 1, pin, 0
L6: SET t, 3100
  WAIT 0, pin, 0, tmo
  JMP to, L10
  JMP always, L137
L10: SET y, 11
L11: SET t, 58
  WAIT 0, pin, 0, tmo
  JMP to, L15
  JMP always, L27
L15: JMP y--, L11
  SET t, 1532
  WAIT 0, pin, 0, tmo
  JMP to, L20
  JMP always, L145
L20: SET y, 9
L21: SET t, 59458
  WAIT 0, pin, 0, tmo
  JMP to, L25
  JMP always, L29
L25: JMP y--, L21
  JMP always, L153
L27: SET x, 1
  JMP always, L30
L29: SET x, 0
L30: SET t, 3100
  WAIT 1, pin, 0, tmo
  JMP to, L34
  JMP always, L137
L34: SET y, 11
L35: SET t, 58
  WAIT 1, pin, 0, tmo
  JMP to, L39
  JMP always, L51
L39: JMP y--, L35
  SET t, 1532
  WAIT 1, pin, 0, tmo
  JMP to, L44
  JMP always, L145
L44: SET y, 9
L45: SET t, 59458
  WAIT 1, pin, 0, tmo
  JMP to, L49
  JMP always, L53
L49: JMP y--, L45
  JMP always, L153
L51: SET y, 1
  JMP always, L54
L53: SET y, 0
L54: JMP x!=y, L161
  MOV y, lstate
  JMP !y, L125
  JMP !osre, L108
  JMP !x, L111
  LANE clrcrc
  MOV t, y
  MOV lsr, isr
  LANE tx
  WAIT 1, lane, lsr_empty
  LANE disable
  MOV x, crc
  JMP !x, L74
  IN null, 32
  SET x, 12
  IN x, 4
  IN null, 24
  IN y, 4
  PUSH noblock
  JMP always, L104
L74: MOV osr, ::isr
  SET x, 3
  JMP x!=y, L79
  OUT null, 16
  JMP always, L82
L79: SET x, 4
  JMP x!=y, L104
  OUT null, 24
L82: MOV x, ::osr
  SET y, 3
  JMP x!=y, L94
  PUSH noblock
  MOV y, t
  IN null, 32
  SET x, 1
  IN x, 4
  IN null, 24
  IN y, 4
  PUSH noblock
  JMP always, L104
L94: JMP !x, L96
  JMP always, L104
L96: PUSH noblock
  MOV y, t
  IN null, 32
  SET x, 2
  IN x, 4
  IN null, 24
  IN y, 4
  PUSH noblock
L104: SET x, 0
  MOV lstate, x
  MOV osr, osr
  JMP always, L6
L108: IN x, 1
  OUT null, 1
  JMP always, L6
L111: SET x, 4
  JMP x!=y, L120
  IN null, 32
  SET x, 15
  IN x, 4
  IN null, 24
  IN y, 4
  PUSH noblock
  JMP always, L1
L120: ADD y, 1
  MOV lstate, y
  MOV osr, osr
  OUT null, 2
  JMP always, L6
L125: JMP !x, L128
  OUT null, 1
  JMP always, L6
L128: JMP !osre, L135
  SET x, 1
  MOV lstate, x
  MOV osr, osr
  OUT null, 2
  IN null, 32
  JMP always, L6
L135: MOV osr, osr
  JMP always, L6
L137: MOV y, lstate
  IN null, 32
  SET x, 14
  IN x, 4
  IN null, 24
  IN y, 4
  PUSH noblock
  JMP always, L1
L145: MOV y, lstate
  IN null, 32
  SET x, 14
  IN x, 4
  IN null, 24
  IN y, 4
  PUSH noblock
  JMP always, L1
L153: MOV y, lstate
  IN null, 32
  SET x, 14
  IN x, 4
  IN null, 24
  IN y, 4
  PUSH noblock
  JMP always, L1
L161: MOV y, lstate
  IN null, 32
  SET x, 14
  IN x, 4
  IN null, 24
  IN y, 4
  PUSH noblock
  JMP always, L1
