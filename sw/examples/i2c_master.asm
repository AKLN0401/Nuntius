; I2C master, 100 kHz class. Setup as in scn_i2c (standard): DIV 13, SHIFTCFG 0x2020
; (OSR and ISR shift left), lo = 26 and hi = 24 ticks: 650 clocks per SCL period, 92 kHz. SDA on uio[0],
; SCL on uio[1], both open drain with pull-ups.
; Commands arrive as TX FIFO words (i2c_cmd). SEND pushes the target's ACK bit (0 = ACK), RECV pushes
; the byte. lo and hi are SCL low and high times in ticks. Logical outputs stay 0; pindirs bit 0 pulls
; SDA low, bit 1 pulls SCL low; logical input 0 is SDA.
  SET pindirs, 0
cmd: PULL
  OUT y, 2
  OUT x, 1
  MOV t, x
  JMP !y, start
  ADD y, -1
  JMP !y, stop
  ADD y, -1
  JMP !y, send
  SET x, 7
rbit: SET pindirs, 2 delay=25
  SET pindirs, 0 delay=21
  IN pins, 1
  JMP x--, rbit
  PUSH
  MOV y, t
  JMP !y, nack
  SET pindirs, 3 delay=25
  SET pindirs, 1 delay=21
  JMP always, rend
nack: SET pindirs, 2 delay=25
  SET pindirs, 0 delay=21
rend: SET pindirs, 2
  JMP always, cmd
send: SET x, 7
sbit: OUT y, 1
  JMP !y, s0
  SET pindirs, 2 delay=25
  SET pindirs, 0 delay=20
  JMP x--, sbit
  JMP always, sack
s0: SET pindirs, 3 delay=25
  SET pindirs, 1 delay=20
  JMP x--, sbit
sack: SET pindirs, 2 delay=25
  SET pindirs, 0 delay=21
  IN pins, 1
  PUSH
  SET pindirs, 2
  JMP always, cmd
start: SET pindirs, 2 delay=25
  SET pindirs, 0 delay=25
  SET pindirs, 1 delay=23
  SET pindirs, 3
  JMP always, cmd
stop: SET pindirs, 3 delay=25
  SET pindirs, 1 delay=23
  SET pindirs, 0 delay=23
  JMP always, cmd
