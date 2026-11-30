; SMBus block read, engine 0: I2C bus driver, commanded from its TX FIFO, 92 kHz (SMBus 2.0 section 5.5.5, I2C UM10204). Setup as in
; scn_smbus_block_read: DIV 13, SHIFTCFG 0x2020 (OSR and ISR shift left), lo = 26 and hi = 24 ticks (650 clocks per SCL period).
; SDA on uio[0] and SCL on uio[1] (pads 7 and 8 owned by engine 0, INSEL 0 = pad 5), both open drain with pull-ups: pindirs bit 0
; pulls SDA low, bit 1 pulls SCL low. Same bit timing as i2c_master.asm; here the commands come from engine 1.
; Command word: kind in bits 31:30 (0 START, 1 STOP, 2 SEND, 3 RECV), ACK flag in bit 29 (RECV: 1 answers ACK), byte in bits 28:21.
; SEND pushes the target's ACK bit (0 = ACK) and RECV pushes the byte to engine 1's TX FIFO (PUSH other).
  ; Release both lines.
  SET pindirs, 0
  ; Next command word.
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
  ; Receive: clock eight bits, sampling SDA at the end of the high time.
rbit: SET pindirs, 2 delay=25
  SET pindirs, 0 delay=21
  IN pins, 1
  JMP x--, rbit
  IN null, 24
  PUSH other
  ; Answer with ACK (SDA low) or NACK for the ninth clock.
  MOV y, t
  JMP !y, nack
  SET pindirs, 3 delay=25
  SET pindirs, 1 delay=21
  JMP always, rend
nack: SET pindirs, 2 delay=25
  SET pindirs, 0 delay=21
rend: SET pindirs, 2
  JMP always, cmd
  ; Send: eight bits MSB first, then read the target's ACK.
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
  PUSH other
  SET pindirs, 2
  JMP always, cmd
  ; START: SDA falls while SCL is high.
start: SET pindirs, 2 delay=25
  SET pindirs, 0 delay=25
  SET pindirs, 1 delay=23
  SET pindirs, 3
  JMP always, cmd
  ; STOP: SDA rises while SCL is high.
stop: SET pindirs, 3 delay=25
  SET pindirs, 1 delay=23
  SET pindirs, 0 delay=23
  JMP always, cmd
