; I2C target at address 0x42 with one register, standard or fast mode (NXP UM10204). Setup as in scn_i2c_target(stretch=0):
; engine 0, DIV 1, SHIFTCFG 0x2000 (ISR shifts left, OSR shifts right). SDA is logical pin 0 on uio[0] and SCL is logical pin 1 on
; uio[1] (pads 7 and 8 owned by engine 0; INSEL 0 = pad 5, INSEL 1 = pad 6). Both are open drain with pull-ups: the output level
; stays 0 and pindirs bit 0 pulls SDA low, bit 1 pulls SCL low. The program never pulls SCL low here (stretch = 0).
; A write is the address, register index 0 (any other index is not acknowledged), then data bytes, each stored in T. A read
; returns T for every byte until the master answers NACK. Any other address is not acknowledged. While SCL is high after the
; first bit of a byte, an SDA rise is a STOP and an SDA fall is a repeated START (UM10204 section 3.1.4).
; The first-bit and bit-loop code is written out for the address, the register index, and each data byte.
  ; Release SDA and SCL; T is the register.
  SET pindirs, 0
  SET pins, 0
  SET t, 0
  ; Idle: START is SDA falling while SCL is high; wait for SDA and SCL high, then SDA low.
idle: JMP pin, idle_sda pin=1
  JMP always, idle
idle_sda: JMP pin, idle_scl
  JMP always, idle
idle_scl: JMP pin, idle_start pin=1
  JMP always, idle
idle_start: JMP pin, idle_scl
  ; Address byte: ISR bits 7:1 are the address, bit 0 is the R/W bit.
start: WAIT 0, pin, 1
  WAIT 1, pin, 1
  IN pins, 1
  JMP pin, a_1
a_0: JMP pin, a_0_stop pin=1
  JMP always, a_rest
a_0_stop: JMP pin, idle
  JMP always, a_0
a_1: JMP pin, a_1_start pin=1
  JMP always, a_rest
a_1_start: JMP pin, a_1
  JMP always, start
a_rest: SET x, 6
a_bit: WAIT 1, pin, 1
  IN pins, 1
  WAIT 0, pin, 1
  JMP x--, a_bit
  ; y = R/W, x = address - 0x42.
  MOV osr, isr
  OUT y, 1
  OUT x, 7
  ADD x, -66
  JMP !x, ack_addr
  JMP always, idle
  ; Acknowledge the address: pull SDA low for the ninth clock.
ack_addr: SET pindirs, 1
  WAIT 1, pin, 1
  WAIT 0, pin, 1
  SET pindirs, 0
  ; Write goes to wr; a read falls through.
  JMP !y, wr
  ; Read: send T MSB first. The bit is inverted because pindirs bit 0 pulls SDA low (a 0 bit releases it).
rbyte: MOV osr, ::t
  MOV osr, ~osr
  OUT null, 24
  SET x, 7
rbit: OUT pindirs, 1
  WAIT 1, pin, 1
  WAIT 0, pin, 1
  JMP x--, rbit
  ; Release SDA for the master's acknowledge; SDA high (NACK) ends the read.
  SET pindirs, 0
  WAIT 1, pin, 1
  JMP pin, idle
  WAIT 0, pin, 1
  JMP always, rbyte
  ; Write: register index byte; only 0 is acknowledged.
wr: WAIT 1, pin, 1
  IN pins, 1
  JMP pin, g_1
g_0: JMP pin, g_0_stop pin=1
  JMP always, g_rest
g_0_stop: JMP pin, idle
  JMP always, g_0
g_1: JMP pin, g_1_start pin=1
  JMP always, g_rest
g_1_start: JMP pin, g_1
  JMP always, start
g_rest: SET x, 6
g_bit: WAIT 1, pin, 1
  IN pins, 1
  WAIT 0, pin, 1
  JMP x--, g_bit
  MOV osr, isr
  OUT x, 8
  JMP !x, ack_reg
  JMP always, idle
ack_reg: SET pindirs, 1
  WAIT 1, pin, 1
  WAIT 0, pin, 1
  SET pindirs, 0
  ; Data bytes: store each in T and acknowledge.
wd: WAIT 1, pin, 1
  IN pins, 1
  JMP pin, d_1
d_0: JMP pin, d_0_stop pin=1
  JMP always, d_rest
d_0_stop: JMP pin, idle
  JMP always, d_0
d_1: JMP pin, d_1_start pin=1
  JMP always, d_rest
d_1_start: JMP pin, d_1
  JMP always, start
d_rest: SET x, 6
d_bit: WAIT 1, pin, 1
  IN pins, 1
  WAIT 0, pin, 1
  JMP x--, d_bit
  MOV osr, isr
  OUT x, 8
  MOV t, x
  SET pindirs, 1
  WAIT 1, pin, 1
  WAIT 0, pin, 1
  SET pindirs, 0
  JMP always, wd
