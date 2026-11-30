; I3C Basic SDR controller (MIPI I3C Basic v1.1.1). Setup as in scn_i3c: DIV 1, SHIFTCFG 0x2020
; (OSR and ISR shift left), 60 MHz clock. SDA on uio[0], SCL on uio[1] with pull-ups; SCL is driven
; push-pull, SDA is open drain in the address header and the ACK clock and push-pull in data bytes.
; Header clocks: 14 ticks low, 6 high (3.00 MHz, tLOW_OD 233 ns). Data clocks: 8 ticks low, 7 high (4.00 MHz).
; Commands arrive as TX FIFO words (i3c_cmd): kind in bits 31:29 (START, RESTART, STOP, SEND_OD,
; SEND_PP, RECV, STOP_HIGH, SCL_FALL), flag in bit 28 (SEND_PP: invert the T bit; RECV: end the read after this byte), byte in
; bits 27:20. SEND_OD pushes the ACK bit (0 = ACK); RECV pushes byte << 1 | T, or 0x200 once the read has
; ended. Register t is the read-ended flag. Logical output 0 is SDA, 1 is SCL; side-set s0 and s1 set them.
; A RECV with the flag set pulls SDA low in the T bit (the Repeated START) and returns with SCL high;
; STOP_HIGH then raises SDA, SCL_FALL lowers SCL for an address header.
  SET pins, 2
  SET pindirs, 2 delay=31
  SET t, 0 delay=31
cmd: PULL
  OUT y, 3
  OUT x, 1
  JMP !y, start
  ADD y, -1
  JMP !y, restart
  ADD y, -1
  JMP !y, stop
  ADD y, -1
  JMP !y, sendod
  ADD y, -1
  JMP !y, sendpp
  ADD y, -1
  JMP !y, recv
  ADD y, -1
  JMP !y, stoph
  SET t, 0
  SET pindirs, 3 side=0,0
  JMP always, cmd
stoph: SET pindirs, 3 side=1,1
  SET pindirs, 2 delay=31 side=1,1
  SET pindirs, 2 delay=31 side=1,1
  JMP always, cmd
recv: MOV y, x
  MOV x, t
  JMP !x, rgo
  SET x, 512
  MOV isr, x
  PUSH
  JMP always, cmd
rgo: SET x, 7
rbit: SET pindirs, 2 delay=7 side=0,0
  SET pindirs, 2 delay=4 side=0,1
  IN pins, 1
  JMP x--, rbit
  SET pindirs, 2 delay=7 side=0,0
  SET pindirs, 2 delay=1 side=0,1
  JMP !y, nterm
  SET pindirs, 3 delay=1 side=0,1
  IN null, 1
  SET t, 1
  JMP always, rpush
nterm: SET pindirs, 2 delay=1 side=0,1
  IN pins, 1
  JMP pin, rcont
  SET pindirs, 2 side=0,0
  SET t, 1
  JMP always, rpush
rcont: SET pindirs, 2 side=0,0
rpush: PUSH
  JMP always, cmd
sendod: SET x, 7
sobit: OUT y, 1
  JMP !y, so0
  SET pindirs, 2 delay=13 side=0,0
  JMP x--, sobit delay=3 side=0,1
  JMP always, soack delay=1
so0: SET pindirs, 3 delay=13 side=0,0
  JMP x--, sobit delay=3 side=0,1
  JMP always, soack delay=1
soack: SET pindirs, 2 delay=13 side=0,0
  SET pindirs, 2 delay=2 side=0,1
  IN pins, 1 delay=2
  SET pindirs, 2 side=0,0
  PUSH
  JMP always, cmd
sendpp: JMP !x, spe
  SET x, 7
  JMP always, po
spe: SET x, 7
pe: OUT y, 1
  JMP !y, pe0
  SET pindirs, 3 delay=7 side=1,0
  JMP x--, po delay=4 side=1,1
  JMP always, tod delay=1
pe0: SET pindirs, 3 delay=7 side=0,0
  JMP x--, pe delay=4 side=0,1
  JMP always, tev delay=1
po: OUT y, 1
  JMP !y, po0
  SET pindirs, 3 delay=7 side=1,0
  JMP x--, pe delay=4 side=1,1
  JMP always, tev delay=1
po0: SET pindirs, 3 delay=7 side=0,0
  JMP x--, po delay=4 side=0,1
  JMP always, tod delay=1
tev: SET pindirs, 3 delay=7 side=1,0
  SET pindirs, 3 delay=6 side=1,1
  SET pindirs, 3 side=1,0
  JMP always, cmd
tod: SET pindirs, 3 delay=7 side=0,0
  SET pindirs, 3 delay=6 side=0,1
  SET pindirs, 3 side=0,0
  JMP always, cmd
start: SET t, 0
  SET pindirs, 3 delay=3 side=0,1
  SET pindirs, 3 side=0,0
  JMP always, cmd
restart: SET t, 0
  SET pindirs, 3 delay=3 side=1,0
  SET pindirs, 3 delay=3 side=1,1
  SET pindirs, 3 delay=3 side=0,1
  SET pindirs, 3 side=0,0
  JMP always, cmd
stop: SET pindirs, 3 delay=3 side=0,0
  SET pindirs, 3 delay=4 side=0,1
  SET pindirs, 3 side=1,1
  SET pindirs, 2 delay=31 side=1,1
  SET pindirs, 2 delay=31 side=1,1
  JMP always, cmd
