; PS/2 device. Setup as in scn_ps2: DIV 60 (one tick is 1 us), SHIFTCFG 0xA08 (OSR threshold 8,
; right shifts, ISR threshold 10). DATA on uio[0], CLK on uio[1], open drain.
; Open-drain lines: pindirs bit 0 pulls DATA low, bit 1 pulls CLK low (outputs stay 0). Logical input
; 0 is DATA, 1 is CLK. A byte from the TX FIFO is sent as a device frame; a host request to send is
; received and its frame (data D0 at bit 22 ... stop at bit 31) pushed to the RX FIFO.
  SET pins, 0
  SET pindirs, 0
idle: JMP pin, chk pin=1
  JMP always, rts
chk: MOV osr, status
  OUT x, 4
  JMP !x, idle
  JMP pin, tx
  JMP always, idle
tx: PULL
  SET x, 0
  MOV x, ~x
  SET pindirs, 1 delay=19
  SET pindirs, 3 delay=31
  SET t, 0 delay=7
  SET pindirs, 1 delay=17
dloop: OUT y, 1
  JMP !y, d0
  SET pindirs, 0 delay=19
  SET pindirs, 2 delay=31
  SET t, 0 delay=7
  SET pindirs, 0 delay=15
  MOV x, ~x
  JMP !osre, dloop
  JMP always, pdisp
d0: SET pindirs, 1 delay=19
  SET pindirs, 3 delay=31
  SET t, 0 delay=7
  SET pindirs, 1 delay=16
  JMP !osre, dloop
  SET t, 0
pdisp: JMP !x, par0
  SET pindirs, 0 delay=19
  SET pindirs, 2 delay=31
  SET t, 0 delay=7
  SET pindirs, 0 delay=19
stop: SET pindirs, 0 delay=19
  SET pindirs, 2 delay=31
  SET t, 0 delay=7
  SET pindirs, 0
  SET t, 0 delay=31
  SET t, 0 delay=31
  SET t, 0 delay=31
  SET t, 0 delay=31
  JMP always, idle
par0: SET pindirs, 1 delay=19
  SET pindirs, 3 delay=31
  SET t, 0 delay=7
  SET pindirs, 1 delay=18
  JMP always, stop
rts: WAIT 1, pin, 1
  JMP pin, idle
  SET t, 0 delay=19
  SET x, 8
rclk: SET pindirs, 2 delay=31
  SET t, 0 delay=7
  SET pindirs, 0
  IN pins, 1 delay=31
  SET t, 0 delay=5
  JMP x--, rclk
  SET pindirs, 2 delay=31
  SET t, 0 delay=7
  SET pindirs, 0
  IN pins, 1 delay=18
  SET pindirs, 1 delay=19
  SET pindirs, 3 delay=31
  SET t, 0 delay=7
  SET pindirs, 0
  PUSH
  JMP always, idle
