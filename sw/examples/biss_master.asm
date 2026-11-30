; BiSS-C master, point to point, 13-bit position, 2.5 MHz MA (half period 12 ticks). Logical output 0 is MA.
; Lane 0 receives SLO (logical input 0, LCT table pb.biss_table, bit timer P=24, sample offset 12, hard sync on
; the first falling edge = the ack, CRC6 polynomial 0x03 width 6, LSR threshold 24 with FIFO attach, counter K=23,
; sel2 = counter hit, sync mode none). One token in the TX FIFO starts one frame; each frame pushes the frame
; bits (ack at bit 23) and a status word (1<<10 | CRC state << 4 | LCT state). The first 6 pulses are unrolled
; so that CRC feeding starts after the CDS bit.
  SET pins, 1
L1: PULL
  LANE crcoff
  LANE clrcrc
  LANE state, 0
  LANE clrcnt
  LANE rx delay=21
  SET pins, 0 delay=11
  SET pins, 1 delay=11
  SET pins, 0 delay=11
  SET pins, 1 delay=11
  SET pins, 0 delay=11
  SET pins, 1 delay=11
  SET pins, 0 delay=11
  SET pins, 1 delay=11
  SET pins, 0 delay=11
  SET pins, 1 delay=11
  SET pins, 0 delay=1
  LANE crcon
  SET pins, 0 delay=8
  SET pins, 1 delay=11
  SET x, 18
L22: SET pins, 0 delay=11
  SET pins, 1 delay=10
  JMP x--, L22
  SET y, 72
L26: JMP y--, L26
  LANE disable
  MOV y, lstate
  SET x, 2
  JMP x!=y, L39
L31: SET x, 1
  MOV isr, x
  MOV x, crc
  IN x, 6
  MOV y, lstate
  IN y, 4
  PUSH
  JMP always, L1
L39: SET x, 0
  MOV isr, x
  PUSH
  JMP always, L31
