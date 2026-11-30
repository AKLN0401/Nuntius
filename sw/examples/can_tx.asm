; CAN 2.0A transmitter, 1 Mbit/s. Setup as in scn_can_tx: lane 0 with LCT table lct_more.can_stuff_od() TX,
; P = 60, K = 5, LSR threshold 1, CRC unit 0x4599 width 15; engine DIV 2, SHIFTCFG 0x2060. Bus on uio[0].
; Frames from the TX FIFO: per frame a word N (bits from SOF to the end of the data field), then N
; bits MSB first in 32-bit words. The lane stuffs and feeds the CRC unit; the firmware appends the CRC
; and the CRC delimiter, releases the pad, samples the ACK slot into the RX FIFO (0 = acknowledged),
; and waits out the end of frame and the interframe space. The bit loop keeps one bit in the LSR
; (threshold 1).
frame: PULL
  OUT y, 32
  ADD y, -2
  LANE state, 2
  LANE clrcrc
  OUT x, 1
  MOV lsr, x
  LANE crcon
  LANE tx
d1: OUT x, 1
  WAIT 1, lane, lsr_empty
  MOV lsr, x
  JMP y--, d1
  WAIT 1, lane, lsr_empty
  LANE crcoff
  MOV x, crc
  IN x, 15
  SET x, 1
  IN x, 1
  IN null, 16
  MOV osr, isr
  IN null, 32
  OUT x, 1
  MOV lsr, x
  SET y, 14
c1: OUT x, 1
  WAIT 1, lane, lsr_empty
  MOV lsr, x
  JMP y--, c1
  WAIT 1, lane, lsr_empty
  LANE disable
  SET x, 0 delay=31
  SET x, 0 delay=10
  IN pins, 1
  PUSH
  SET x, 10
ifs: JMP x--, ifs delay=31
  JMP always, frame
