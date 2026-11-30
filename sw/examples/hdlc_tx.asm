; HDLC transmitter, NRZI at 1 Mbit/s. Setup as in scn_hdlc_tx: lane 0 with LCT table lct_more.hdlc_nrzi() TX,
; P = 60, K = 5, LSR threshold 1, CRC unit 0x1021 width 16; engine DIV 2, SHIFTCFG 0x40. Line on uio[0].
; One frame: flag, the bytes from the TX FIFO, the FCS from the lane CRC unit, flag. The first FIFO
; word is the bit count N of the data, then the bytes, low byte first. Zero insertion is the LCT
; table's; a flag is sent bit by bit with the stuffing counter cleared after each bit, so that its six
; 1s are not stuffed. The lane keeps one bit in the LSR (threshold 1).
  SET x, 126
  MOV osr, x
  LANE clrcnt
  OUT x, 1
  MOV lsr, x
  LANE tx
  SET y, 6
f1: OUT x, 1
  WAIT 1, lane, lsr_empty
  LANE clrcnt
  MOV lsr, x
  JMP y--, f1
  WAIT 1, lane, lsr_empty
  LANE clrcnt
  SET x, 65535
  MOV crc, x
  LANE crcon
  PULL
  OUT y, 32
  ADD y, -2
  OUT x, 1
  MOV lsr, x
d1: OUT x, 1
  WAIT 1, lane, lsr_empty
  MOV lsr, x
  JMP y--, d1
  WAIT 1, lane, lsr_empty
  LANE crcoff
  MOV osr, ::crc
  OUT null, 16
  MOV osr, ~osr
  OUT x, 1
  MOV lsr, x
  SET y, 14
c1: OUT x, 1
  WAIT 1, lane, lsr_empty
  MOV lsr, x
  JMP y--, c1
  WAIT 1, lane, lsr_empty
  SET x, 126
  MOV osr, x
  OUT x, 1
  MOV lsr, x
  SET y, 6
g1: OUT x, 1
  WAIT 1, lane, lsr_empty
  LANE clrcnt
  MOV lsr, x
  JMP y--, g1
  WAIT 1, lane, lsr_empty
  SET x, 0 delay=31
  LANE disable
end: JMP always, end
