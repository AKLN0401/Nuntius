; Low-speed USB DATA packet. Setup as in scn_usb_tx: lane 0 with LCT table lct.usb_nrzi() TX,
; P = 40 clocks per bit (1.5 Mbit/s), stuffing counter K = 6, LSR threshold 8, CRC unit 0x8005 width 16;
; engine DIV 2. D+ and D- on uio[0] and uio[1].
; DATA packet from the TX FIFO: the first word is the number of data words, then the words (four bytes
; each, low byte first). The lane sends sync and PID, then the data with the CRC unit on, then the
; CRC16 the chip computed, then the engine drives EOP (SE0 SE0 J) on the released pads. LSR threshold
; 8: one byte per load.
  PULL
  OUT y, 32
  ADD y, -1
  SET x, 128
  MOV osr, x
  MOV lsr, osr
  LANE tx
  WAIT 1, lane, lsr_empty
  SET x, 195
  MOV osr, x
  MOV lsr, osr
  WAIT 1, lane, lsr_empty
  SET x, 65535
  MOV crc, x
  LANE crcon
data: PULL
  MOV lsr, osr
  WAIT 1, lane, lsr_empty
  OUT null, 8
  MOV lsr, osr
  WAIT 1, lane, lsr_empty
  OUT null, 8
  MOV lsr, osr
  WAIT 1, lane, lsr_empty
  OUT null, 8
  MOV lsr, osr
  WAIT 1, lane, lsr_empty
  JMP y--, data
  LANE crcoff
  MOV osr, ::crc
  OUT null, 16
  OUT x, 16
  MOV osr, ~x
  MOV lsr, osr
  WAIT 1, lane, lsr_empty
  OUT null, 8
  MOV lsr, osr
  WAIT 1, lane, lsr_empty
  SET x, 0 delay=18
  LANE disable
  SET pindirs, 3
  SET pins, 0 delay=31
  SET pins, 0 delay=6
  SET pins, 2 delay=19
  SET pindirs, 0
end: JMP always, end
