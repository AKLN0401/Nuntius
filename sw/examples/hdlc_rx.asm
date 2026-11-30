; HDLC receiver. Setup as in scn_hdlc_rx: lane 1 with LCT table lct_more.hdlc_nrzi() RX, P = 60,
; sample at P/2, hard sync on either edge, K = 5, LSR threshold 32 MSB first, CRC 0x1021 width 16;
; engine 1 DIV 2, SHIFTCFG 0x4008. Line on uio_in[0].
; Receiver on logical input 0. The lane decodes NRZI and drops inserted zeros; the flag is its event.
; Each decoded bit is read from the LSR one at a time and shifted into the ISR (autopush at 32). OSR
; counts the bits since the last flag: a flag after fewer than 8 bits is idle or an opening flag and
; restarts the frame (ISR, CRC); a later flag closes it, and the firmware pushes the partial ISR and
; the CRC register. The seven bits of the closing flag seen as data (0, five 1s, the event bit) are in
; both.
  SET y, 0
  SET x, 65535
  MOV crc, x
  LANE state, 1
  LANE clrcnt
  LANE clrevent
  LANE crcon
  MOV osr, y
  LANE rx
bit: WAIT 0, lane, lsr_empty
  MOV x, lsr
  IN x, 1
  SET x, 0
  MOV lsr, x
  OUT null, 1
  JMP event, flag
  JMP always, bit
flag: LANE clrevent
  JMP !osre, reinit
  LANE disable
  PUSH
  MOV isr, crc
  PUSH
end: JMP always, end
reinit: SET x, 65535
  MOV crc, x
  MOV isr, y
  MOV osr, y
  JMP always, bit
