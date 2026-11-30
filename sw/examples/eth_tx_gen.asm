; 10BASE-T frame source, engine 1. Lane 1: nrz table, P = 1, LSR threshold 32, CRC32 (poly 0x04C11DB7,
; width 32), no pad. Engine 0 transmits what this engine pushes into its TX FIFO. The host preloads four
; words (destination, source, EtherType, and 2 payload bytes) into this engine's TX FIFO. The engine
; sends the preamble and SFD, passes the host words, generates 11 words (44 bytes, each a byte repeated
; four times, counting up from 0x40), and sends the FCS from lane 1's CRC register.
  SET y, 0
  MOV x, ~y
  MOV crc, x
  LANE crcon
  LANE tx
  SET x, 0x5555
  SET y, 0xD555
  IN x, 16
  IN x, 16
  PUSH other
  IRQ set, 0
  IN x, 16
  IN y, 16
  PUSH other
  SET y, 3
hdr: WAIT 1, lane, lsr_empty
  PULL
  MOV lsr, osr
  MOV isr, osr
  PUSH other
  JMP y--, hdr
  SET x, 64
  SET y, 10
gen: WAIT 1, lane, lsr_empty
  IN x, 8
  IN x, 8
  IN x, 8
  IN x, 8
  MOV lsr, isr
  PUSH other
  ADD x, 1
  JMP y--, gen
  WAIT 1, lane, lsr_empty
  MOV x, ~crc
  MOV isr, ::x
  PUSH other
end: JMP always, end
