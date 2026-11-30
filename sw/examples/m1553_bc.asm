; MIL-STD-1553B bus controller transmit (sw/protocols_1553.py, bc_asm). Engine 1, lane 1.
; Pads: TX+ pad 7 (uio[0]) and TX- pad 8 (uio[1]) owned by engine 1 logical pins 0 and 1, to an external transceiver.
; Lane 1: tx table (2 states), P = 30, LSR threshold 20, MSB first, no FIFO attach, sel2 = LSR empty, CRC width 32.
; Engine: DIV 1, SHIFTCFG 0x2030 (OSR threshold 16, OSR and ISR shift left). The host queues one FIFO word per
; 1553 word: bit 31 last word of the message, bit 30 command sync, bits 29:14 the 16 data bits,
; bit 13 of the last word: wait for a status word (no-response timeout 4.3.3.9; engine 1 insel 0 = RXP).
  SET pindirs, 3
  SET pins, 0
  LANE state, 0
  LANE clrevent
  LANE tx
; 1553 word encoder, engine 1. Lane 1: tx table (idle/run), P = 30 clocks (a half bit), LSR threshold 20, MSB
; first, no FIFO attach, sel2 = LSR empty. Pads: TX+ logical pin 0, TX- logical pin 1 (outmap: idle 00, negative 01,
; positive 10). DIV 1. SHIFTCFG: OSR threshold 16, OSR and ISR shift left. Lane CRC width 32 is used as a 32-bit
; register (it holds the data word while the OSR is consumed). T holds the last-word flag.
; Each FIFO word is one 1553 word: bit 31 last, bit 30 command/status sync, bits 29:14 data. The engine builds
; two 20-half-bit chunks per word (sync + 7 bits; 9 bits + parity), each loaded into the LSR as the previous one
; empties, so words are contiguous. Parity is the ones count of the data (loop over the OSR), odd parity bit =
; not the low bit of the count.
word:
  PULL
enc:
  OUT x, 1
  MOV t, x
  OUT y, 1
  MOV crc, osr
  JMP !y, dsync
  SET x, 0x38
  JMP always, syncgo
dsync:
  SET x, 0x07
syncgo:
  IN x, 6
  OUT x, 1
  IN x, 1
  MOV x, ~x
  IN x, 1
  OUT x, 1
  IN x, 1
  MOV x, ~x
  IN x, 1
  OUT x, 1
  IN x, 1
  MOV x, ~x
  IN x, 1
  OUT x, 1
  IN x, 1
  MOV x, ~x
  IN x, 1
  OUT x, 1
  IN x, 1
  MOV x, ~x
  IN x, 1
  OUT x, 1
  IN x, 1
  MOV x, ~x
  IN x, 1
  OUT x, 1
  IN x, 1
  MOV x, ~x
  IN x, 1
  IN null, 12
  WAIT 1, lane, lsr_empty
  MOV lsr, isr
  MOV osr, crc
  SET y, 0
count:
  OUT x, 1
  JMP !x, skip
  ADD y, 1
skip:
  JMP !osre, count
  MOV osr, crc
  OUT null, 7
  OUT x, 1
  IN x, 1
  MOV x, ~x
  IN x, 1
  OUT x, 1
  IN x, 1
  MOV x, ~x
  IN x, 1
  OUT x, 1
  IN x, 1
  MOV x, ~x
  IN x, 1
  OUT x, 1
  IN x, 1
  MOV x, ~x
  IN x, 1
  OUT x, 1
  IN x, 1
  MOV x, ~x
  IN x, 1
  OUT x, 1
  IN x, 1
  MOV x, ~x
  IN x, 1
  OUT x, 1
  IN x, 1
  MOV x, ~x
  IN x, 1
  OUT x, 1
  IN x, 1
  MOV x, ~x
  IN x, 1
  OUT x, 1
  IN x, 1
  MOV x, ~x
  IN x, 1
  MOV x, ~y
  IN x, 1
  IN y, 1
  IN null, 12
  WAIT 1, lane, lsr_empty
  MOV lsr, isr
  OUT y, 1
  MOV x, t
  JMP !x, word
  WAIT 1, lane, event
  LANE clrevent
  JMP !y, gap0
  SET t, 678
  WAIT 1, pin, 0, tmo
  JMP to, silent
  SET x, 0
  MOV isr, x
  SET x, 1
  IN x, 1
  PUSH noblock
  SET x, 119
stat:
  JMP x--, stat delay=9
gap0:
  SET x, 176
gap:
  JMP x--, gap
  JMP always, word
silent:
  SET x, 0
  MOV isr, x
  PUSH noblock
  JMP always, word
