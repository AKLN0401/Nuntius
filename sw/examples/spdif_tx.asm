; S/PDIF transmitter, biphase mark with parity, 46.875 kHz frames (IEC 60958-1 and IEC 60958-3 consumer format). Setup as in scn_spdif_tx:
; lane 0 with the 8-state transmit table of protocols_pulse.spdif_table() (biphase mark for data, preamble mode for the eight preamble cells),
; P = 10 clocks per cell (6 MHz cells), K = 27, SEL1 = counter hit, SEL2 = LSR empty, LSR threshold 1, CRC unit polynomial 1 width 1 (a
; running XOR, used as the parity bit); engine 0 DIV 1, SHIFTCFG 0. Logical pin 0 owns uo_out[0].
; The program sends two frames of four subframes in the order B, W, M, W (B marks the first left subframe of a block, M the other left
; subframes, W the right ones), then disables the lane. One FIFO word per subframe: audio in bits 23:0, valid in bit 24, user in bit 25,
; bit 31 flips the parity bit (error injection). The channel status bit is taken from the ISR, which starts as 0x0485 and shifts once per
; frame. Each preamble cell is loaded into the LSR as a toggle flag, one per cell; after the 28 data bits the table returns to preamble mode.
  SET x, 1157
  MOV isr, x
  LANE state, 4
  LANE clrcnt
  LANE crcoff
  LANE clrcrc
  ; Subframe 0, preamble B: the eight cells go into the LSR as toggle flags, one per cell.
  SET x, 1
  MOV lsr, x
  LANE tx
  WAIT 1, lane, lsr_empty
  SET x, 0
  MOV lsr, x
  ; Left subframe: take the next channel status bit from the ISR into t.
  MOV osr, isr
  OUT x, 1
  MOV isr, osr
  MOV t, x
  ; Sample word.
  PULL
  WAIT 1, lane, lsr_empty
  SET x, 0
  MOV lsr, x
  WAIT 1, lane, lsr_empty
  SET x, 1
  MOV lsr, x
  WAIT 1, lane, lsr_empty
  SET x, 1
  MOV lsr, x
  WAIT 1, lane, lsr_empty
  SET x, 1
  MOV lsr, x
  WAIT 1, lane, lsr_empty
  SET x, 0
  MOV lsr, x
  WAIT 1, lane, lsr_empty
  SET x, 0
  MOV lsr, x
  ; Data bits: the first waits for the table to leave preamble mode (event flag); 24 audio bits, valid, user.
  SET y, 24
  LANE clrcrc
  OUT x, 1
  WAIT 1, lane, lsr_empty
  WAIT 1, lane, event
  LANE clrevent
  LANE crcon
  MOV lsr, x
audio0: OUT x, 1
  WAIT 1, lane, lsr_empty
  MOV lsr, x
  JMP y--, audio0
  ; Channel status bit, then the parity bit from the CRC unit, inverted if bit 31 of the word is set.
  OUT x, 6
  MOV y, x
  MOV x, t
  WAIT 1, lane, lsr_empty
  MOV lsr, x
  WAIT 1, lane, lsr_empty
  JMP !y, parity_plain0
  MOV x, ~crc
  JMP always, parity0
parity_plain0: MOV x, crc
parity0: MOV lsr, x
  LANE crcoff
  ; Subframe 1, preamble W: the eight cells go into the LSR as toggle flags, one per cell.
  WAIT 1, lane, lsr_empty
  SET x, 1
  MOV lsr, x
  WAIT 1, lane, lsr_empty
  SET x, 0
  MOV lsr, x
  ; Sample word.
  PULL
  WAIT 1, lane, lsr_empty
  SET x, 0
  MOV lsr, x
  WAIT 1, lane, lsr_empty
  SET x, 1
  MOV lsr, x
  WAIT 1, lane, lsr_empty
  SET x, 0
  MOV lsr, x
  WAIT 1, lane, lsr_empty
  SET x, 1
  MOV lsr, x
  WAIT 1, lane, lsr_empty
  SET x, 1
  MOV lsr, x
  WAIT 1, lane, lsr_empty
  SET x, 0
  MOV lsr, x
  ; Data bits: the first waits for the table to leave preamble mode (event flag); 24 audio bits, valid, user.
  SET y, 24
  LANE clrcrc
  OUT x, 1
  WAIT 1, lane, lsr_empty
  WAIT 1, lane, event
  LANE clrevent
  LANE crcon
  MOV lsr, x
audio1: OUT x, 1
  WAIT 1, lane, lsr_empty
  MOV lsr, x
  JMP y--, audio1
  ; Channel status bit, then the parity bit from the CRC unit, inverted if bit 31 of the word is set.
  OUT x, 6
  MOV y, x
  MOV x, t
  WAIT 1, lane, lsr_empty
  MOV lsr, x
  WAIT 1, lane, lsr_empty
  JMP !y, parity_plain1
  MOV x, ~crc
  JMP always, parity1
parity_plain1: MOV x, crc
parity1: MOV lsr, x
  LANE crcoff
  ; Subframe 2, preamble M: the eight cells go into the LSR as toggle flags, one per cell.
  WAIT 1, lane, lsr_empty
  SET x, 1
  MOV lsr, x
  WAIT 1, lane, lsr_empty
  SET x, 0
  MOV lsr, x
  ; Left subframe: take the next channel status bit from the ISR into t.
  MOV osr, isr
  OUT x, 1
  MOV isr, osr
  MOV t, x
  ; Sample word.
  PULL
  WAIT 1, lane, lsr_empty
  SET x, 0
  MOV lsr, x
  WAIT 1, lane, lsr_empty
  SET x, 1
  MOV lsr, x
  WAIT 1, lane, lsr_empty
  SET x, 0
  MOV lsr, x
  WAIT 1, lane, lsr_empty
  SET x, 0
  MOV lsr, x
  WAIT 1, lane, lsr_empty
  SET x, 1
  MOV lsr, x
  WAIT 1, lane, lsr_empty
  SET x, 1
  MOV lsr, x
  ; Data bits: the first waits for the table to leave preamble mode (event flag); 24 audio bits, valid, user.
  SET y, 24
  LANE clrcrc
  OUT x, 1
  WAIT 1, lane, lsr_empty
  WAIT 1, lane, event
  LANE clrevent
  LANE crcon
  MOV lsr, x
audio2: OUT x, 1
  WAIT 1, lane, lsr_empty
  MOV lsr, x
  JMP y--, audio2
  ; Channel status bit, then the parity bit from the CRC unit, inverted if bit 31 of the word is set.
  OUT x, 6
  MOV y, x
  MOV x, t
  WAIT 1, lane, lsr_empty
  MOV lsr, x
  WAIT 1, lane, lsr_empty
  JMP !y, parity_plain2
  MOV x, ~crc
  JMP always, parity2
parity_plain2: MOV x, crc
parity2: MOV lsr, x
  LANE crcoff
  ; Subframe 3, preamble W: the eight cells go into the LSR as toggle flags, one per cell.
  WAIT 1, lane, lsr_empty
  SET x, 1
  MOV lsr, x
  WAIT 1, lane, lsr_empty
  SET x, 0
  MOV lsr, x
  ; Sample word.
  PULL
  WAIT 1, lane, lsr_empty
  SET x, 0
  MOV lsr, x
  WAIT 1, lane, lsr_empty
  SET x, 1
  MOV lsr, x
  WAIT 1, lane, lsr_empty
  SET x, 0
  MOV lsr, x
  WAIT 1, lane, lsr_empty
  SET x, 1
  MOV lsr, x
  WAIT 1, lane, lsr_empty
  SET x, 1
  MOV lsr, x
  WAIT 1, lane, lsr_empty
  SET x, 0
  MOV lsr, x
  ; Data bits: the first waits for the table to leave preamble mode (event flag); 24 audio bits, valid, user.
  SET y, 24
  LANE clrcrc
  OUT x, 1
  WAIT 1, lane, lsr_empty
  WAIT 1, lane, event
  LANE clrevent
  LANE crcon
  MOV lsr, x
audio3: OUT x, 1
  WAIT 1, lane, lsr_empty
  MOV lsr, x
  JMP y--, audio3
  ; Channel status bit, then the parity bit from the CRC unit, inverted if bit 31 of the word is set.
  OUT x, 6
  MOV y, x
  MOV x, t
  WAIT 1, lane, lsr_empty
  MOV lsr, x
  WAIT 1, lane, lsr_empty
  JMP !y, parity_plain3
  MOV x, ~crc
  JMP always, parity3
parity_plain3: MOV x, crc
parity3: MOV lsr, x
  LANE crcoff
  ; Wait for the last cell, then stop the lane.
  WAIT 1, lane, lsr_empty
  SET x, 0 delay=7
  LANE disable
end: JMP always, end
