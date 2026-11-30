; NEC infrared transmitter, pulse-distance code (NEC protocol as described by SB-Projects). Setup as in scn_nec_tx: lane 0 with the table of
; protocols_pulse.nec_tx_table() (one unit per cell), P = 375 clocks, LSR threshold 1; engine 0 DIV 125 (three ticks per unit), SHIFTCFG 0;
; logical pin 0 owns uo_out[0], carrying the envelope only (no 38 kHz carrier). Time is scaled by 1/90: the 562.5 us unit is 375 clocks (6.25 us).
; FIFO word: address in bits 7:0 and command in bits 15:8, or bit 16 for a repeat code. The firmware appends the inverted address and
; command and sends the 32 bits LSB first (the lane applies the pulse-distance code: a 0 is a mark of 1 unit and a space of 1, a 1 is a mark
; of 1 and a space of 3), after a 16-unit leader mark and an 8-unit space. A repeat code is a 16-unit mark, a 4-unit space and a 1-unit mark.
; Frames and repeat codes start 192 units apart. The 33rd bit the lane sends is a 0, which gives the final mark.
  ; Line idle low.
  SET pins, 0
  ; Pack address, ~address, command, ~command into the ISR; bit 16 selects a repeat code.
cmd: PULL
  OUT x, 8
  IN x, 8
  MOV x, ~x
  IN x, 8
  OUT x, 8
  IN x, 8
  MOV x, ~x
  IN x, 8
  OUT x, 1
  JMP !x, frame
  ; Repeat code: 16 units of mark, 4 units of space, 1 unit of mark, then idle until 192 units after the start.
repeat: SET pins, 1 delay=31
  SET t, 0 delay=15
  SET pins, 0 delay=11
  SET pins, 1 delay=2
  SET pins, 0
  SET t, 0 delay=31
  SET t, 0 delay=31
  SET t, 0 delay=31
  SET t, 0 delay=31
  SET t, 0 delay=31
  SET t, 0 delay=31
  SET t, 0 delay=31
  SET t, 0 delay=31
  SET t, 0 delay=31
  SET t, 0 delay=31
  SET t, 0 delay=31
  SET t, 0 delay=31
  SET t, 0 delay=31
  SET t, 0 delay=31
  SET t, 0 delay=31
  SET t, 0 delay=19
  JMP always, cmd
  ; Frame: 16 units of mark, then an 8-unit space; the lane takes over for the 32 data bits.
frame: SET pins, 1 delay=31
  SET t, 0 delay=15
  SET pins, 0 delay=20
  ; Lane in transmit mode; the LSR gets the first bit, and then one bit per loop as the lane consumes it.
send_bits: LANE tx
  MOV osr, isr
  SET y, 31
  OUT x, 1
  MOV lsr, x
bit: OUT x, 1
  WAIT 1, lane, lsr_empty
  MOV lsr, x
  JMP y--, bit
  ; Wait for the final mark to end, release the lane, and idle to the 192-unit start-to-start spacing.
  WAIT 1, lane, lsr_empty
  LANE disable
  SET t, 0 delay=31
  SET t, 0 delay=31
  SET t, 0 delay=31
  SET t, 0 delay=31
  SET t, 0 delay=31
  SET t, 0 delay=31
  SET t, 0 delay=5
  JMP always, cmd
