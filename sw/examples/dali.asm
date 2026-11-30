; DALI forward frames and backward-frame reception, bus master (IEC 62386-101: forward frame start bit, 16 bits, two stop bits; backward frame
; start bit and 8 bits; Manchester, 1200 bit/s, open drain). Setup as in scn_dali (te = 25 000): lane 0 with the DALI table
; (protocols_pulse.dali_table(), transmit states 0 and 1, receive states 2 to 4), P = 25 000 clocks (Te = 416.7 us, half a bit), S = 12 500,
; hard resynchronization on either edge, K = 9, LSR threshold 17 MSB first; the lane's outmap is LANE_OUTMAP = 0x21 (symbol 0 releases the bus,
; symbol 1 pulls it low). Engine 0 DIV 1, SHIFTCFG 0. The bus is logical pin 0 on uio[0] (pad 7 owned by engine 0) with INSEL 0 = pad 5.
; For each FIFO word (address << 8 | data) it sends the 17 bits (start bit and 16), waits up to 23 Te for a start edge, and if one comes decodes 9
; bits and pushes start + data (a value of at least 0x100); with no reply it pushes 0. After a reply it waits 27 Te, so the next forward frame
; follows at least 22 Te after the backward frame.
  ; Bus released.
  SET pins, 0
  SET pindirs, 0
  ; Frame word: x = 16 bits; the start bit (1) is added on top.
main: PULL
  OUT x, 16
  IN x, 16
  SET x, 1
  IN x, 1
  SET x, 0
  ; Transmit in lane state 0 (Manchester); the LSR carries the 17 bits.
  LANE state, 0
  MOV lsr, isr
  LANE tx
  WAIT 1, lane, lsr_empty
  ; After the last bit the lane releases the bus on its next half-bit step; wait one Te plus 8 ticks for it, then disable the lane.
  SET y, 780
stop_wait: JMP y--, stop_wait delay=31
  SET y, 0 delay=14
  LANE disable
  SET y, 0 delay=11
  ; Wait up to 23 Te (as 9 x 65 535 ticks) for the falling edge of a reply.
  SET x, 8
w: SET t, 65535
  WAIT 0, pin, 0, tmo
  JMP to, again
  JMP always, got
  ; No edge in this window: count windows, then push 0.
again: JMP x--, w
  SET x, 0
  MOV isr, x
  PUSH
  JMP always, main
  ; Backward frame: lane in receive state 2, sample at mid-half-bit; the counter reaches 9 bits.
got: LANE state, 2
  LANE clrcnt
  SET x, 0
  MOV lsr, x
  LANE rx
  WAIT 1, lane, cnt_hit
  ; Start bit and data to the host, then wait 27 Te.
  MOV isr, lsr
  PUSH
  LANE disable
  SET y, 21092
settle: JMP y--, settle delay=31
  SET y, 0 delay=22
  JMP always, main
