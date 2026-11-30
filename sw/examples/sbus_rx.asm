; Futaba S.BUS receiver (sw/protocols_sbus.py, sbus_rx_prog; description from memory, no public Futaba specification).
; Setup as in scn_sbus_rx: engine 0 DIV 24 (25 ticks per bit, 100 000 baud at 60 MHz), SHIFTCFG 0; logical input 0 = ui_in[3] (inverted line, start bit high);
; lane 0 as in sbus_tx.asm but LSR threshold 9. Each character is sampled mid-bit (8 data bits, parity bit, first stop bit); the 9 samples go through the
; width-1 CRC unit, which reads 1 for even parity on the inverted samples. Per character the program pushes flags << 24 | byte << 16 (flags: bit 0 parity
; error, bit 1 first stop bit not low). About 500 us of idle after a character ends the frame and pushes 0x80000000. The second stop bit is not checked.
  LANE crcon
  LANE tx
L2: WAIT 1, pin, 0
  JMP always, L8 delay=1
L4: SET y, 1
  IN y, 1
  PUSH
  JMP always, L2
L8: LANE clrcrc
  SET t, 0
  SET x, 8 delay=31
L11: IN pins, 1 delay=23
  JMP x--, L11
  JMP pin, L15
  JMP always, L18
L15: MOV x, t
  ADD x, 2
  MOV t, x
L18: MOV lsr, ::isr
  MOV osr, isr
  OUT null, 23
  OUT y, 8
  MOV y, ~y
  MOV x, crc
  JMP !x, L26
  JMP always, L29
L26: MOV x, t
  ADD x, 1
  MOV t, x
L29: IN null, 32
  IN y, 8
  MOV x, t
  IN x, 8
  PUSH
  SET t, 1268
  WAIT 1, pin, 0, tmo
  JMP to, L4
  JMP always, L8
