; Incremental quadrature decoder (A, B, index Z), engine 0 with lane 0 (setup as in protocols_quad.setup_decoder): INSEL logical 0 = A (ui_in[3]),
; 1 = B (ui_in[4]), 2 = Z (ui_in[5]); lane 0 RX with the table of quad_table(), P = 1, S = 0, no resynchronization, SEL1 = pin B, SEL2 = LSR empty,
; LSR threshold 32, no FIFO attach; engine DIV 1, SHIFTCFG 0x2000 (ISR shifts left). The lane tracks the previous (A, B): a valid step shifts 1 (forward,
; A leads B) or 0 (backward) into the LSR, a step of two states counts in the lane counter, and a valid step that finds the LSR full sets the event flag.
; The engine reads the bit, adds it to Y (position), counts direction changes in OSR and index pulses in T, and on each rising edge of Z pushes the position
; to the RX FIFO (noblock) and resets it. The LSR is emptied only after Z has been read, so a step that comes sooner is flagged, never miscounted.
; Loops L<dir><z>: dir is the previous count's direction (U before the first), z the previous Z level. Exact for any sequence from 13 clocks per count.
; Host reads after halting: engine Y, OSR, T at 0x4024, 0x402C, 0x4028; lane counter and flags at 0x5024 and 0x5028.
  SET y, 0
  SET t, 0
  SET x, 0
  MOV osr, x
  MOV isr, x
  IN pins, 2
  MOV lstate, isr
  SET x, 0
  MOV isr, x
  LANE rx
  WAIT 0, lane, lsr_empty
  MOV x, lsr
  JMP !x, L25
  ADD y, 1
  JMP pin, L17 pin=2
  MOV lsr, isr
  JMP always, L37
L17: MOV lsr, isr
  MOV isr, y
  PUSH noblock
  SET y, 0
  MOV x, t
  ADD x, 1
  MOV t, x
  JMP always, L70
L25: ADD y, -1
  JMP pin, L29 pin=2
  MOV lsr, isr
  JMP always, L91
L29: MOV lsr, isr
  MOV isr, y
  PUSH noblock
  SET y, 0
  MOV x, t
  ADD x, 1
  MOV t, x
  JMP always, L124
L37: WAIT 0, lane, lsr_empty
  MOV x, lsr
  JMP !x, L52
  ADD y, 1
  JMP pin, L44 pin=2
  MOV lsr, isr
  JMP always, L37
L44: MOV lsr, isr
  MOV isr, y
  PUSH noblock
  SET y, 0
  MOV x, t
  ADD x, 1
  MOV t, x
  JMP always, L70
L52: ADD y, -1
  JMP pin, L59 pin=2
  MOV lsr, isr
  MOV x, osr
  ADD x, 1
  MOV osr, x
  JMP always, L91
L59: MOV lsr, isr
  MOV x, osr
  ADD x, 1
  MOV osr, x
  MOV isr, y
  PUSH noblock
  SET y, 0
  MOV x, t
  ADD x, 1
  MOV t, x
  JMP always, L124
L70: WAIT 0, lane, lsr_empty
  MOV x, lsr
  JMP !x, L79
  ADD y, 1
  JMP pin, L77 pin=2
  MOV lsr, isr
  JMP always, L37
L77: MOV lsr, isr
  JMP always, L70
L79: ADD y, -1
  JMP pin, L86 pin=2
  MOV lsr, isr
  MOV x, osr
  ADD x, 1
  MOV osr, x
  JMP always, L91
L86: MOV lsr, isr
  MOV x, osr
  ADD x, 1
  MOV osr, x
  JMP always, L124
L91: WAIT 0, lane, lsr_empty
  MOV x, lsr
  JMP !x, L112
  ADD y, 1
  JMP pin, L101 pin=2
  MOV lsr, isr
  MOV x, osr
  ADD x, 1
  MOV osr, x
  JMP always, L37
L101: MOV lsr, isr
  MOV x, osr
  ADD x, 1
  MOV osr, x
  MOV isr, y
  PUSH noblock
  SET y, 0
  MOV x, t
  ADD x, 1
  MOV t, x
  JMP always, L70
L112: ADD y, -1
  JMP pin, L116 pin=2
  MOV lsr, isr
  JMP always, L91
L116: MOV lsr, isr
  MOV isr, y
  PUSH noblock
  SET y, 0
  MOV x, t
  ADD x, 1
  MOV t, x
  JMP always, L124
L124: WAIT 0, lane, lsr_empty
  MOV x, lsr
  JMP !x, L139
  ADD y, 1
  JMP pin, L134 pin=2
  MOV lsr, isr
  MOV x, osr
  ADD x, 1
  MOV osr, x
  JMP always, L37
L134: MOV lsr, isr
  MOV x, osr
  ADD x, 1
  MOV osr, x
  JMP always, L70
L139: ADD y, -1
  JMP pin, L143 pin=2
  MOV lsr, isr
  JMP always, L91
L143: MOV lsr, isr
  JMP always, L124
