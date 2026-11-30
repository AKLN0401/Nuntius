; NEC infrared receiver (NEC protocol as described by SB-Projects). Setup as in scn_nec_rx: lane 0 with the table of
; protocols_pulse.nec_rx_table(), P = 375 clocks, sample point S = 187, hard resynchronization on either edge, K = 6, SEL1 = counter hit, LSR
; threshold 32; engine 0 DIV 1, SHIFTCFG 0; INSEL 0 = ui_in[3], an active-high envelope. Time is scaled by 1/90 (unit 375 clocks).
; The lane decodes the leader (at least 6 marks, then 6 or more spaces for a frame, fewer for a repeat code) and the data bits, and raises the
; event flag at the end of a frame, on a repeat code, or on a violation. The firmware checks both inverted bytes and pushes
; command << 8 | address, 0x80000000 for a repeat code (no bits decoded), or 0xFFFFFFFF for a bad frame.
  ; Table starts in idle; the LSR is cleared so a repeat code (no bits) is recognizable.
  LANE state, 0
  LANE clrcnt
  LANE clrevent
  SET x, 0
  MOV lsr, x
  LANE rx
  ; Wait for the end of a leader and its frame or violation.
idle: WAIT 1, lane, event
  LANE clrevent
  ; A timed wait on the LSR: if no bit arrived it was a repeat code.
  SET t, 0
  WAIT 1, lane, lsr_empty, tmo
  JMP to, frame
  ; Repeat code: push 0x80000000.
  IN null, 32
  SET x, 1
  IN x, 1
  PUSH
  JMP always, done
  ; Frame: address, ~address, command, ~command; the inverted bytes must match.
frame: MOV osr, lsr
  OUT x, 8
  IN x, 8
  MOV x, ~x
  OUT y, 8
  ADD y, -256
  JMP x!=y, bad
  OUT x, 8
  IN x, 8
  MOV x, ~x
  OUT y, 8
  ADD y, -256
  JMP x!=y, bad
  IN null, 16
  PUSH
  JMP always, done
  ; Violation or bad inverted byte: push 0xFFFFFFFF.
bad: SET x, 0
  MOV isr, ~x
  PUSH
  ; Clear the LSR for the next frame.
done: SET x, 0
  MOV lsr, x
  JMP always, idle
