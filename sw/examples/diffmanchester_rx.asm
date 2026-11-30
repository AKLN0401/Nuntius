; Differential Manchester receiver, 300 kbit/s (IEEE 802.5 symbol coding), engine 1. Setup as in scn_diffmanchester: lane 1 with
; protocols_pulse.dm_rx_table(), P = 100 clocks per half bit, S = 50, hard resynchronization on either edge, K = 24, LSR threshold 32 MSB first;
; engine 1 DIV 1, SHIFTCFG 0; INSEL (engine 1, logical input 0) = pad 0 (ui_in[3]). The scenario loops the transmitter's open-drain pad uio[0]
; (diffmanchester_tx.asm on engine 0) back to ui_in[3] through a pull-up.
; The program arms on the first falling edge (the K of the starting delimiter) and lets the lane decode 24 bits: the four zeros of the starting
; delimiter, the 16 data bits, and the 1 1 0 0 of the ending delimiter. It pushes the LSR (the frame word is the data bits followed by 1 1 0 0), then
; the lane's event flag, which the delimiter violation symbols J and K raise because the table does not decode them as bits.
  ; Clear the bit counter and event, start in lane state 1 (line high, start of a bit).
main: LANE clrcnt
  LANE clrevent
  LANE state, 1
  SET x, 0
  MOV lsr, x
  ; Wait for the line to rise and then fall: the first falling edge starts the frame.
  WAIT 1, pin, 0
  WAIT 0, pin, 0
  ; Lane in receive mode; it counts decoded bits until K = 24.
  LANE rx
  WAIT 1, lane, cnt_hit
  ; Decoded bits to the host.
  MOV isr, lsr
  PUSH
  LANE disable
  ; Push the event flag.
  JMP event, ev1
  SET x, 0
  JMP always, pe
ev1: SET x, 1
pe: MOV isr, x
  PUSH
  JMP always, main
