; Differential Manchester transmitter, 300 kbit/s (IEEE 802.5 symbol coding: bit 0 has a transition at the start of the cell, bit 1 has none, both
; have one in the middle; J and K are the delimiter violations with no mid-cell transition). Setup as in scn_diffmanchester: lane 0 with
; protocols_pulse.dm_tx_table() (states 0 to 3 for data, 4 to 7 hold states for J and K), P = 100 clocks per half bit (so a bit is 200 clocks), LSR
; threshold 1; the lane's outmap is LANE_OUTMAP = 0x21 (symbol 0 releases the line, symbol 1 pulls it low); engine 0 DIV 1, SHIFTCFG 0x20
; (OSR shifts left). The line is logical pin 0 on uio[0] (pad 7), open drain with a pull-up.
; FIFO word: the 16 data bits in 31:16, sent MSB first. A frame is the starting delimiter J K 0 J K 0 0 0, the 16 bits, and the ending delimiter
; J K 1 J K 1 0 0 (IEEE 802.5 frame format, with the intermediate-frame and error bits 0). J and K are sent by selecting a hold state
; that depends on the current line level (read with MOV x, lstate); the second half of a hold state raises the event flag.
  SET pins, 0
  SET pindirs, 0
  ; Frame word; start in lane state 2 (line high, first half of a bit), then enable the lane.
main: PULL
  LANE state, 2
  LANE clrevent
  LANE tx
  ; Starting delimiter J K 0 J K 0 0 0: J and K by hold states chosen from the line level, 0 by a data bit through the LSR.
  MOV x, lstate
  JMP !x, sd_j1_flip
  LANE state, 5
  JMP always, sd_j1_wait
sd_j1_flip: LANE state, 4
sd_j1_wait: WAIT 1, lane, event
  LANE clrevent
  MOV x, lstate
  JMP !x, sd_k1_flip
  LANE state, 4
  JMP always, sd_k1_wait
sd_k1_flip: LANE state, 5
sd_k1_wait: WAIT 1, lane, event
  LANE clrevent
  SET x, 0
  MOV lsr, x
  WAIT 1, lane, lsr_empty
  MOV x, lstate
  JMP !x, sd_j2_flip
  LANE state, 5
  JMP always, sd_j2_wait
sd_j2_flip: LANE state, 4
sd_j2_wait: WAIT 1, lane, event
  LANE clrevent
  MOV x, lstate
  JMP !x, sd_k2_flip
  LANE state, 4
  JMP always, sd_k2_wait
sd_k2_flip: LANE state, 5
sd_k2_wait: WAIT 1, lane, event
  LANE clrevent
  SET x, 0
  MOV lsr, x
  WAIT 1, lane, lsr_empty
  SET x, 0
  MOV lsr, x
  WAIT 1, lane, lsr_empty
  SET x, 0
  MOV lsr, x
  WAIT 1, lane, lsr_empty
  ; Sixteen data bits, MSB first, one LSR load per bit.
  SET y, 15
data: OUT x, 1
  MOV lsr, x
  WAIT 1, lane, lsr_empty
  JMP y--, data
  ; Ending delimiter J K 1 J K 1 0 0.
  MOV x, lstate
  JMP !x, ed_j1_flip
  LANE state, 5
  JMP always, ed_j1_wait
ed_j1_flip: LANE state, 4
ed_j1_wait: WAIT 1, lane, event
  LANE clrevent
  MOV x, lstate
  JMP !x, ed_k1_flip
  LANE state, 4
  JMP always, ed_k1_wait
ed_k1_flip: LANE state, 5
ed_k1_wait: WAIT 1, lane, event
  LANE clrevent
  SET x, 1
  MOV lsr, x
  WAIT 1, lane, lsr_empty
  MOV x, lstate
  JMP !x, ed_j2_flip
  LANE state, 5
  JMP always, ed_j2_wait
ed_j2_flip: LANE state, 4
ed_j2_wait: WAIT 1, lane, event
  LANE clrevent
  MOV x, lstate
  JMP !x, ed_k2_flip
  LANE state, 4
  JMP always, ed_k2_wait
ed_k2_flip: LANE state, 5
ed_k2_wait: WAIT 1, lane, event
  LANE clrevent
  SET x, 1
  MOV lsr, x
  WAIT 1, lane, lsr_empty
  SET x, 0
  MOV lsr, x
  WAIT 1, lane, lsr_empty
  SET x, 0
  MOV lsr, x
  WAIT 1, lane, lsr_empty
  ; Final hold state to leave the line at a defined level, then disable the lane.
  LANE state, 5
  WAIT 1, lane, event
  LANE clrevent
  LANE disable
  JMP always, main
