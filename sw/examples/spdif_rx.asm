; S/PDIF receiver, biphase mark (IEC 60958-1, IEC 60958-3). Setup as in scn_spdif_rx: engine 0 DIV 1, SHIFTCFG 0 (OSR and ISR shift
; right); INSEL 0 = ui_in[3]; lane 0 enabled for its CRC unit only (NRZ transmit table, polynomial 1 width 1: a running XOR of the received bits,
; the parity check). Cells are 10 clocks (6 MHz). No lane decodes the line: a biphase mark stream can only be aligned to the bit boundaries
; by its preambles, so the firmware measures the interval between edges as 1, 2 or 3 cells with timed WAITs (9 ticks, then 7 more; the
; thresholds sit between 10, 20 and 30 clocks) and follows the half-bit phase in its program counter. The two line levels have separate
; copies of every state (lo, hi).
; Preambles are runs of 3 cells followed by B: 1 1 3, M: 3 1 1, W: 2 1 2 (cells). After the leading run the firmware checks the rest of the
; run lengths, then reads the 28 slots 4 to 31: a 2-cell interval is a 0, two 1-cell intervals are a 1. One word per subframe is pushed: the 28
; bits in bits 27:0 (audio LSB first, then V, U, C, P), the preamble type in bits 29:28 (B 0, M 1, W 2), and in bit 30 the XOR of the 28 bits
; (0 for even parity). The host drains the RX FIFO after the stream.
  ; Lane 0 runs only for its CRC unit (parity).
  LANE crcon
  LANE tx
  ; Wait for an edge so the first measured interval starts at a known level, then count intervals.
  JMP pin, high
  WAIT 1, pin, 0
  JMP always, hunt_hi
high: WAIT 0, pin, 0
hunt_lo_edge: WAIT 0, pin, 0
  ; hunt: wait for a 3-cell interval, which can only be the start of a preamble; shorter ones stay in hunt. The level suffix is the level just entered.
hunt_lo: SET t, 9
  WAIT 1, pin, 0, tmo
  JMP to, hunt_lo_late
  JMP always, hunt_hi
hunt_lo_late: SET t, 7
  WAIT 1, pin, 0, tmo
  JMP to, run3_hi_edge
  JMP always, hunt_hi
run3_lo_edge: WAIT 0, pin, 0
  ; run3: a 3-cell run was seen. The next interval selects the preamble: 1 cell B, 2 cells W, 3 cells M.
run3_lo: SET t, 9
  WAIT 1, pin, 0, tmo
  JMP to, run3_lo_late
  JMP always, b_run1_hi
run3_lo_late: SET t, 7
  WAIT 1, pin, 0, tmo
  JMP to, m_run1_hi_edge
  JMP always, w_run1_hi
  ; b_run1, b_run2: B is 3 1 1 3: two 1-cell intervals, then a 3-cell interval starts the subframe; anything else returns to hunt.
b_run1_lo: SET t, 9
  WAIT 1, pin, 0, tmo
  JMP to, b_run1_lo_late
  JMP always, b_run2_hi
b_run1_lo_late: SET t, 7
  WAIT 1, pin, 0, tmo
  JMP to, hunt_hi_edge
  JMP always, hunt_hi
b_run2_lo: SET t, 9
  WAIT 1, pin, 0, tmo
  JMP to, b_run2_lo_late
  JMP always, hunt_hi
b_run2_lo_late: SET t, 7
  WAIT 1, pin, 0, tmo
  JMP to, start_b_hi_edge
  JMP always, hunt_hi
  ; m_run1, m_run2: M is 3 3 1 1: two 1-cell intervals after the second 3-cell run.
m_run1_lo_edge: WAIT 0, pin, 0
m_run1_lo: SET t, 9
  WAIT 1, pin, 0, tmo
  JMP to, m_run1_lo_late
  JMP always, m_run2_hi
m_run1_lo_late: SET t, 7
  WAIT 1, pin, 0, tmo
  JMP to, hunt_hi_edge
  JMP always, hunt_hi
m_run2_lo: SET t, 9
  WAIT 1, pin, 0, tmo
  JMP to, m_run2_lo_late
  JMP always, start_m_hi
m_run2_lo_late: SET t, 7
  WAIT 1, pin, 0, tmo
  JMP to, hunt_hi_edge
  JMP always, hunt_hi
  ; w_run1, w_run2: W is 3 2 1 2: a 1-cell then a 2-cell interval.
w_run1_lo: SET t, 9
  WAIT 1, pin, 0, tmo
  JMP to, w_run1_lo_late
  JMP always, w_run2_hi
w_run1_lo_late: SET t, 7
  WAIT 1, pin, 0, tmo
  JMP to, hunt_hi_edge
  JMP always, hunt_hi
w_run2_lo: SET t, 9
  WAIT 1, pin, 0, tmo
  JMP to, w_run2_lo_late
  JMP always, hunt_hi
w_run2_lo_late: SET t, 7
  WAIT 1, pin, 0, tmo
  JMP to, hunt_hi_edge
  JMP always, start_w_hi
  ; start_b, start_m, start_w: preamble recognized. The OSR holds the preamble type; y counts the 28 bits (27 down to 0).
start_b_lo_edge: WAIT 0, pin, 0
start_b_lo: SET x, 0
  MOV osr, x
  SET y, 27
  JMP always, bit_start_lo
start_m_lo_edge: WAIT 0, pin, 0
start_m_lo: SET x, 1
  MOV osr, x
  SET y, 27
  JMP always, bit_start_lo
start_w_lo_edge: WAIT 0, pin, 0
start_w_lo: SET x, 2
  MOV osr, x
  SET y, 27
  JMP always, bit_start_lo
hunt_hi_edge: WAIT 1, pin, 0
hunt_hi: SET t, 9
  WAIT 0, pin, 0, tmo
  JMP to, hunt_hi_late
  JMP always, hunt_lo
hunt_hi_late: SET t, 7
  WAIT 0, pin, 0, tmo
  JMP to, run3_lo_edge
  JMP always, hunt_lo
run3_hi_edge: WAIT 1, pin, 0
run3_hi: SET t, 9
  WAIT 0, pin, 0, tmo
  JMP to, run3_hi_late
  JMP always, b_run1_lo
run3_hi_late: SET t, 7
  WAIT 0, pin, 0, tmo
  JMP to, m_run1_lo_edge
  JMP always, w_run1_lo
b_run1_hi: SET t, 9
  WAIT 0, pin, 0, tmo
  JMP to, b_run1_hi_late
  JMP always, b_run2_lo
b_run1_hi_late: SET t, 7
  WAIT 0, pin, 0, tmo
  JMP to, hunt_lo_edge
  JMP always, hunt_lo
b_run2_hi: SET t, 9
  WAIT 0, pin, 0, tmo
  JMP to, b_run2_hi_late
  JMP always, hunt_lo
b_run2_hi_late: SET t, 7
  WAIT 0, pin, 0, tmo
  JMP to, start_b_lo_edge
  JMP always, hunt_lo
m_run1_hi_edge: WAIT 1, pin, 0
m_run1_hi: SET t, 9
  WAIT 0, pin, 0, tmo
  JMP to, m_run1_hi_late
  JMP always, m_run2_lo
m_run1_hi_late: SET t, 7
  WAIT 0, pin, 0, tmo
  JMP to, hunt_lo_edge
  JMP always, hunt_lo
m_run2_hi: SET t, 9
  WAIT 0, pin, 0, tmo
  JMP to, m_run2_hi_late
  JMP always, start_m_lo
m_run2_hi_late: SET t, 7
  WAIT 0, pin, 0, tmo
  JMP to, hunt_lo_edge
  JMP always, hunt_lo
w_run1_hi: SET t, 9
  WAIT 0, pin, 0, tmo
  JMP to, w_run1_hi_late
  JMP always, w_run2_lo
w_run1_hi_late: SET t, 7
  WAIT 0, pin, 0, tmo
  JMP to, hunt_lo_edge
  JMP always, hunt_lo
w_run2_hi: SET t, 9
  WAIT 0, pin, 0, tmo
  JMP to, w_run2_hi_late
  JMP always, hunt_lo
w_run2_hi_late: SET t, 7
  WAIT 0, pin, 0, tmo
  JMP to, hunt_lo_edge
  JMP always, start_w_lo
start_b_hi_edge: WAIT 1, pin, 0
start_b_hi: SET x, 0
  MOV osr, x
  SET y, 27
  JMP always, bit_start_hi
start_m_hi_edge: WAIT 1, pin, 0
start_m_hi: SET x, 1
  MOV osr, x
  SET y, 27
  JMP always, bit_start_hi
start_w_hi_edge: WAIT 1, pin, 0
start_w_hi: SET x, 2
  MOV osr, x
  SET y, 27
  JMP always, bit_start_hi
  ; Data bits: a 2-cell interval at a bit start is a 0; a 1-cell interval puts the phase in the middle of the bit, where another 1-cell interval makes a 1. Anything else returns to hunt.
bit_start_lo: SET t, 9
  WAIT 1, pin, 0, tmo
  JMP to, bit_start_lo_late
  JMP always, bit_mid_hi
bit_start_lo_late: SET t, 7
  WAIT 1, pin, 0, tmo
  JMP to, hunt_hi_edge
  JMP always, got0_hi
bit_mid_lo: SET t, 9
  WAIT 1, pin, 0, tmo
  JMP to, bit_mid_lo_late
  JMP always, got1_hi
bit_mid_lo_late: SET t, 7
  WAIT 1, pin, 0, tmo
  JMP to, hunt_hi_edge
  JMP always, hunt_hi
  ; Shift the bit into the ISR and into the LSR (the lane's parity XOR); count it.
got0_lo: SET x, 0
  IN x, 1
  MOV lsr, x
  JMP y--, bit_start_lo
  JMP always, frame_end_lo
got1_lo: SET x, 1
  IN x, 1
  MOV lsr, x
  JMP y--, bit_start_lo
  JMP always, frame_end_lo
  ; After 28 bits: parity XOR (CRC unit) as bit 2 of the status nibble beside the preamble type; push the word and wait for the next edge.
frame_end_lo: MOV x, crc
  JMP !x, word_even_lo
  MOV x, osr
  ADD x, 4
  JMP always, word_odd_lo
word_even_lo: MOV x, osr
word_odd_lo: IN x, 4
  PUSH
  LANE clrcrc
  WAIT 1, pin, 0
  JMP always, run3_hi
bit_start_hi: SET t, 9
  WAIT 0, pin, 0, tmo
  JMP to, bit_start_hi_late
  JMP always, bit_mid_lo
bit_start_hi_late: SET t, 7
  WAIT 0, pin, 0, tmo
  JMP to, hunt_lo_edge
  JMP always, got0_lo
bit_mid_hi: SET t, 9
  WAIT 0, pin, 0, tmo
  JMP to, bit_mid_hi_late
  JMP always, got1_lo
bit_mid_hi_late: SET t, 7
  WAIT 0, pin, 0, tmo
  JMP to, hunt_lo_edge
  JMP always, hunt_lo
got0_hi: SET x, 0
  IN x, 1
  MOV lsr, x
  JMP y--, bit_start_hi
  JMP always, frame_end_hi
got1_hi: SET x, 1
  IN x, 1
  MOV lsr, x
  JMP y--, bit_start_hi
  JMP always, frame_end_hi
frame_end_hi: MOV x, crc
  JMP !x, word_even_hi
  MOV x, osr
  ADD x, 4
  JMP always, word_odd_hi
word_even_hi: MOV x, osr
word_odd_hi: IN x, 4
  PUSH
  LANE clrcrc
  WAIT 0, pin, 0
  JMP always, run3_lo
