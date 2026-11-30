; SpaceWire data-strobe receive (sw/protocols_spacewire.py, sw_rx_prog; the standard was recalled, not read).
; Setup as in spw_setup: engine 1 DIV 1; lane 1 with the table ds_rx_table (state = previous D xor S; a change of D xor S shifts D into the LSR), P = 1,
; SEL1 = pin B, pin A = logical input 0 = ui[3] (D), pin B = logical input 1 = ui[4] (S), LSR threshold 32, attached to the RX FIFO: every 32 bits become a word.
; The engine only enables the lane.
  LANE rx
idle: JMP always, idle
