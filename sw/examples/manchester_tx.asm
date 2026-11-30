; IEEE 802.3 Manchester frame (10 Mbit/s). Setup as in scn_manchester_tx: lane 0 with LCT table
; lct.manchester() TX, P = 3 clocks per half bit, LSR threshold 32, attached to the TX FIFO, so the host
; streams the frame (preamble, SFD, payload, FCS) and the engine only starts and stops the lane.
  LANE tx
  WAIT 1, lane, underrun
  LANE disable
end: JMP always, end
