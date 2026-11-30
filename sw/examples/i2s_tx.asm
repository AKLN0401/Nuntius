; I2S transmitter, 16-bit stereo, 3 MHz bit clock (Philips I2S bus specification, revised June 5, 1996). Setup as in scn_i2s_tx: engine 0 DIV 1,
; SHIFTCFG 0x60 (OSR shifts left, autopull at 32); logical pins 0, 1, 2 own uo_out[0], uo_out[1], uo_out[2]: BCLK, WS, SD. One FIFO word per
; frame, left sample in bits 31:16 and right sample in 15:0, sent MSB first. SD changes while BCLK is low, and WS changes one bit clock before
; the MSB of the word it selects (WS low = left channel). Each bit clock is a block of 20 clocks (one tick each): BCLK low for 10, high for 10.
; The pins are written as a constant (pins = SD << 2 | WS << 1 | BCLK), so the program is a state machine with one block for each combination of WS and
; SD (clk_ws<w>_sd<d>) and a boundary block for each half frame (edge_...) that flips WS. x counts the 15 other bit clocks of a half frame and the
; next data bit is fetched with OUT y, 1 while BCLK is high. If the FIFO runs dry the autopulling OUT stalls the engine with BCLK high.
  ; WS high (right channel of the previous frame) and BCLK high: the first boundary block loads the first bit of the left word.
  SET pins, 3 delay=8
  JMP always, edge_ws1_sd0_in
  ; Boundary block: WS goes low, SD gets the MSB fetched earlier, then fetch the next bit (x = 14 more bit clocks).
edge_ws1_sd0_in: SET pins, 0 delay=9
  SET pins, 1 delay=5
  SET x, 14
  OUT y, 1
  JMP !y, edge_ws1_sd0_in_next0
  JMP always, clk_ws0_sd1
edge_ws1_sd0_in_next0: JMP always, clk_ws0_sd0
  ; Normal block: BCLK low 10 clocks with the bit on SD, BCLK high; fetch the next bit; leave through x-- until the half frame is done.
clk_ws0_sd0: SET pins, 0 delay=9
  SET pins, 1 delay=6
  OUT y, 1
  JMP !y, clk_ws0_sd0_next0
  JMP x--, clk_ws0_sd1
edge_ws0_sd1_a0: SET pins, 6 delay=9
  SET pins, 7 delay=5
  SET x, 14
  OUT y, 1
  JMP !y, edge_ws0_sd1_a0_next0
  JMP always, clk_ws1_sd1
edge_ws0_sd1_a0_next0: JMP always, clk_ws1_sd0
clk_ws0_sd0_next0: JMP x--, clk_ws0_sd0
edge_ws0_sd0_a0: SET pins, 2 delay=9
  SET pins, 3 delay=5
  SET x, 14
  OUT y, 1
  JMP !y, edge_ws0_sd0_a0_next0
  JMP always, clk_ws1_sd1
edge_ws0_sd0_a0_next0: JMP always, clk_ws1_sd0
clk_ws0_sd1: SET pins, 4 delay=9
  SET pins, 5 delay=6
  OUT y, 1
  JMP !y, clk_ws0_sd1_next0
  JMP x--, clk_ws0_sd1
edge_ws0_sd1_a1: SET pins, 6 delay=9
  SET pins, 7 delay=5
  SET x, 14
  OUT y, 1
  JMP !y, edge_ws0_sd1_a1_next0
  JMP always, clk_ws1_sd1
edge_ws0_sd1_a1_next0: JMP always, clk_ws1_sd0
clk_ws0_sd1_next0: JMP x--, clk_ws0_sd0
edge_ws0_sd0_a1: SET pins, 2 delay=9
  SET pins, 3 delay=5
  SET x, 14
  OUT y, 1
  JMP !y, edge_ws0_sd0_a1_next0
  JMP always, clk_ws1_sd1
edge_ws0_sd0_a1_next0: JMP always, clk_ws1_sd0
clk_ws1_sd0: SET pins, 2 delay=9
  SET pins, 3 delay=6
  OUT y, 1
  JMP !y, clk_ws1_sd0_next0
  JMP x--, clk_ws1_sd1
edge_ws1_sd1_a0: SET pins, 4 delay=9
  SET pins, 5 delay=5
  SET x, 14
  OUT y, 1
  JMP !y, edge_ws1_sd1_a0_next0
  JMP always, clk_ws0_sd1
edge_ws1_sd1_a0_next0: JMP always, clk_ws0_sd0
clk_ws1_sd0_next0: JMP x--, clk_ws1_sd0
edge_ws1_sd0_a0: SET pins, 0 delay=9
  SET pins, 1 delay=5
  SET x, 14
  OUT y, 1
  JMP !y, edge_ws1_sd0_a0_next0
  JMP always, clk_ws0_sd1
edge_ws1_sd0_a0_next0: JMP always, clk_ws0_sd0
clk_ws1_sd1: SET pins, 6 delay=9
  SET pins, 7 delay=6
  OUT y, 1
  JMP !y, clk_ws1_sd1_next0
  JMP x--, clk_ws1_sd1
edge_ws1_sd1_a1: SET pins, 4 delay=9
  SET pins, 5 delay=5
  SET x, 14
  OUT y, 1
  JMP !y, edge_ws1_sd1_a1_next0
  JMP always, clk_ws0_sd1
edge_ws1_sd1_a1_next0: JMP always, clk_ws0_sd0
clk_ws1_sd1_next0: JMP x--, clk_ws1_sd0
edge_ws1_sd0_a1: SET pins, 0 delay=9
  SET pins, 1 delay=5
  SET x, 14
  OUT y, 1
  JMP !y, edge_ws1_sd0_a1_next0
  JMP always, clk_ws0_sd1
edge_ws1_sd0_a1_next0: JMP always, clk_ws0_sd0
