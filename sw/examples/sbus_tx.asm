; Futaba S.BUS transmitter, 14 ms frame period (sw/protocols_sbus.py, sbus_tx_prog; description from memory, no public Futaba specification).
; Setup as in scn_sbus_tx: engine 0 DIV 24 (25 ticks of 24 clocks per bit, 600 clocks: 100 000 baud at 60 MHz), SHIFTCFG 8 (OSR threshold 8, shift right);
; lane 0 with the NRZ transmit table (lct.nrz()) used only as a parity calculator: P = 1, LSR threshold 8 LSB first, CRC unit width 1 polynomial 1 (the
; register is the parity of the bits fed); its output pins are logical pins 6 and 7, which no pad owns. Logical pin 0 owns uo_out[0], idle low.
; The line is inverted: start bit high, data bits inverted, even parity, two stop bits low. FIFO words: the 25 frame bytes, bit 8 set on the last byte.
; Characters are back to back (7200 clocks); the last one is followed by idle so that frame starts are 14 ms apart.
  SET pins, 0
  LANE crcon
  LANE tx
L3: PULL
  LANE clrcrc
  MOV lsr, osr
  SET pins, 1 delay=22
  MOV x, crc
L8: OUT y, 1
  MOV pins, ~y delay=22
  JMP !osre, L8
  JMP !x, L14
  SET pins, 0 delay=23
  JMP always, L15
L14: SET pins, 1 delay=24
L15: SET pins, 0 delay=24
  SET pins, 0 delay=19
  OUT y, 1
  JMP !y, L3
  SET x, 27497
L20: JMP x--, L20
  JMP always, L3
