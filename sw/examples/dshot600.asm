; DShot600 transmitter (Betaflight DShot description; BLHeli_32 ESC input). Setup as in scn_dshot_tx: lane 0 with the NRZ transmit table
; (lct.nrz()) used only as a checksum calculator: P = 1, LSR threshold 12 MSB first, CRC unit polynomial 1 width 4 (x^4 + 1, which XORs the
; three nibbles); its output pins are logical pins 6 and 7, which no pad owns. Engine 0 DIV 1, SHIFTCFG 0x20 (OSR shifts left); logical pin 0
; owns uo_out[0]. FIFO word: bits 31:20 the 12-bit value (throttle << 1 | telemetry), bit 19 inverts the checksum (error injection).
; Each frame is 16 bits, value then 4-bit checksum, MSB first, one bit per 100 clocks (600 kbit/s): a 1 is high for 75 clocks, a 0 for 37. The
; bit loop takes the pin high with a side-set on the jump and counts clocks with delays.
  SET pins, 0
  ; CRC unit on; the lane runs only to feed the CRC unit.
  LANE crcon
  LANE tx
  ; Pull the word; x = value, y = invert flag.
frame: PULL
  OUT x, 12
  OUT y, 1
  IN null, 32
  IN x, 12
  ; Feed the 12 bits through the lane's CRC unit, one bit per clock.
  LANE clrcrc
  MOV lsr, isr
  WAIT 1, lane, lsr_empty
  ; Checksum from the CRC register, inverted if flagged, then the 12 value bits: ISR = value, checksum.
  MOV isr, crc
  JMP !y, good
  MOV y, ~isr
  JMP always, join
good: MOV y, isr
join: IN y, 4
  ; OSR = value (12) and checksum (4), 16 bits; y counts the bits.
  IN x, 12
  MOV osr, isr
  SET y, 15
  OUT x, 1
  ; Bit: the pin goes high with the branch (side-set); a 1 stays high 75 clocks, a 0 stays high 37 clocks.
bit: JMP !x, zero side=1,0
  SET t, 0 delay=31
  SET t, 0 delay=31
  SET t, 0 delay=9
  SET pins, 0 delay=22
  OUT x, 1
  JMP y--, bit
  JMP always, end
zero: SET t, 0 delay=31
  SET t, 0 delay=3
  SET pins, 0 delay=31
  SET t, 0 delay=28
  OUT x, 1
  JMP y--, bit
end: JMP always, frame
