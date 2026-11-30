; LIN 2.x master, engine 0: break, sync field, protected identifier, then the slave's response (LIN 2.2A chapter 2).
; Setup as in scn_lin_master: engine 0 DIV 125 (25 ticks per bit at 19 200 baud, 52.08 us), SHIFTCFG 0; engine 1 DIV 1, SHIFTCFG 0.
; The line is logical pin 0 on uio[0] (pad 7 owned by engine 0, INSEL 0 = pad 5), open drain with a pull-up: pindirs bit 0 pulls it
; low, the output level stays 0. A byte is a low start bit, eight data bits LSB first, a high stop bit.
; FIFO word: the 6-bit frame identifier. The firmware adds the two parity bits (P0 = ID0^ID1^ID2^ID4, P1 = !(ID1^ID3^ID4^ID5)), sends a break
; of 13 bit times, a delimiter, 0x55 and the protected identifier, then receives n_data = 4 data bytes and the checksum. The protected
; identifier and every response byte are pushed to engine 1 (lin_master_check.asm), which checks the enhanced checksum.
  SET pindirs, 0
  ; Identifier word: t = ID; the low 6 bits and then the two parity bits go to the ISR.
main: PULL
  OUT x, 6
  MOV t, x
  IN x, 6
  ; P0 = ID0 ^ ID1 ^ ID2 ^ ID4 (y counts the ones).
  MOV osr, t
  SET y, 0
  OUT x, 1
  JMP !x, p0_b0
  ADD y, 1
p0_b0: OUT x, 1
  JMP !x, p0_b1
  ADD y, 1
p0_b1: OUT x, 1
  JMP !x, p0_b2
  ADD y, 1
p0_b2: OUT null, 1
  OUT x, 1
  JMP !x, p0_b4
  ADD y, 1
p0_b4: OUT null, 1
  MOV osr, y
  OUT x, 1
  IN x, 1
  ; P1 = !(ID1 ^ ID3 ^ ID4 ^ ID5): y starts at 1.
  MOV osr, t
  SET y, 1
  OUT null, 1
  OUT x, 1
  JMP !x, p1_b1
  ADD y, 1
p1_b1: OUT null, 1
  OUT x, 1
  JMP !x, p1_b3
  ADD y, 1
p1_b3: OUT x, 1
  JMP !x, p1_b4
  ADD y, 1
p1_b4: OUT x, 1
  JMP !x, p1_b5
  ADD y, 1
p1_b5: MOV osr, y
  OUT x, 1
  IN x, 1
  ; Break: line low for 25 + 25 + 11 * 25 ticks = 13 bit times, then a delimiter of 22 ticks high.
  SET pindirs, 1 delay=24
  SET x, 10 delay=24
break_wait: JMP x--, break_wait delay=24
  SET pindirs, 0 delay=21
  ; Sync field 0x55, sent inverted because pindirs 1 pulls the line low.
  SET x, 85
  MOV osr, ~x
  SET x, 7
  SET pindirs, 1 delay=24
sync_bit: OUT pindirs, 1 delay=23
  JMP x--, sync_bit
  SET pindirs, 0 delay=23
  ; Protected identifier from the ISR; also pushed to engine 1.
  MOV osr, ~isr
  OUT null, 24
  PUSH other
  SET x, 7
  SET pindirs, 1 delay=24
pid_bit: OUT pindirs, 1 delay=23
  JMP x--, pid_bit
  SET pindirs, 0 delay=23
  ; Response: n_data bytes and the checksum, 5 bytes. Each is sampled mid-bit, 18 + 18 ticks after the start edge, then every 25 ticks.
  SET y, 4
rx: WAIT 0, pin, 0
  SET x, 7 delay=17
  SET pins, 0 delay=17
rx_bit: IN pins, 1 delay=23
  JMP x--, rx_bit
  PUSH other
  JMP y--, rx
  JMP always, main
