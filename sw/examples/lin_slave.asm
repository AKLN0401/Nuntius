; LIN 2.x slave, engine 0: answers protected identifier 0x2D (0xAD with parity) with four data bytes (LIN 2.2A chapter 2).
; Setup as in scn_lin_slave: engine 0 DIV 125 (25 ticks per bit at 19 200 baud, 52.08 us), SHIFTCFG 0; engine 1 DIV 1, SHIFTCFG 0.
; The line is logical pin 0 on uio[0] (pad 7 owned by engine 0, INSEL 0 = pad 5), open drain with a pull-up: pindirs bit 0 pulls it
; low, the output level stays 0. A byte is a low start bit, eight data bits LSB first, a high stop bit.
; Waits for a break of at least 10.6 bit times (a shorter low is ignored; the test uses 11 bits and 9 bits), then a delimiter, the sync byte
; 0x55 and the protected identifier. Any other identifier or a bad parity returns to idle with no response. For a match the engine
; pushes the identifier to engine 1 (lin_slave_sum.asm), waits 32 ticks, sends the four data bytes it pulls from its TX FIFO (byte in
; bits 31:24, also pushed to engine 1), then the checksum that engine 1 returns.
  SET pindirs, 0
  ; Break: wait for a falling edge on an idle line, then require the line to stay low for 10 x 25 + 16 ticks (10.6 bit times).
idle: WAIT 1, pin, 0
  WAIT 0, pin, 0
  SET x, 9
break_wait: JMP pin, idle
  JMP x--, break_wait delay=23
  SET pins, 0 delay=15
  JMP pin, idle
  ; Delimiter, then the sync byte. Each byte is sampled mid-bit, 18 + 18 ticks after the start edge, then every 25 ticks.
  WAIT 1, pin, 0
  WAIT 0, pin, 0
  SET x, 7 delay=17
  SET pins, 0 delay=17
sync_bit: IN pins, 1 delay=23
  JMP x--, sync_bit
  MOV osr, isr
  OUT null, 24
  OUT x, 8
  ; Must be 0x55.
  ADD x, -85
  JMP !x, pid
  JMP always, idle
  ; Protected identifier; must equal 0xAD.
pid: WAIT 0, pin, 0
  SET x, 7 delay=17
  SET pins, 0 delay=17
pid_bit: IN pins, 1 delay=23
  JMP x--, pid_bit
  MOV osr, isr
  OUT null, 24
  OUT x, 8
  ADD x, -173
  JMP !x, mine
  JMP always, idle
  ; Response: the identifier goes to engine 1 for the checksum; 32 ticks of response space.
mine: PUSH other
  SET pins, 0 delay=31
  ; y = n_data - 1; the data bytes are fetched one at a time.
  SET y, 3
data: PULL
  MOV isr, osr
  PUSH other
  MOV osr, ~osr
  OUT null, 24
  SET x, 7
  SET pindirs, 1 delay=24
tx_bit: OUT pindirs, 1 delay=23
  JMP x--, tx_bit
  SET pindirs, 0 delay=23
  JMP y--, data
  ; Checksum byte from engine 1.
  PULL
  MOV osr, ~osr
  OUT null, 24
  SET x, 7
  SET pindirs, 1 delay=24
ck_bit: OUT pindirs, 1 delay=23
  JMP x--, ck_bit
  SET pindirs, 0 delay=23
  JMP always, idle
