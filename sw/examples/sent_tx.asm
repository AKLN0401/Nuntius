; SENT transmitter, 3 us tick (SAE J2716). Setup as in scn_sent_tx: lane 0 with the NRZ transmit table (lct.nrz()) used only as a CRC
; calculator: P = 1, LSR threshold 28 MSB first, CRC unit polynomial 0x0D width 4 (x^4 + x^3 + x^2 + 1); engine 0 DIV 180 (one tick per SENT tick),
; SHIFTCFG 0x2020 (OSR and ISR shift left); logical pin 0 owns uo_out[0]. Output pins of the lane are 6 and 7 (unowned).
; FIFO word: status nibble in bits 31:28, six data nibbles in bits 27:4, bit 3 set to corrupt the checksum. A frame is a 56-tick synchronization pulse,
; the status nibble, six data nibbles and the checksum nibble, each pulse 5 ticks low and 7 + n ticks high (12 + n total for nibble n), and a
; closing 5-tick low pulse. The checksum is the CRC-4 of the six data nibbles with seed 5 followed by one more step with a zero nibble (the
; recommended implementation of J2716); the lane computes it from the 24 data bits and a zero nibble (28 bits) for the next frame while the
; current one is on the line, and a wrong checksum is sent by inverting it. The next word is pulled during the closing pulse.
  ; Line idle high.
  SET pins, 1
  LANE crcon
  LANE tx
  ; Prepare the first frame: status in t and x, data nibbles in the OSR, checksum in the ISR.
  PULL
  OUT x, 4
  MOV t, x
  OUT y, 24
  OUT x, 4
  IN null, 32
  IN y, 24
  IN null, 8
  MOV osr, isr
  SET y, 5
  MOV crc, y
  ; The lane runs the CRC over status and data nibbles (28 bits) and one zero nibble; the result is in the CRC register.
  MOV lsr, isr
  WAIT 1, lane, lsr_empty
  JMP !x, plain_first
  MOV x, ~crc
  IN null, 32
  IN x, 4
  JMP always, join_first
plain_first: MOV isr, crc
join_first: MOV x, t
  ; Synchronization pulse: 5 ticks low, 51 ticks high.
frame: SET pins, 0 delay=4
  SET pins, 1 delay=31
  SET t, 0 delay=18
  ; Status nibble, six data nibbles, then the checksum nibble: each is 5 ticks low and 7 + n ticks high; the next value is fetched in the low phase.
  SET pins, 0
  OUT y, 4 delay=3
  SET pins, 1 delay=4
pulse0: JMP x--, pulse0
  MOV x, y
  SET pins, 0
  OUT y, 4 delay=3
  SET pins, 1 delay=4
pulse1: JMP x--, pulse1
  MOV x, y
  SET pins, 0
  OUT y, 4 delay=3
  SET pins, 1 delay=4
pulse2: JMP x--, pulse2
  MOV x, y
  SET pins, 0
  OUT y, 4 delay=3
  SET pins, 1 delay=4
pulse3: JMP x--, pulse3
  MOV x, y
  SET pins, 0
  OUT y, 4 delay=3
  SET pins, 1 delay=4
pulse4: JMP x--, pulse4
  MOV x, y
  SET pins, 0
  OUT y, 4 delay=3
  SET pins, 1 delay=4
pulse5: JMP x--, pulse5
  MOV x, y
  SET pins, 0
  MOV y, isr delay=3
  SET pins, 1 delay=4
pulse6: JMP x--, pulse6
  MOV x, y
  SET pins, 0
  SET t, 0 delay=3
  SET pins, 1 delay=4
pulse7: JMP x--, pulse7
  MOV x, y
  ; Closing low pulse, then prepare the next frame.
  SET pins, 0 delay=4
  SET pins, 1
  PULL
  OUT x, 4
  MOV t, x
  OUT y, 24
  OUT x, 4
  IN null, 32
  IN y, 24
  IN null, 8
  MOV osr, isr
  SET y, 5
  MOV crc, y
  MOV lsr, isr
  WAIT 1, lane, lsr_empty
  JMP !x, plain_next
  MOV x, ~crc
  IN null, 32
  IN x, 4
  JMP always, join_next
plain_next: MOV isr, crc
join_next: MOV x, t
  SET t, 0 delay=9
  JMP always, frame
