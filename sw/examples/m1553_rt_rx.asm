; MIL-STD-1553B remote terminal receiver (sw/protocols_1553.py, rx_asm). Engine 0, lane 0.
; Inputs: RXP on ui[3] (pad 0) = logical input 0, RXN on ui[4] (pad 1) = logical input 1 (INSEL 0 and 1).
; Lane 0: rx table (5 states), P = 30, strobe 15, hard resync on either RXP edge, sel1 = RXN, sel2 = counter hit,
; K = 16, LSR MSB first, CRC width 1 polynomial 1. Engine: DIV 1, SHIFTCFG 0x2020. Runs with m1553_rt.asm on engine 1.
; 1553 receiver, engine 0. Lane 0: rx table (F, SP, SN, OK, ERR), P = 30, strobe at 15, hard resync on either RXP
; edge, sel1 = RXN, sel2 = counter hit, K = 16, LSR MSB first, CRC width 1 polynomial 1 (parity). Inputs: logical
; 0 = RXP, logical 1 = RXN. SHIFTCFG: OSR and ISR shift left. IRQ 1 is set by engine 1 while it transmits (the bus
; carries its own words back to the receiver, which must ignore them); IRQ 2 is set when engine 1 needs
; host data words, which this engine forwards from its TX FIFO to engine 1's.
; T holds the kind of the word being received (0 command/status sync, 1 data sync).
; Token to engine 1: bit 31 end of message, bits 22:17 A = kind (2) | lane state (3) | parity (1), 16:1 data, 0 parity.
  LANE disable
  LANE crcon
idle:
  JMP pin, act pin=0
  JMP pin, act pin=1
  JMP always, idle
act:
  SET t, 0
  WAIT 0, irq, 1, tmo
  JMP to, busy
  SET y, 0
  MOV isr, y
  LANE state, 0
  LANE clrevent
  LANE clrcnt
  LANE clrcrc delay=2
sync:
  IN pins, 2 delay=27
  MOV y, isr
  JMP !y, noword
  IN pins, 2 delay=29
  IN pins, 2 delay=29
  IN pins, 2 delay=29
  IN pins, 2 delay=29
  IN pins, 2 delay=13
  LANE rx
  MOV y, isr
  ADD y, -0x56A
  JMP !y, kc
  ADD y, -0x52B
  JMP !y, kd
  LANE disable
  SET y, 0
  MOV isr, y
  IN null, 9
  SET x, 3
  IN x, 2
  IN null, 21
  PUSH other
  JMP always, errend
kc:
  SET t, 0
  JMP always, wordend
kd:
  SET t, 1
wordend:
  WAIT 1, lane, event
  LANE disable
  SET x, 0
  MOV isr, x
  IN null, 9
  MOV x, t
  IN x, 2
  MOV x, lstate
  IN x, 3
  MOV x, crc
  IN x, 1
  MOV x, lsr
  IN x, 17
  PUSH other
  MOV x, lstate
  ADD x, -3
  JMP !x, goon
  JMP always, errend
goon:
  SET y, 0
  MOV isr, y
  LANE state, 0
  LANE clrevent
  LANE clrcnt
  LANE clrcrc delay=3
  JMP always, sync
noword:
  LANE disable
  SET y, 0
  MOV isr, y
  SET x, 1
  IN x, 1
  IN null, 31
  PUSH other
  JMP always, idle
errend:
  SET y, 0
  MOV isr, y
  SET x, 1
  IN x, 1
  IN null, 31
  PUSH other
quiet:
  SET x, 8
q1:
  JMP pin, quiet pin=0
  JMP pin, quiet pin=1
  JMP x--, q1 delay=28
  JMP always, idle
busy:
  SET t, 0
  WAIT 1, irq, 2, tmo
  JMP to, bdone
fwd:
  PULL
  MOV isr, osr
  OUT x, 1
  PUSH other
  JMP !x, fwd
bdone:
  WAIT 0, irq, 1
  JMP always, idle
