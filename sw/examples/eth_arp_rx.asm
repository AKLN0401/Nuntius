; 10BASE-T ARP responder, engine 0: receives as eth_rx.asm (same lane 0 setup, DIV 1) and checks a
; broadcast ARP request for 10.0.0.42 on the fly. Per frame it pushes four words to engine 1 and sets
; IRQ 0: reply words 0, 9, and 10 (requester MAC and IP), then the address engine 1 continues at:
; 20 (reply) when every check and the FCS pass, else 4 (rearm).
arm:
  SET y, 0
  MOV y, ~y
  MOV crc, y
  LANE crcoff
  LANE state, 0
  LANE clrcnt
  LANE clrevent
  LANE rx
  WAIT 1, lane, event
  MOV osr, time
  LANE clrevent delay=2
  LANE crcon
  SET t, 188
  WAIT 1, lane, event, tmo
  JMP to, rd0
  JMP always, rej0
rd0:
  MOV y, lsr
  SET x, 0
  MOV x, ~x
  JMP x!=y, rej0
  SET t, 185
  WAIT 1, lane, event, tmo
  JMP to, r25
  JMP always, rej0
r25:
  MOV y, lsr
  MOV osr, y
  OUT x, 16
  SET y, 0xFFFF
  JMP x!=y, rej0
  SET t, 184
  WAIT 1, lane, event, tmo
  JMP to, r35
  JMP always, rej0
r35:
  MOV y, lsr
  MOV x, osr
  IN x, 16
  IN y, 16
  PUSH other
  MOV osr, y
  SET t, 183
  WAIT 1, lane, event, tmo
  JMP to, r46
  JMP always, rej1
r46:
  MOV y, lsr
  SET x, 0x608
  IN x, 16
  SET x, 0x100
  IN x, 16
  MOV x, isr
  JMP x!=y, rej1
  SET t, 182
  WAIT 1, lane, event, tmo
  JMP to, r58
  JMP always, rej1
r58:
  MOV y, lsr
  SET x, 0x8
  IN x, 16
  SET x, 0x406
  IN x, 16
  MOV x, isr
  JMP x!=y, rej1
  SET t, 182
  WAIT 1, lane, event, tmo
  JMP to, r70
  JMP always, rej1
r70:
  MOV y, lsr
  IN y, 16
  IN null, 16
  MOV y, isr
  SET x, 0x0100
  JMP x!=y, rej1
  SET t, 375
  WAIT 1, lane, event, tmo
  JMP to, r81
  JMP always, rej1
r81:
  MOV y, lsr
  OUT null, 16
  OUT x, 16
  IN x, 16
  IN y, 16
  PUSH other
  MOV osr, y
  OUT null, 16
  OUT x, 16
  MOV isr, x
  PUSH other
  SET t, 370
  WAIT 1, lane, event, tmo
  JMP to, r97
  JMP always, rej3
r97:
  MOV y, lsr
  MOV osr, y
  OUT null, 16
  OUT x, 16
  SET y, 0xa
  JMP x!=y, rej3
  SET t, 183
  WAIT 1, lane, event, tmo
  JMP to, r108
  JMP always, rej3
r108:
  MOV y, lsr
  MOV osr, y
  OUT x, 16
  SET y, 0x2a00
  JMP x!=y, rej3
  WAIT 1, lane, event
  LANE disable
  SET x, 0xdd7b
  SET y, 0xc704
  IN x, 16
  IN y, 16
  MOV y, isr
  MOV x, crc
  JMP x!=y, rej3
  SET x, 20
  MOV isr, x
  PUSH other
  IRQ set, 0
  JMP always, arm
rej0:
  PUSH other
rej1:
  PUSH other
  PUSH other
rej3:
  SET x, 4
  MOV isr, x
  PUSH other
  IRQ set, 0
  WAIT 1, lane, event
  LANE disable
  JMP always, arm
