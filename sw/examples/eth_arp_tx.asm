; 10BASE-T ARP responder, engine 1: link pulses and the reply. Lane 1: eth_tx table, P = 3, LSR
; threshold 32, not attached, K = 5, sel1 = counter hit, sel2 = LSR empty, CRC32 0x04C11DB7. TD+ and
; TD- on logical pins 0 and 1, DIV 1. Engine 0 (eth_arp_rx.asm) pushes four words and sets IRQ 0 per
; received frame; the fourth is the address to continue at. The FCS is loaded one clock after the
; lane takes the last data bit, which the timed wait before MOV x, ~crc arranges.
  SET pindirs, 3
  SET pins, 0
nlp: SET pins, 1 delay=5
  SET pins, 0
rearm: SET x, 14
wait: SET t, 65535
  WAIT 1, irq, 0, tmo
  JMP to, again
  JMP always, frame
again: JMP x--, wait
  JMP always, nlp
frame: IRQ clear, 0
  PULL
  MOV y, osr
  PULL
  MOV isr, osr
  PULL
  MOV t, osr
  PULL
  OUT pc, 8
reply: MOV osr, isr
  SET x, 0 delay=31
  SET x, 0 delay=31
  SET x, 0 delay=31
  SET x, 0 delay=31
  SET x, 0 delay=31
  SET x, 0 delay=31
  SET x, 0 delay=31
  SET x, 0 delay=31
  SET x, 0 delay=31
  SET x, 0 delay=31
  SET x, 0 delay=31
  SET x, 0 delay=31
  SET x, 0 delay=31
  SET x, 0 delay=31
  SET x, 0 delay=31
  SET x, 0 delay=31
  SET x, 0 delay=31
  SET x, 0 delay=31
  SET x, 0 delay=23
  SET x, 0
  MOV x, ~x
  MOV crc, x
  LANE crcoff
  SET x, 0x5555
  IN x, 16
  IN x, 16
  LANE state, 0
  MOV lsr, isr
  LANE tx
  SET x, 0x5555
  IN x, 16
  SET x, 0xD555
  IN x, 16
  WAIT 1, lane, lsr_empty
  MOV lsr, isr
  WAIT 1, lane, lsr_empty
  MOV lsr, y
  LANE crcon
  MOV x, osr
  IN x, 16
  SET x, 0x2
  IN x, 16
  WAIT 1, lane, lsr_empty
  MOV lsr, isr
  SET x, 0x0
  IN x, 16
  SET x, 0xaa00
  IN x, 16
  WAIT 1, lane, lsr_empty
  MOV lsr, isr
  SET x, 0x608
  IN x, 16
  SET x, 0x100
  IN x, 16
  WAIT 1, lane, lsr_empty
  MOV lsr, isr
  SET x, 0x8
  IN x, 16
  SET x, 0x406
  IN x, 16
  WAIT 1, lane, lsr_empty
  MOV lsr, isr
  SET x, 0x200
  IN x, 16
  SET x, 0x2
  IN x, 16
  WAIT 1, lane, lsr_empty
  MOV lsr, isr
  SET x, 0x0
  IN x, 16
  SET x, 0xaa00
  IN x, 16
  WAIT 1, lane, lsr_empty
  MOV lsr, isr
  SET x, 0xa
  IN x, 16
  SET x, 0x2a00
  IN x, 16
  WAIT 1, lane, lsr_empty
  MOV lsr, isr
  WAIT 1, lane, lsr_empty
  MOV lsr, y
  WAIT 1, lane, lsr_empty
  MOV lsr, osr
  WAIT 1, lane, lsr_empty
  MOV lsr, t
  SET x, 0
  SET y, 3
zero: WAIT 1, lane, lsr_empty
  MOV lsr, x
  JMP y--, zero
  SET x, 0 delay=31
  SET x, 0 delay=31
  SET x, 0 delay=31
  SET x, 0 delay=31
  SET x, 0 delay=31
  SET x, 0 delay=28
  MOV x, ~crc
  MOV lsr, ::x
  WAIT 1, lane, cnt_hit
  LANE disable
  LANE crcoff
  LANE clrcnt
  JMP always, rearm
