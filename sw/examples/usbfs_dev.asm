; Full-speed USB device, engine 1 (device state and transmitter). Start at the label main (PC register 0x4004
; of engine 1 = 3); the table at address 0 is the NAK packet. Setup as in protocols_usbfs.configure: lane 1 with
; table protocols_usbfs.tx_table() TX, P = 5, K = 6, LSR threshold 16, LSB-first, CRC width 32 (the CRC register
; holds the control-transfer state S, the transmit lane never feeds it); engine DIV 1. D+ and D- on pads 7 and 8
; (uio[0], uio[1]), engine 1 logical pins 0 and 1, also the inputs (INSEL of engine 1 inputs 0 and 1 = pads 5
; and 6). Engine 0 pushes the packets it received: see usbfs_rx.asm. State S, T (address) and ISR (request) are
; described in protocols_usbfs.py above dev_build. Replies are tables of SET and JMP pairs, one per 16-bit unit.
t_nak: SET x, 23168
  JMP always, rfirst
  JMP always, eops
main: PULL
disp: OUT x, 16
disp2: ADD x, -27008
  JMP !x, h_in
  ADD x, -30720
  JMP !x, h_out
  ADD x, 23040
  ADD x, 23040
  JMP !x, h_setup
  ADD x, 11521
  JMP !x, h_reset
  ADD x, -1845
  JMP !x, h_ack
sync_drain: WAIT 1, irq, 0
  IRQ clear, 0
  SET y, 3
drain: PULL noblock
  JMP y--, drain
  PULL noblock
  JMP always, main
h_in: OUT x, 11
  MOV y, t
  JMP x!=y, sync_drain
  MOV osr, crc
  OUT y, 8
repN: WAIT 1, irq, 0
  IRQ clear, 0
  MOV osr, y
  OUT pc, 8
rfirst: MOV lsr, x
  ADD y, 2
  WAIT 1, pin, 0
  LANE tx
  PULL noblock
fetch: MOV osr, y
  OUT pc, 8
emit: WAIT 1, lane, lsr_empty
  MOV lsr, x
  ADD y, 2
  JMP always, fetch
eops: WAIT 1, lane, lsr_empty
eops2: LANE state, 2 delay=17
  LANE disable
  LANE state, 0
  JMP always, sync_drain
ack_go: WAIT 1, pin, 0
  LANE tx
  PULL noblock
  JMP always, eops
h_out: OUT x, 11
  MOV y, t
  JMP x!=y, sync_drain
  MOV osr, crc
  OUT null, 8
  OUT x, 2
  JMP !x, sync_drain
  ADD x, -1
  JMP !x, o_ack
  SET x, 23168
  MOV lsr, x
  SET x, 256
  MOV isr, x
  JMP always, o_go
o_ack: SET x, 53888
  MOV lsr, x
  SET x, 0
  MOV isr, x
o_go: SET x, 19328
  JMP always, tok_next
h_setup: OUT x, 11
  MOV y, t
  JMP x!=y, sync_drain
  SET x, 53888
  MOV lsr, x
  SET x, 50048
tok_next: WAIT 1, irq, 0
  IRQ clear, 0
  PULL noblock
  PULL
  OUT y, 16
  JMP x!=y, tok_bad
  ADD x, -19328
  JMP !x, o_eop
  JMP always, d_setup
tok_bad: MOV x, y
  JMP always, disp2
o_eop: WAIT 1, irq, 0
  IRQ clear, 0
  PULL noblock
  OUT x, 16
  SET y, 39503
  JMP x!=y, main
  MOV crc, isr
  JMP always, ack_go
d_setup: OUT x, 16
  IN x, 16
  WAIT 1, irq, 0
  IRQ clear, 0
  PULL noblock
  OUT x, 16
  IN x, 16
  PULL noblock
  OUT y, 16
  PULL noblock
  OUT x, 16
  ADD x, -10033
  JMP x--, main
  WAIT 1, pin, 0
  LANE tx
  MOV osr, isr
  OUT x, 16
  ADD x, -1664
  JMP !x, p_get
  ADD x, 384
  JMP !x, p_set
  ADD x, -1024
  JMP !x, p_cfg
p_stall: SET x, 244
  JMP always, p_done
p_cfg: MOV x, t
  IN x, 16
p_set: SET x, 4335
  JMP always, p_done
p_get: OUT null, 8
  OUT x, 8
  ADD x, -1
  JMP !x, p_dev
  ADD x, -1
  JMP x--, p_stall
  MOV x, y
  SET y, 1486
  ADD x, -9
  JMP x--, p_got
  SET y, 5582
  JMP always, p_got
p_dev: SET y, 1453
p_got: MOV x, y
p_done: MOV crc, x
  JMP always, eops
h_ack: WAIT 1, irq, 0
  IRQ clear, 0
  PULL noblock
  MOV osr, crc
  OUT null, 10
  OUT x, 4
  JMP !x, main
  ADD x, -3
  JMP !x, ack_last
  ADD x, -1
  JMP !x, ack_sin
  ADD x, -1
  JMP !x, ack_c9
  MOV x, crc
  ADD x, 1037
  MOV crc, x
  JMP always, main
ack_c9: SET x, 3575
  JMP always, ack_set
ack_last: SET x, 512
ack_set: MOV crc, x
  JMP always, main
ack_sin: MOV osr, isr
  OUT null, 16
  OUT x, 7
  MOV t, x
  LANE clrcrc
  JMP always, main
h_reset: SET t, 0
  LANE clrcrc
  JMP always, sync_drain
t_dev0: SET x, 19328
  JMP always, rfirst
  SET x, 274
  JMP always, emit
  SET x, 512
  JMP always, emit
  SET x, 0
  JMP always, emit
  SET x, 2048
  JMP always, emit
  SET x, 59223
  JMP always, emit
  JMP always, eops
t_dev1: SET x, 50048
  JMP always, rfirst
  SET x, 26214
  JMP always, emit
  SET x, 1
  JMP always, emit
  SET x, 256
  JMP always, emit
  SET x, 0
  JMP always, emit
  SET x, 57711
  JMP always, emit
  JMP always, eops
t_dev2: SET x, 19328
  JMP always, rfirst
  SET x, 256
  JMP always, emit
  SET x, 36671
  JMP always, emit
  JMP always, eops
t_cfg0: SET x, 19328
  JMP always, rfirst
  SET x, 521
  JMP always, emit
  SET x, 18
  JMP always, emit
  SET x, 257
  JMP always, emit
  SET x, 32768
  JMP always, emit
  SET x, 45070
  JMP always, emit
  JMP always, eops
t_cfg1: SET x, 50048
  JMP always, rfirst
  SET x, 2354
  JMP always, emit
  SET x, 4
  JMP always, emit
  SET x, 0
  JMP always, emit
  SET x, 255
  JMP always, emit
  SET x, 19940
  JMP always, emit
  JMP always, eops
t_cfg2: SET x, 19328
  JMP always, rfirst
  SET x, 0
  JMP always, emit
  SET x, 20478
  JMP always, emit
  JMP always, eops
t_zlp: SET x, 19328
  JMP always, rfirst
  SET x, 0
  JMP always, emit
  JMP always, eops
t_stall: SET x, 7808
  JMP always, rfirst
  JMP always, eops
t_cfg9b: SET x, 50048
  JMP always, rfirst
  SET x, 49458
  JMP always, emit
  SET x, 65386
  JMP always, emit
  SET x, 0 delay=31
  JMP always, eops2 delay=3
