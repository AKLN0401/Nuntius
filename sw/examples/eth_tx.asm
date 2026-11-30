; 10BASE-T transmit port, engine 0. Lane 0: eth_tx table, P = 3 clocks per half bit, LSR threshold 32,
; attached to the TX FIFO, K = 5, sel1 = counter hit, sel2 = LSR empty. Pads: TD+ logical pin 0, TD-
; logical pin 1. DIV 1. Engine 1 (eth_tx_gen.asm) fills the FIFO and sets IRQ 0 to request a frame.
; Idle: a link test pulse (TD+ high 6 clocks = 100 ns) every 15 * 65 539 clocks = 16.4 ms, inside
; 16 ms +- 8 ms. A frame restarts the interval.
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
  LANE state, 0
  LANE tx
  WAIT 1, lane, cnt_hit
  LANE disable
  LANE clrcnt
  JMP always, rearm
