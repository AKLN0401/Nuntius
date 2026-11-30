; USB Power Delivery BMC physical layer, engine 0 (sw/protocols_usbpd.py, usbpd_phy_prog; the specification was recalled, not read).
; Setup as in pd_setup: DIV 4 (50 ticks of 4 clocks per bit, 300 kbit/s at 60 MHz), SHIFTCFG 0x4000 | 0x2000 | 31 << 8 (autopush every 31 bits, ISR shifts left);
; logical pin 0 owns uo[0] (CC transmit, idle low), logical input 0 is ui[3] (CC receive). Start with the PC at label init (address 5).
; The program executes operation words from its TX FIFO (filled by engine 1 or the host): OUT pc takes the low 8 bits as the handler address.
;   1 send a 0   2 send a 1   3 drive the line low   4 receive (the next word is the first-edge timeout in ticks)
; Receive ends 35 ticks after the last edge and pushes the bits 31 per word (first bit highest, a partial last word right-aligned), then 0x80000000 | bit count.
  JMP always, main
  JMP always, b0
  JMP always, b1
  JMP always, bend
  JMP always, rx
init: SET x, 0
  SET pins, 0
main: PULL
  OUT pc, 8
b0: MOV x, ~x
  MOV pins, x delay=31
  MOV x, x delay=13
  PULL
  OUT pc, 8
b1: MOV x, ~x
  MOV pins, x delay=22
  MOV x, ~x delay=1
  MOV pins, x delay=20
  PULL
  OUT pc, 8
bend: SET x, 0 delay=1
  SET pins, 0
  JMP always, main
rx: PULL
  MOV t, osr
  SET x, 0
  SET y, 1
  JMP always, aw
a: SET t, 35
aw: WAIT 1, pin, 0, tmo
  JMP to, done delay=28
  JMP pin, a0
  IN y, 1
  ADD x, 1
  JMP always, a
a0: IN null, 1
  ADD x, 1
  JMP always, b
b: SET t, 35
  WAIT 0, pin, 0, tmo
  JMP to, done delay=28
  JMP pin, b1s
  IN null, 1
  ADD x, 1
  JMP always, a
b1s: IN y, 1
  ADD x, 1
  JMP always, b
done: PUSH
  IN y, 1
  IN x, 31
  SET x, 0
  JMP always, main
