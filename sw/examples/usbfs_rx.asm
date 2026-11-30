; Full-speed USB device, engine 0 (receiver). Setup as in protocols_usbfs.configure: lane 0 with table
; protocols_usbfs.rx_table() RX, P = 5, sample at 2, hard sync on either edge, K = 6 (sel1 = counter hit),
; sel2 = pin B, no FIFO attach, LSB-first LSR, CRC 0x8005 width 16; engine DIV 1. D+ and D- are the logical
; pins 0 and 1 (INSEL of engine 0 inputs 0 and 1 = pads 5 and 6, uio_in[0] and uio_in[1]).
; The lane decodes NRZI, drops stuff bits and sets the event flag for each decoded bit; the engine only
; counts events (it never reads a bit), pushes each full 32-bit LSR to engine 1, and at SE0 pushes
; the CRC16 register (META) and sets IRQ 0. Then it re-arms and waits for J.
; Per decoded bit 4 clocks (an event comes every 5, or 4 when the host clock is fast): JMP event, LANE clrevent,
; MOV isr lsr, JMP y--; the word end adds PUSH and SET. The event is polled every second instruction.
  LANE state, 2
  LANE crcon
  LANE rx
  JMP always, arm
got: LANE clrevent
  MOV isr, lsr
  JMP y--, spin
  PUSH noblock other
  SET y, 31
spin: JMP event, got
  JMP pin, spin pin=1
  JMP event, got
  JMP pin, spin
  JMP event, got
  JMP pin, spin pin=1
  MOV isr, crc
  PUSH noblock other
  IRQ set, 0
arm: SET y, 31
  SET x, 65535
  MOV crc, x
  LANE clrevent
  SET x, 50
wj: JMP pin, spin
  JMP pin, spin pin=1
  JMP x--, wj
  SET x, 127
  MOV isr, x
  PUSH noblock other
  IRQ set, 0
  WAIT 1, pin, 0
  JMP always, spin
