; SDI-12 v1.4 physical layer, engine 0 (used by both the data recorder and the sensor). Setup as in scn_recorder and scn_sensor:
; DIV 2500 (41.67 us per tick, 20 ticks per bit at 1200 baud), SHIFTCFG 8 (OSR threshold 8, shift right). Logical pin 0 is the line:
; pad 7 (uio[0]) is owned by engine 0 logical pin 0 with its output enable, and INSEL 0 of engine 0 is pad 5 (uio_in[0]). The pad carries
; UART polarity (1 = marking, idle); an external inverting tri-state buffer enabled by uio_oe[0] drives the SDI-12 line, which has a pull-down,
; and a Schmitt inverter returns the line to uio_in[0].
; Engine 1 pushes operation words to this engine's TX FIFO. The low 8 bits are the handler address (OUT pc, 8), the rest is the parameter.
; Handler addresses: setcmd=3, drive0=6, drive1=8, release=13, lowrun=17, markrun=29, txc=37, txcmd=39, rxc=64.
;   drive0 / drive1  n << 8   drive spacing / marking for n + 6 ticks and leave the line driven
;   release          n << 8   release the line and wait n + 2 ticks
;   setcmd           (next word) store a command word in Y: characters as bytes (c << 1) | last, first at bit 0
;   txcmd            send the stored command (7 data bits, even parity), release the line after the last character
;   txc              (c << 1 | last) << 8   send one character; release the line after it if last
;   rxc              n << 8   wait at most n ticks for a start bit, sample every 20 ticks from 29 ticks after the edge (the middle of the first
;                    data bit); replies to engine 1: ticks left (0xFFFFFFFF on timeout), then the frame word (bit 31 odd parity of the
;                    eight bits, bit 30 stop, bit 29 parity bit, bits 28 to 22 the data d6 to d0)
;   lowrun           n << 8   wait for spacing; reply 1 if it lasts n ticks (and has ended), else 0
;   markrun          n << 8   reply 1 if the line stays marking for n ticks, 0 if spacing starts first
  SET pindirs, 0
main: PULL
  OUT pc, 8
setcmd: PULL
  MOV y, osr
  JMP always, main
drive0: SET pins, 0
  JMP always, dcom
drive1: SET pins, 1
dcom: OUT x, 16
  SET pindirs, 1
dl: JMP x--, dl
  JMP always, main
release: OUT x, 16
  SET pindirs, 0
rl: JMP x--, rl
  JMP always, main
lowrun: OUT x, 16
  MOV t, x
  WAIT 0, pin, 0
  WAIT 1, pin, 0, tmo
  JMP to, lrbrk
  SET x, 0
  JMP always, rep
lrbrk: WAIT 1, pin, 0
  SET x, 1
rep: MOV isr, x
  PUSH other
  JMP always, main
markrun: OUT x, 16
  MOV t, x
  WAIT 0, pin, 0, tmo
  SET x, 0
  JMP to, mrhit
  JMP always, rep
mrhit: SET x, 1
  JMP always, rep
txc: MOV osr, osr
  JMP always, drv
txcmd: MOV osr, y
drv: SET pins, 1
  SET pindirs, 1
char: SET t, 0
  OUT x, 1
  MOV isr, x
  SET pins, 0 delay=18
bit: OUT x, 1
  MOV pins, x
  JMP !x, z
  MOV x, t
  ADD x, 1
  MOV t, x
j: JMP !osre, bit delay=13
  MOV x, isr
  MOV pins, t delay=19
  SET pins, 1 delay=19
  JMP !x, more
  SET pindirs, 0
  JMP always, main
more: MOV x, osr
  JMP !x, main
  MOV osr, osr
  JMP always, char
z: JMP always, j delay=2
rxc: OUT x, 16
  MOV t, x
  WAIT 0, pin, 0, tmo
  JMP to, rxto
  MOV isr, t
  PUSH other
  SET t, 0
  MOV osr, osr delay=23
rb: IN pins, 1
  JMP pin, one
  JMP always, rj delay=2
one: MOV x, t
  ADD x, 1
  MOV t, x
rj: OUT null, 1
  JMP !osre, rb delay=13
  IN pins, 1
  MOV x, t
  IN x, 1
  PUSH other
  JMP always, main
rxto: SET x, 0
  MOV isr, ~x
  PUSH other
  JMP always, main
