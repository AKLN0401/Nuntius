; Microwire serial EEPROM master, 93LC46 x16 (sw/protocols_microwire.py, microwire_prog; device behaviour as recalled, datasheet not read).
; Setup as in scn_microwire: engine 0 DIV 1, SHIFTCFG 0x2020 (OSR and ISR shift left). Logical pins 0 DI, 1 SK, 2 CS on uo[2], uo[1], uo[0]; logical input 0 is DO on ui_in[3].
; SK has 30 clocks per phase (about 0.9 MHz). Commands arrive as TX FIFO words: a header (n - 1 in bits 31:27, kind in bits 26:25) and, for kinds 0 and 1,
; n command bits left aligned. Kind 0 sends the bits and drops CS; kind 1 (READ) also clocks 16 times sampling DO before each edge and pushes the 17 samples
; (dummy 0, then D15..D0); kind 2 raises CS, counts 61-clock loops until DO reads high, drops CS and pushes the count.
  SET pins, 0
L1: PULL
  OUT x, 5
  OUT y, 2
  JMP !y, L16
  JMP y--, L6
L6: JMP !y, L18
  SET pins, 4 delay=31
  SET x, 0
L9: JMP pin, L12
  ADD x, 1 delay=29
  JMP always, L9 delay=29
L12: SET pins, 0 delay=30
  MOV isr, x
  PUSH
  JMP always, L1
L16: SET t, 0
  JMP always, L19
L18: SET t, 1
L19: PULL
  SET pins, 4 delay=30
L21: OUT y, 1
  ADD y, 4
  MOV pins, y delay=29
  ADD y, 2
  MOV pins, y delay=29
  JMP x--, L21
  SET pins, 4 delay=29
  MOV y, t
  JMP !y, L39
  SET y, 0
  MOV isr, y
  SET x, 15
L33: IN pins, 1
  SET pins, 6 delay=29
  SET pins, 4 delay=29
  JMP x--, L33
  IN pins, 1
  PUSH
L39: SET pins, 0 delay=30
  JMP always, L1

