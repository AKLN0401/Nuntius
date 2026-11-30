; IrDA SIR receiver, 115 385 baud (IrDA Serial Infrared Physical Layer 1.4, SIR). Setup as in scn_irda_rx: engine 0 DIV 20,
; SHIFTCFG 0x4800 (ISR shifts right, autopush at 8 bits); INSEL 0 = ui_in[3], the active-low receiver output. Each bit cell is 26 ticks.
; After the falling edge of the start pulse the program waits 27 ticks, which places the first sample 40 clocks into where the pulse of
; data bit 0 would be, then samples every 26 ticks: one sample per cell. A pulse reads 0, so the data comes out
; as sent. The ISR autopushes each byte.
  ; Start pulse (falling edge of the receiver output).
idle: WAIT 0, pin, 0
  SET x, 7 delay=26
  ; Eight data bits, one per cell.
bit: IN pins, 1 delay=24
  JMP x--, bit
  JMP always, idle
