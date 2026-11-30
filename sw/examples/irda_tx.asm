; IrDA SIR transmitter, 115 385 baud (IrDA Serial Infrared Physical Layer 1.4, SIR). Setup as in scn_irda_tx: engine 0 DIV 20
; (20 clocks per tick; a bit cell is 26 ticks, 520 clocks), SHIFTCFG 0; logical pin 0 owns uo_out[0], the LED drive, idle low.
; Words from the TX FIFO are bytes sent 8N1, LSB first. Each 0 bit, the start bit included, is a high pulse of 5 ticks (100 clocks, 1.67 us,
; 3/16 of the cell) starting 3 ticks into the cell; a 1 bit is no pulse.
  ; LED off.
  SET pins, 0
  ; Start bit (a 0): pulse 3 ticks into the cell.
next: PULL
  SET x, 7
  SET pins, 1 delay=4
  SET pins, 0 delay=18
  ; Data bit: a 0 gives a pulse, a 1 stays dark.
bit: OUT y, 1
  JMP !y, zero
  SET pins, 0 delay=22
  JMP x--, bit
  JMP always, stop
zero: SET pins, 1 delay=4
  SET pins, 0 delay=17
  JMP x--, bit
  JMP always, stop
  ; Stop bit (a 1) and the rest of the cell.
stop: SET pins, 0 delay=23
  JMP always, next
