; DMX512-A transmitter, 250 kbit/s (ANSI E1.11-2008 section 8). Setup as in scn_dmx_tx: engine 0, DIV 60 (one tick per microsecond),
; SHIFTCFG 0; logical pin 0 (push-pull) owns uo_out[0]. Break 96 us (minimum 88 us), mark after break 12 us (minimum 8 us), 24 slots
; after the start code. Each packet takes 25 FIFO words (start code, then the slots), data in the low byte, sent LSB first as a 4 us
; start bit, eight data bits, and two stop bits. The break and mark times are immediate values here; the host re-assembles the
; file with other values to change them.
  ; Idle mark for 64 us, then the first break.
  SET pins, 1 delay=31
  SET pins, 1 delay=31
  JMP always, brk
  ; Mark after break: SET delay 8 plus the next two instructions make 12 us. y counts the slots after the start code.
mark_after_break: SET pins, 1 delay=8
  SET y, 24
  ; Slot: start bit low for 4 us.
slot: PULL
  SET x, 7
  SET pins, 0 delay=3
  ; Eight data bits, LSB first, 4 us each.
bit: OUT pins, 1 delay=2
  JMP x--, bit
  ; Two stop bits (8 us together with the fetch of the next slot).
  SET pins, 1 delay=4
  JMP y--, slot
  ; After the last slot the line stays high 2 us, then the break.
  SET t, 0 delay=1
  ; Break: line low for 1 + 1 + 93 + 1 = 96 us.
brk: SET pins, 0
  SET x, 92
brk_wait: JMP x--, brk_wait
  JMP always, mark_after_break
