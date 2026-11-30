; SWD master. Setup as in scn_swd: DIV 5; SWDIO on uio[0].
; Commands from the TX FIFO: a header (bits 4:0 = clocks - 1, bit 5 = read, bit 6 = push the sampled
; bits after a read), then for a write one word of bits LSB first. Logical outputs: 0 SWDIO, 1 SWCLK;
; pindirs bit 0 is the SWDIO output enable; logical input 0 is SWDIO. SWCLK idles low; a read samples
; SWDIO before the rising edge.
  SET pins, 0
  SET pindirs, 0
cmd: PULL
  OUT x, 5
  OUT y, 1
  JMP !y, wcmd
  OUT y, 1
  MOV t, y
  SET y, 0
  MOV isr, y
  SET pindirs, 0
rbit: IN pins, 1 delay=4
  SET pins, 2 delay=4
  SET pins, 0
  JMP x--, rbit
  MOV y, t
  JMP !y, cmd
  PUSH
  JMP always, cmd
wcmd: OUT null, 1
  OUT null, 25
  SET pindirs, 1
wbit: PULL ifempty
  OUT y, 1
  MOV pins, y delay=2
  ADD y, 2
  MOV pins, y delay=2
  ADD y, -2
  MOV pins, y
  JMP x--, wbit
  JMP always, cmd
