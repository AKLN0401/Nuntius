; SPI target, mode 3 (Motorola SPI Block Guide V04.01), MSB first. Setup as in scn_spi_target(mode=3): engine 0, DIV 1,
; SHIFTCFG 0x2000 (ISR shifts left, OSR shifts right). Inputs: logical 0 = MOSI on ui_in[3], 1 = SCK on ui_in[4],
; 2 = CS_n on ui_in[5] (INSEL 0, 1, 2). Output: logical 0 = MISO on uio[0] (pad 7 owned by engine 0); the engine drives
; it only while CS_n is low. Tested with SCK half periods of 24 and 10 clocks (1.25 MHz at 24).
; Transactions: command 0x03 and an address byte read a register (0 = 0x5A, 1 = 0xC3, 2 = scratch, others read 0);
; command 0x02, address 2 and a data byte write the scratch register, kept in T. An unknown command or a
; transaction that CS_n ends early is ignored until CS_n rises: every wait on SCK also leaves for abort when CS_n goes high.
; The bit loops are written out: a byte shifts into the ISR on the rising edge of SCK; MISO changes on the falling edge.
  ; Release MISO.
  SET pindirs, 0
  SET pins, 0
  SET t, 0
  ; Wait for CS_n low, then drive MISO.
idle: WAIT 0, pin, 2
  SET pindirs, 1
  SET x, 6
  ; Command byte.
cmd_lo: JMP pin, abort pin=2
  JMP pin, cmd_lo pin=1
cmd_hi: JMP pin, abort pin=2
  JMP pin, cmd_in pin=1
  JMP always, cmd_hi
cmd_in: IN pins, 1
  JMP x--, cmd_lo
cmd_lo7: JMP pin, abort pin=2
  JMP pin, cmd_lo7 pin=1
cmd_hi7: JMP pin, abort pin=2
  JMP pin, cmd_in7 pin=1
  JMP always, cmd_hi7
cmd_in7: IN pins, 1
  ; Command 3 reads, 2 writes; anything else waits for CS_n high and aborts.
  MOV osr, isr
  OUT x, 8
  ADD x, -3
  JMP !x, read
  ADD x, 1
  JMP !x, write
  WAIT 1, pin, 2
  JMP always, abort
  ; Write: address byte, then data byte; only address 2 is stored.
write: SET x, 6
wa_lo: JMP pin, abort pin=2
  JMP pin, wa_lo pin=1
wa_hi: JMP pin, abort pin=2
  JMP pin, wa_in pin=1
  JMP always, wa_hi
wa_in: IN pins, 1
  JMP x--, wa_lo
wa_lo7: JMP pin, abort pin=2
  JMP pin, wa_lo7 pin=1
wa_hi7: JMP pin, abort pin=2
  JMP pin, wa_in7 pin=1
  JMP always, wa_hi7
wa_in7: IN pins, 1
  MOV osr, isr
  OUT y, 8
  SET x, 6
wd_lo: JMP pin, abort pin=2
  JMP pin, wd_lo pin=1
wd_hi: JMP pin, abort pin=2
  JMP pin, wd_in pin=1
  JMP always, wd_hi
wd_in: IN pins, 1
  JMP x--, wd_lo
wd_lo7: JMP pin, abort pin=2
  JMP pin, wd_lo7 pin=1
wd_hi7: JMP pin, abort pin=2
  JMP pin, wd_in7 pin=1
  JMP always, wd_hi7
wd_in7: IN pins, 1
  ; Address check: only register 2 is writable.
  ADD y, -2
  JMP !y, store
  WAIT 1, pin, 2
  JMP always, abort
  ; Store the data byte in T.
store: MOV osr, isr
  OUT x, 8
  MOV t, x
  WAIT 1, pin, 2
  JMP always, abort
  ; Read: address byte, then pick the register value.
read: SET x, 6
ra_lo: JMP pin, abort pin=2
  JMP pin, ra_lo pin=1
ra_hi: JMP pin, abort pin=2
  JMP pin, ra_in pin=1
  JMP always, ra_hi
ra_in: IN pins, 1
  JMP x--, ra_lo
ra_lo7: JMP pin, abort pin=2
  JMP pin, ra_lo7 pin=1
ra_hi7: JMP pin, abort pin=2
  JMP pin, ra_in7 pin=1
  JMP always, ra_hi7
ra_in7: IN pins, 1
  ; Registers 0 and 1 are constants, 2 is T, others read 0.
  MOV osr, isr
  OUT x, 8
  JMP !x, r0
  ADD x, -1
  JMP !x, r1
  ADD x, -1
  JMP !x, r2
  SET x, 0
  JMP always, send
r0: SET x, 90
  JMP always, send
r1: SET x, 195
  JMP always, send
r2: MOV x, t
  ; Reverse the value into the OSR so OUT sends the MSB first.
send: MOV osr, ::x
  OUT null, 24
  SET x, 7
  ; Send: the bit changes after SCK falls and is held while SCK is high.
tx: JMP pin, abort pin=2
  JMP pin, tx pin=1
  OUT pins, 1
tx_hi: JMP pin, abort pin=2
  JMP pin, tx_next pin=1
  JMP always, tx_hi
tx_next: JMP !x, fin
  ADD x, -1
  JMP always, tx
  ; Wait for CS_n high.
fin: WAIT 1, pin, 2
  ; Release MISO and return to idle.
abort: SET pindirs, 0
  SET pins, 0
  JMP always, idle
