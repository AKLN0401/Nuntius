; SENT receiver, 3 us tick (SAE J2716). Setup as in scn_sent_rx: lane 0 as in sent_tx.asm (NRZ table, CRC unit polynomial 0x0D width 4,
; LSR threshold 28 MSB first); engine 0 DIV 180 (one tick per SENT tick), SHIFTCFG 0x2020; INSEL 0 = ui_in[3].
; After a rising edge the firmware waits for the next falling edge with a timeout counter in T: T then holds 15 - n for a pulse of 12 + n ticks, so the
; nibble is the complement of the low four bits of T. A high time that outlasts T twice (about 47 ticks) is the synchronization pulse; a bad
; pulse restarts the hunt. After the synchronization pulse it reads eight pulses (status, six data nibbles, checksum), pushes the frame word
; (status in bits 31:28, data in 27:4), then recomputes the CRC-4 with the lane and pushes 1 if it matches the received checksum nibble and 0 if not.
  ; Lane in transmit mode only for the CRC unit.
  LANE crcon
  LANE tx
  ; Hunt: rising edge, then time the high phase against the sync pulse length.
hunt: WAIT 1, pin, 0
  SET t, 20
  WAIT 0, pin, 0, tmo
  JMP to, long
  JMP always, hunt
long: SET t, 25
  WAIT 0, pin, 0, tmo
  JMP to, sync
  JMP always, hunt
  ; Synchronization pulse seen: wait for its falling edge, then read y + 1 = 8 nibbles.
sync: WAIT 0, pin, 0
  SET y, 7
  ; One pulse: wait for the rising edge, time the high phase; a timeout means a bad pulse.
nib: WAIT 1, pin, 0
  SET t, 20
  WAIT 0, pin, 0, tmo
  JMP to, hunt
  MOV x, ~t
  IN x, 4
  JMP y--, nib
  ; Frame word to the host.
  MOV osr, isr
  PUSH
  OUT null, 4
  OUT y, 24
  OUT x, 4
  IN null, 32
  IN y, 24
  IN null, 8
  ; CRC over status and data with seed 5 and a zero nibble, then compare with the received checksum.
  SET y, 5
  MOV crc, y
  MOV lsr, isr
  WAIT 1, lane, lsr_empty
  MOV y, crc
  JMP x!=y, bad
  SET x, 1
  JMP always, res
bad: SET x, 0
res: MOV isr, x
  PUSH
  JMP always, hunt
