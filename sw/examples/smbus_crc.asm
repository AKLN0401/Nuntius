; SMBus block read with packet error code (PEC), engine 1: the transaction sequence and the CRC-8 check (SMBus 2.0 sections 5.2 and
; 5.5.5, block read with PEC; polynomial x^8 + x^2 + x + 1). Setup as in scn_smbus_block_read: DIV 1, SHIFTCFG 0x2020 (OSR and ISR shift left).
; Lane 1 with the LCT table lct.nrz() as transmit table, P = 1, LSR threshold 8 MSB first, CRC unit polynomial 0x07 width 8, enabled for
; CRC only (no pad output). Engine 0 runs smbus_i2c.asm and receives this engine's commands through its TX FIFO; its replies arrive in
; this engine's TX FIFO. The target is 0x0B, the command 0x20.
; Every byte of the message (address + W, command, address + R, count, data, PEC) is fed through the CRC unit, so the CRC register is 0
; when the PEC is right. The engine pushes each data byte (bits 31:24), then the status: 1 PEC good, 0 PEC bad, 2 not acknowledged.
  ; CRC unit: clear, on; the lane in transmit mode takes bytes from the LSR.
  LANE clrcrc
  LANE crcon
  LANE tx
  ; START, then SEND address 0x0B << 1 (write) and check its ACK.
  IN null, 32
  PUSH other
  SET x, 2
  IN x, 2
  IN null, 1
  SET x, 22
  IN x, 8
  IN null, 21
  PUSH other
  ; Reply word: ACK bit; nonzero (NACK) goes to nack.
  PULL
  MOV x, osr
  JMP !x, ok_w
  JMP always, nack
  ; Feed the sent byte to the CRC unit through the LSR.
ok_w: SET x, 22
  IN x, 8
  IN null, 24
  MOV lsr, isr
  WAIT 1, lane, lsr_empty
  ; SEND command 0x20.
  SET x, 2
  IN x, 2
  IN null, 1
  SET x, 32
  IN x, 8
  IN null, 21
  PUSH other
  PULL
  MOV x, osr
  JMP !x, ok_cmd
  JMP always, nack
ok_cmd: SET x, 32
  IN x, 8
  IN null, 24
  MOV lsr, isr
  WAIT 1, lane, lsr_empty
  ; Repeated START, then SEND address 0x0B << 1 | 1 (read).
  IN null, 32
  PUSH other
  SET x, 2
  IN x, 2
  IN null, 1
  SET x, 23
  IN x, 8
  IN null, 21
  PUSH other
  PULL
  MOV x, osr
  JMP !x, ok_r
  JMP always, nack
ok_r: SET x, 23
  IN x, 8
  IN null, 24
  MOV lsr, isr
  WAIT 1, lane, lsr_empty
  ; RECV the byte count with ACK; it is also CRC input.
  SET x, 3
  IN x, 2
  SET x, 1
  IN x, 1
  IN null, 29
  PUSH other
  PULL
  MOV lsr, osr
  WAIT 1, lane, lsr_empty
  ; y = count - 1; the loop below receives count data bytes with ACK.
  OUT y, 8
  ADD y, -1
  ; RECV one data byte, feed the CRC unit, push it to the host.
data: SET x, 3
  IN x, 2
  SET x, 1
  IN x, 1
  IN null, 29
  PUSH other
  PULL
  MOV lsr, osr
  WAIT 1, lane, lsr_empty
  MOV isr, osr
  PUSH
  JMP y--, data
  ; RECV the PEC with NACK (last byte) and feed it to the CRC unit.
  SET x, 3
  IN x, 2
  SET x, 0
  IN x, 1
  IN null, 29
  PUSH other
  PULL
  MOV lsr, osr
  WAIT 1, lane, lsr_empty
  ; STOP.
  SET x, 1
  IN x, 2
  IN null, 30
  PUSH other
  ; CRC register 0 means the PEC matched.
  MOV x, crc
  JMP !x, good
  SET x, 0
  JMP always, report
good: SET x, 1
  JMP always, report
  ; Not acknowledged: STOP and report 2.
nack: SET x, 1
  IN x, 2
  IN null, 30
  PUSH other
  SET x, 2
  ; Push the status.
report: MOV isr, x
  PUSH
end: JMP always, end
