; MIL-STD-1553B remote terminal message logic and transmit (sw/protocols_1553.py, rt_asm). Engine 1, lane 1, RT address 7.
; Pads and lane 1 as m1553_bc.asm. Engine: DIV 1, SHIFTCFG 0x2030. Receives tokens from engine 0 (m1553_rt_rx.asm).
; 1553 remote terminal, engine 1: message logic and transmit. Tokens from engine 0 arrive in this engine's TX FIFO:
; bit 31 end of message, bits 22:17 A = kind (2) | lane state (3) | parity (1), bits 16:1 data, bit 0 parity bit.
; Valid command token A = 7, valid data token A = 23. T = data words still expected; CRC register = mode
; (0 receive, 1 broadcast receive, 2 transmit, 3 ignored, 4 error, 5 word count error). Every token is also pushed
; to the host's RX FIFO, then a summary word at the end of the message. Lane 1 as in the bus controller.
  SET pindirs, 3
  SET pins, 0
  LANE state, 0
  LANE clrevent
  LANE tx
top:
  PULL
  MOV isr, osr
  PUSH noblock
  OUT x, 1
  JMP !x, cw
  JMP always, top
cw:
  OUT null, 8
  OUT y, 6
  ADD y, -7
  JMP !y, cok
  JMP always, ignore
cok:
  OUT y, 5
  ADD y, -7
  JMP !y, mine
  ADD y, -24
  JMP !y, bc
  JMP always, ignore
mine:
  OUT x, 1
  JMP !x, mrx
  SET x, 2
  MOV crc, x
  SET t, 0
  JMP always, tokens
mrx:
  OUT null, 5
  OUT x, 5
  JMP !x, c32
  JMP always, setn
c32:
  SET x, 32
setn:
  MOV t, x
  SET x, 0
  MOV crc, x
  JMP always, tokens
bc:
  OUT x, 1
  JMP !x, brx
  JMP always, ignore
brx:
  OUT null, 5
  OUT x, 5
  JMP !x, c32b
  JMP always, setnb
c32b:
  SET x, 32
setnb:
  MOV t, x
  SET x, 1
  MOV crc, x
  JMP always, tokens
ignore:
  SET x, 3
  MOV crc, x
  SET t, 0
tokens:
  PULL
  MOV isr, osr
  PUSH noblock
  OUT x, 1
  JMP !x, tw
  JMP always, endmsg
tw:
  OUT null, 8
  OUT y, 6
  ADD y, -23
  JMP !y, tgood
  MOV x, crc
  ADD x, -3
  JMP !x, tokens
  ADD x, -1
  JMP !x, tokens
  SET x, 4
  MOV crc, x
  JMP always, tokens
tgood:
  MOV x, crc
  JMP !x, dec
  ADD x, -1
  JMP !x, dec
  ADD x, -1
  JMP !x, extra
  JMP always, tokens
dec:
  MOV x, t
  JMP !x, extra
  ADD x, -1
  MOV t, x
  JMP always, tokens
extra:
  SET x, 4
  MOV crc, x
  JMP always, tokens
endmsg:
  MOV x, crc
  JMP !x, e_rx
  ADD x, -1
  JMP !x, e_bc
  ADD x, -1
  JMP !x, resp_tx
  JMP always, e_none
e_rx:
  MOV x, t
  JMP !x, resp_ack
  JMP always, e_count
e_bc:
  MOV x, t
  JMP !x, e_none
e_count:
  SET x, 5
  MOV crc, x
e_none:
  SET x, 1
  IN x, 1
  IN null, 14
  IN null, 1
  MOV x, crc
  IN x, 8
  MOV x, t
  IN x, 8
  PUSH noblock
  JMP always, top
resp_ack:
  SET x, 1
  IN x, 1
  IN null, 14
  SET x, 1
  IN x, 1
  MOV x, crc
  IN x, 8
  MOV x, t
  IN x, 8
  PUSH noblock
  IRQ set, 1
  SET x, 52736
  IN x, 16
  SET x, 0
  IN x, 16
  MOV osr, isr
  JMP always, pad
resp_tx:
  SET x, 1
  IN x, 1
  IN null, 14
  SET x, 1
  IN x, 1
  MOV x, crc
  IN x, 8
  MOV x, t
  IN x, 8
  PUSH noblock
  IRQ set, 2
  IRQ set, 1
  SET x, 19968
  IN x, 16
  SET x, 0
  IN x, 16
  MOV osr, isr

pad:
  SET x, 223
padl:
  JMP x--, padl
  JMP always, enc
word:
  PULL
enc:
  OUT x, 1
  MOV t, x
  OUT y, 1
  MOV crc, osr
  JMP !y, dsync
  SET x, 0x38
  JMP always, syncgo
dsync:
  SET x, 0x07
syncgo:
  IN x, 6
  OUT x, 1
  IN x, 1
  MOV x, ~x
  IN x, 1
  OUT x, 1
  IN x, 1
  MOV x, ~x
  IN x, 1
  OUT x, 1
  IN x, 1
  MOV x, ~x
  IN x, 1
  OUT x, 1
  IN x, 1
  MOV x, ~x
  IN x, 1
  OUT x, 1
  IN x, 1
  MOV x, ~x
  IN x, 1
  OUT x, 1
  IN x, 1
  MOV x, ~x
  IN x, 1
  OUT x, 1
  IN x, 1
  MOV x, ~x
  IN x, 1
  IN null, 12
  WAIT 1, lane, lsr_empty
  MOV lsr, isr
  MOV osr, crc
  SET y, 0
count:
  OUT x, 1
  JMP !x, skip
  ADD y, 1
skip:
  JMP !osre, count
  MOV osr, crc
  OUT null, 7
  OUT x, 1
  IN x, 1
  MOV x, ~x
  IN x, 1
  OUT x, 1
  IN x, 1
  MOV x, ~x
  IN x, 1
  OUT x, 1
  IN x, 1
  MOV x, ~x
  IN x, 1
  OUT x, 1
  IN x, 1
  MOV x, ~x
  IN x, 1
  OUT x, 1
  IN x, 1
  MOV x, ~x
  IN x, 1
  OUT x, 1
  IN x, 1
  MOV x, ~x
  IN x, 1
  OUT x, 1
  IN x, 1
  MOV x, ~x
  IN x, 1
  OUT x, 1
  IN x, 1
  MOV x, ~x
  IN x, 1
  OUT x, 1
  IN x, 1
  MOV x, ~x
  IN x, 1
  MOV x, ~y
  IN x, 1
  IN y, 1
  IN null, 12
  WAIT 1, lane, lsr_empty
  MOV lsr, isr
  MOV x, t
  JMP !x, word
  WAIT 1, lane, event
  LANE clrevent
  IRQ clear, 1
  IRQ clear, 2
  JMP always, top
