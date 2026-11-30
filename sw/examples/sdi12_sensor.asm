; SDI-12 v1.4 sensor with address 0, engine 1 (physical layer: sdi12_phy.asm on engine 0). Setup as in scn_sensor: DIV 1, SHIFTCFG 0x2020,
; lane 1 as a CRC unit (nrz table, P = 1, LSR threshold 8 LSB first, polynomial 0x8005, width 16; its pins are unowned).
; Sleeps until spacing of at least 10 ms (a break) followed by 7.83 ms of marking, then reads the address and the letters of the command.
; Answers "0!", "0I!", "0M!", "0MC!", "0D0!" (and the address ? for any of them); another address puts it back to sleep; a parity or
; framing error is ignored and the sensor stays awake for 100 ms. A response is 8.5 ms of marking, the address, the body, three CRC characters
; if the last measurement was MC and the command is D0, <CR><LF>. The M response is 0001 (0 s, one value).
; Host interface: before the I and D0 responses the engine pushes 0x401 or 0x402 to the RX FIFO; the host then pushes the words of the body
; (the identification string after the address, or the values), first character in bits 31:24, ended by a zero byte, padded to words.
; The CRC unit is fed each response character from the address on (8 bits, the top one zero); the CRC characters come from MOV osr, ::crc.
  LANE tx
  LANE crcon
  SET t, 0
sleep: SET x, 240
  MOV isr, x
  SET x, 17
  IN x, 8
  PUSH other
  PULL
  MOV x, osr
  JMP !x, sleep
  SET x, 188
  MOV isr, x
  SET x, 29
  IN x, 8
  PUSH other
  PULL
  MOV x, osr
  JMP !x, sleep
cmd: SET x, 2400
  MOV isr, x
  SET x, 64
  IN x, 8
  PUSH other
  PULL
  MOV x, osr
  ADD x, 1
  JMP !x, sleep
  PULL
  OUT x, 2
  ADD x, -1
  JMP !x, c1
  JMP always, drain
c1: OUT null, 1
  OUT x, 7
  ADD x, -48
  JMP !x, mine
  ADD x, -15
  JMP !x, mine
  JMP always, sleep
mine: SET y, 0
chr: SET x, 56
  MOV isr, x
  SET x, 64
  IN x, 8
  PUSH other
  PULL
  MOV x, osr
  ADD x, 1
  JMP !x, cmd
  PULL
  OUT x, 2
  ADD x, -1
  JMP !x, c2
  JMP always, drain
c2: OUT null, 1
  OUT x, 7
  ADD x, -33
  JMP !x, term
  ADD x, 33
  MOV isr, y
  IN x, 8
  MOV y, isr
  JMP always, chr
drain: SET x, 56
  MOV isr, x
  SET x, 64
  IN x, 8
  PUSH other
  PULL
  MOV x, osr
  ADD x, 1
  JMP !x, cmd
  PULL
  JMP always, drain
term: MOV x, y
  JMP !x, k_ack
  MOV x, y
  ADD x, -73
  JMP !x, k_id
  MOV x, y
  ADD x, -77
  JMP !x, k_m
  MOV x, y
  ADD x, -19779
  JMP !x, k_mc
  MOV x, y
  ADD x, -17456
  JMP !x, k_d0
  JMP always, cmd
k_ack: SET y, 0
  JMP always, resp
k_id: SET x, 1025
  MOV isr, x
  PUSH
  SET y, 1
  JMP always, resp
k_m: SET t, 0
  SET y, 2
  JMP always, resp
k_mc: SET t, 1
  SET y, 2
  JMP always, resp
k_d0: SET x, 1026
  MOV isr, x
  PUSH
  SET y, 3
resp: SET x, 190
  MOV isr, x
  SET x, 8
  IN x, 8
  PUSH other
  LANE clrcrc
  SET x, 48
  MOV lsr, x
  WAIT 1, lane, lsr_empty
  MOV isr, x
  SET x, 37
  IN x, 9
  PUSH other
  JMP !y, crlf
  ADD y, -1
  JMP !y, body
  ADD y, -1
  JMP !y, meas
body: PULL
bl: OUT x, 8
  JMP !x, bend
  MOV lsr, x
  WAIT 1, lane, lsr_empty
  MOV isr, x
  SET x, 37
  IN x, 9
  PUSH other
  JMP !osre, bl
  JMP always, body
bend: MOV x, t
  JMP !x, crlf
  MOV x, y
  JMP !x, crlf
  MOV osr, ::crc
  OUT x, 4
  ADD x, 64
  MOV isr, x
  SET x, 37
  IN x, 9
  PUSH other
  SET y, 1
cl: OUT x, 6
  ADD x, 64
  MOV isr, x
  SET x, 37
  IN x, 9
  PUSH other
  JMP y--, cl
  JMP always, crlf
meas: SET y, 2
zl: SET x, 48
  MOV lsr, x
  WAIT 1, lane, lsr_empty
  MOV isr, x
  SET x, 37
  IN x, 9
  PUSH other
  JMP y--, zl
  SET x, 49
  MOV lsr, x
  WAIT 1, lane, lsr_empty
  MOV isr, x
  SET x, 37
  IN x, 9
  PUSH other
crlf: SET x, 13
  MOV isr, x
  SET x, 37
  IN x, 9
  PUSH other
  SET x, 10
  MOV isr, x
  SET x, 293
  IN x, 9
  PUSH other
  JMP always, cmd
