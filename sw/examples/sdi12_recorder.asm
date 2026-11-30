; SDI-12 v1.4 data recorder, engine 1 (physical layer: sdi12_phy.asm on engine 0). Setup as in scn_recorder: DIV 1, SHIFTCFG 0x2020
; (OSR and ISR shift left). The host pushes two words per command to this engine's TX FIFO: the attempt count (9, or 10 to skip the break of
; the first attempt) and the command word, characters as bytes (c << 1) | last with the first at bit 0, at most four, e.g. "0M!".
; A command is sent as: break 12.4 ms of spacing, 8.8 ms of marking, the characters; then the engine waits 17.0 ms for the start of the response.
; No response: wait 43 ms more and send the command again without a break (60 ms after the command). Invalid response (parity or framing error,
; wrong address, 8.75 ms of marking inside it): wait until it has ended, 20 ms more, retry. Attempt counts 9, 6 and 3 start with a break, so a
; command is sent up to nine times, in three sequences of three (section 7.2). The third attempt of a sequence starts about 160 ms after the break.
; The engine pushes to the RX FIFO every response character as it arrives, 0x200 after each failed attempt, and 0x100 | attempts left when a
; response of valid characters ending in <LF> has arrived, or 0x300 after nine failed attempts. T holds the attempt count, Y the address.
start: PULL
  MOV t, osr
  SET x, 3
  MOV isr, x
  PUSH other
  PULL
  MOV isr, osr
  PUSH other
  OUT null, 24
  OUT x, 7
  MOV y, x
att: MOV x, t
  ADD x, -10
  JMP !x, nob
  MOV x, t
  ADD x, -9
  JMP !x, brk
  MOV x, t
  ADD x, -6
  JMP !x, brk
  MOV x, t
  ADD x, -3
  JMP !x, brk
  JMP always, send
nob: SET x, 9
  MOV t, x
  JMP always, send
brk: SET x, 293
  MOV isr, x
  SET x, 6
  IN x, 8
  PUSH other
  SET x, 199
  MOV isr, x
  SET x, 8
  IN x, 8
  PUSH other
send: SET x, 39
  MOV isr, x
  PUSH other
  SET x, 408
  MOV isr, x
  SET x, 64
  IN x, 8
  PUSH other
  PULL
  MOV x, osr
  ADD x, 1
  JMP !x, noresp
  PULL
  OUT x, 2
  ADD x, -1
  JMP !x, ok1
  JMP always, drain
ok1: OUT null, 1
  OUT x, 7
  JMP x!=y, drain
  MOV isr, x
  PUSH
more: SET x, 210
  MOV isr, x
  SET x, 64
  IN x, 8
  PUSH other
  PULL
  MOV x, osr
  ADD x, 1
  JMP !x, cut
  PULL
  OUT x, 2
  ADD x, -1
  JMP !x, ok2
  JMP always, drain
ok2: OUT null, 1
  OUT x, 7
  MOV isr, x
  PUSH
  ADD x, -10
  JMP !x, done
  JMP always, more
done: MOV x, t
  ADD x, 256
  MOV isr, x
  PUSH
  JMP always, start
drain: SET x, 210
  MOV isr, x
  SET x, 64
  IN x, 8
  PUSH other
  PULL
  MOV x, osr
  ADD x, 1
  JMP !x, cut
  PULL
  JMP always, drain
cut: SET x, 480
  MOV isr, x
  SET x, 13
  IN x, 8
  PUSH other
  JMP always, fail
noresp: SET x, 1032
  MOV isr, x
  SET x, 13
  IN x, 8
  PUSH other
fail: SET x, 512
  MOV isr, x
  PUSH
  MOV x, t
  ADD x, -1
  MOV t, x
  JMP !x, giveup
  JMP always, att
giveup: SET x, 768
  MOV isr, x
  PUSH
  JMP always, start
