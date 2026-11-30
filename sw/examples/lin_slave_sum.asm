; LIN 2.x slave, engine 1: checksum generator (LIN 2.2A chapter 2, enhanced checksum). Setup as in scn_lin_slave: DIV 1, SHIFTCFG 0.
; Receives from engine 0 (lin_slave.asm) the protected identifier and the n_data = 4 data bytes, each in bits 31:24 of a word, adds them with
; end-around carry, and pushes the inverted sum as the checksum byte to engine 0's TX FIFO.
frame: SET x, 0
  SET t, 4
  ; t counts the words left; x is the running sum.
word: PULL
  OUT null, 24
  OUT y, 8
add: JMP y--, add_one
  JMP always, fold
add_one: ADD x, 1
  JMP always, add
  ; Fold the carry out of bit 7 back into the sum.
fold: MOV osr, x
  OUT y, 8
  OUT x, 1
  JMP !x, folded
  ADD y, 1
folded: MOV x, y
  MOV y, t
  JMP y--, more
  JMP always, done
more: MOV t, y
  JMP always, word
  ; Checksum = inverted sum, in bits 31:24.
done: MOV x, ~x
  IN x, 8
  PUSH other
  JMP always, frame
