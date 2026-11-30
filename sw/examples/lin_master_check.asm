; LIN 2.x master, engine 1: checksum check (LIN 2.2A chapter 2, enhanced checksum). Setup as in scn_lin_master: DIV 1, SHIFTCFG 0.
; Receives from engine 0 (lin_master.asm) the protected identifier, the n_data = 4 data bytes and the received checksum, each in bits 31:24
; of a word. Every word is pushed to the host, then the sum of all words with end-around carry is compared with 0xFF: the program
; pushes 1 for a valid checksum and 0 otherwise.
frame: SET x, 0
  SET t, 5
  ; t counts the words left; x is the running sum.
word: PULL
  MOV isr, osr
  PUSH
  ; x += byte, one count at a time.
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
  ; Valid when the sum is 255.
done: ADD x, -255
  JMP !x, ok
  SET x, 0
  JMP always, report
ok: SET x, 1
  ; Push the verdict.
report: MOV isr, x
  PUSH
  JMP always, frame
