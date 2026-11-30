; 1-Wire READ ROM master. Setup as in scn_onewire_read_rom: lane 0 with LCT table lct.nrz() RX,
; P = 3900 clocks, sample 600 clocks after a hard sync on the falling edge, CRC unit 0x31 width 8; engine DIV 60
; (one tick is 1 us), SHIFTCFG 0x2000; lane attached to the RX FIFO. Open-drain line on uio[0] with a pull-up.
; READ ROM master. DIV = 60 makes one engine tick 1 us. The first FIFO word is the ROM command. Reset
; pulse (481 us), presence sample 69 us after release (pushed: 0 = a device answered), the command
; byte least significant bit first, then 64 read slots (6 us low, release, 69 us per slot). The lane
; receives the slots: a hard sync on each falling edge and a sample 10 us later, the CRC unit checks
; the ROM code (its register is 0 for a good code), and attach pushes the two ROM words. The CRC
; register is pushed last.
  SET pindirs, 0
  PULL
  SET pindirs, 1
  SET x, 14
rl: JMP x--, rl delay=31
  SET pindirs, 0
  SET x, 0 delay=31
  SET x, 0 delay=31
  SET x, 0 delay=3
  IN pins, 1
  PUSH
  JMP pin, end
  SET x, 12
rec: JMP x--, rec delay=31
  SET y, 7
wb: OUT x, 1
  JMP !x, w0
  SET pindirs, 1 delay=5
  SET pindirs, 0 delay=31
  SET x, 0 delay=29
  JMP y--, wb
  JMP always, wdone
w0: SET pindirs, 1 delay=31
  SET x, 0 delay=29
  SET pindirs, 0 delay=5
  JMP y--, wb
wdone: LANE clrcrc
  LANE crcon
  SET y, 62
  LANE rx
rs: SET pindirs, 1 delay=5
  SET pindirs, 0 delay=31
  SET x, 0 delay=29
  JMP y--, rs
  SET pindirs, 1 delay=5
  SET pindirs, 0 delay=31
  LANE disable
  MOV isr, crc
  PUSH
end: JMP always, end
