; SD card native bus mode host, CMD line (sw/trial/sdcard_sd.py). Setup as in scn_sdcard_sd: engine 0 DIV 3, SHIFTCFG 0x6020 (OSR and ISR shift left, ISR
; autopush at 32). Logical outputs: pin 0 CLK (uo_out[0]), pin 1 CMD (uio[0], enabled by pindirs bit 1); logical input 0 is CMD (INSEL pad 5). 65 ticks per
; bit: 307.7 kHz. After 80 idle clocks, per command three TX words: header (0 no response, 46 short, 134 long), command bits 47:16, command bits 15:0.
; The response bits after the start bit are pushed 32 per word, the remainder last; 0xFFFFFFFF is pushed when no start bit comes within 72 clocks.
  SET pindirs, 1
  SET pins, 2
  SET y, 79
L3: SET pins, 3 delay=30
  SET pins, 2 delay=30
  JMP y--, L3
L6: PULL
  OUT x, 32
  PULL
  SET pindirs, 3
L10: OUT y, 1
  JMP !y, L16
  SET pins, 2 delay=30
  SET pins, 3 delay=29
  JMP !osre, L10
  JMP always, L19
L16: SET pins, 0 delay=30
  SET pins, 1 delay=29
  JMP !osre, L10
L19: SET pins, 2 delay=30
  PULL
  OUT null, 16
L22: OUT y, 1
  JMP !y, L28
  SET pins, 2 delay=30
  SET pins, 3 delay=29
  JMP !osre, L22
  JMP always, L31
L28: SET pins, 0 delay=30
  SET pins, 1 delay=29
  JMP !osre, L22
L31: SET pins, 2 delay=30
  SET pindirs, 1
  JMP !x, L48
  SET y, 71
L35: SET pins, 2 delay=30
  SET pins, 3 delay=29
  JMP pin, L44
L38: SET pins, 2 delay=30
  SET pins, 3 delay=28
  IN pins, 1
  JMP x--, L38
  PUSH
  JMP always, L48
L44: JMP y--, L35
  SET y, 0
  MOV isr, ~y
  PUSH
L48: SET y, 15
L49: SET pins, 3 delay=30
  SET pins, 2 delay=30
  JMP y--, L49
  JMP always, L6
