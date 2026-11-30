; Microchip UNI/O master, 11AA010 class (sw/protocols_unio.py, unio_prog; device behaviour as recalled, datasheet not read).
; Setup as in scn_unio: engine 0 DIV 40 (bit period 40 us; DIV 10 to 100 gives 10 us to 100 us), SHIFTCFG 0x6060 (OSR and ISR shift left, autopull and
; autopush at 32 bits). Logical pin 0 owns uio[0] (pad 7) with output value 0, so pindirs bit 0 = 1 pulls the line low (open drain); logical input 0 is the same pad.
; One loop is one half bit (30 ticks): OUT takes the next output-enable bit from the OSR, IN samples the line mid-slot. Each FIFO word is 32 slots,
; first slot in bit 31; every 32 samples are pushed, first sample in bit 31. The host builds the Manchester slots and decodes the samples.
  SET pins, 0
  SET pindirs, 0
L2: OUT pindirs, 1 delay=13
  IN pins, 1
  JMP always, L2 delay=14

