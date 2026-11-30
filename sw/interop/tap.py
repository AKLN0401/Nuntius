"""JTAG test access ports written from IEEE 1149.1, independent of the firmware and of protocols_bitbang.

Controller: 16 states (clause 6, Figure 6-1). Test logic acts on the rising edge of TCK in the current
state; TMS selects the next state at the same edge. TDO changes only on the falling edge of TCK, and only
in Shift-DR and Shift-IR (otherwise it is not driven; the model shows 0). The IR latches its shift
stage on the falling edge of TCK in Update-IR. The IR captures a value ending
in 01. Test-Logic-Reset selects IDCODE; every other instruction code selects BYPASS (1-bit register,
captures 0), and the all-ones code is BYPASS.
"""

STATES = ["TLR", "RTI", "SELDR", "CAPDR", "SHDR", "EX1DR", "PAUDR", "EX2DR", "UPDR",
          "SELIR", "CAPIR", "SHIR", "EX1IR", "PAUIR", "EX2IR", "UPIR"]

TMS_LOW = {
  "TLR": "RTI", "RTI": "RTI", "SELDR": "CAPDR", "CAPDR": "SHDR", "SHDR": "SHDR", "EX1DR": "PAUDR",
  "PAUDR": "PAUDR", "EX2DR": "SHDR", "UPDR": "RTI", "SELIR": "CAPIR", "CAPIR": "SHIR", "SHIR": "SHIR",
  "EX1IR": "PAUIR", "PAUIR": "PAUIR", "EX2IR": "SHIR", "UPIR": "RTI",
}
TMS_HIGH = {
  "TLR": "TLR", "RTI": "SELDR", "SELDR": "SELIR", "CAPDR": "EX1DR", "SHDR": "EX1DR", "EX1DR": "UPDR",
  "PAUDR": "EX2DR", "EX2DR": "UPDR", "UPDR": "SELDR", "SELIR": "TLR", "CAPIR": "EX1IR", "SHIR": "EX1IR",
  "EX1IR": "UPIR", "PAUIR": "EX2IR", "EX2IR": "UPIR", "UPIR": "SELDR",
}


def next_state(state, tms):
  return (TMS_HIGH if tms else TMS_LOW)[state]


class Tap:
  def __init__(self, ir_len, idcode, idcode_ir):
    assert idcode & 1, "IDCODE bit 0 must be 1 (1149.1 12.1.1)"
    self.ir_len, self.idcode, self.idcode_ir = ir_len, idcode, idcode_ir
    self.bypass_ir = (1 << ir_len) - 1
    self.state = "PAUDR"  # not TLR: only a reset sequence may reach it
    self.ir = self.bypass_ir
    self.ir_shift = 0
    self.dr_shift, self.dr_len = 0, 1
    self.tdo = 0

  def rising(self, tms, tdi):
    st = self.state
    if st == "CAPDR":
      self.dr_shift, self.dr_len = (self.idcode, 32) if self.ir == self.idcode_ir else (0, 1)
    elif st == "SHDR":
      self.dr_shift = (self.dr_shift >> 1) | (tdi << (self.dr_len - 1))
    elif st == "CAPIR":
      self.ir_shift = 0b01
    elif st == "SHIR":
      self.ir_shift = (self.ir_shift >> 1) | (tdi << (self.ir_len - 1))
    self.state = next_state(st, tms)
    if self.state == "TLR":
      self.ir = self.idcode_ir

  def falling(self):
    if self.state == "UPIR":
      self.ir = self.ir_shift
    if self.state == "SHDR":
      self.tdo = self.dr_shift & 1
    elif self.state == "SHIR":
      self.tdo = self.ir_shift & 1
    else:
      self.tdo = 0


class Chain:
  """TDI -> taps[0] -> taps[1] -> ... -> TDO, one shared TCK and TMS."""

  def __init__(self, taps):
    self.taps = taps
    self.tck = 0
    self.tdo = 0

  def pins(self, tck, tms, tdi):
    if tck and not self.tck:
      inputs = [tdi] + [t.tdo for t in self.taps[:-1]]
      for tap, tdi_k in zip(self.taps, inputs):
        tap.rising(tms, tdi_k)
    elif self.tck and not tck:
      for tap in self.taps:
        tap.falling()
    self.tck = tck
    self.tdo = self.taps[-1].tdo


IDCODE_A, IDCODE_B = 0x1BA01477, 0x0B5A5043
IR_LEN_A, IR_LEN_B = 4, 5
IDCODE_IR_A, IDCODE_IR_B = 0b0010, 0b00110


def nuntius_chain():
  return Chain([Tap(IR_LEN_A, IDCODE_A, IDCODE_IR_A), Tap(IR_LEN_B, IDCODE_B, IDCODE_IR_B)])


class ChainDevice:
  """Rig device: TCK, TMS, TDI are output pads 0, 1, 2; TDO drives ui_in[3]."""

  def __init__(self, rig, chain):
    self.chain = chain
    rig.drive_ui(3, 0)
    rig.devices.append(self)

  def step(self, rig):
    self.chain.pins(rig.pad_out(0), rig.pad_out(1), rig.pad_out(2))
    rig.drive_ui(3, self.chain.tdo)
