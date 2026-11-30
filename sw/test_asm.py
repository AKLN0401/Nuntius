"""Each example assembles to the firmware the protocol scenarios run, and the disassembler inverts the assembler."""

import os
import unittest

import asm
import disasm
import protocols
import protocols_1553
import protocols_biss
import protocols_bitbang
import protocols_lane
import protocols_pulse
import protocols_serial
import protocols_storage

EXAMPLES = os.path.join(os.path.dirname(os.path.abspath(__file__)), "examples")

EXAMPLE_FIRMWARE = {
  "uart_tx.asm": protocols.uart_tx_prog(4),
  "uart_rx.asm": protocols.uart_rx_prog(4),
  "spi_master_mode0.asm": protocols.spi_master_prog(0, 0, 6),
  "i2c_master.asm": protocols.i2c_master_prog(26, 24),
  "uart_bridge_rx.asm": protocols.uart_rx_prog(8, other=True),
  "uart_bridge_tx.asm": protocols.uart_tx_prog(8, discard=24),
  "usb_tx.asm": protocols.usb_tx_prog(protocols.USB_P),
  "manchester_tx.asm": protocols.manchester_tx_prog(),
  "can_tx.asm": protocols_lane.can_tx_prog(),
  "hdlc_tx.asm": protocols_lane.hdlc_tx_prog(),
  "hdlc_rx.asm": protocols_lane.hdlc_rx_prog(),
  "onewire_read_rom.asm": protocols_lane.onewire_prog(),
  "ps2_device.asm": protocols_bitbang.ps2_device_prog(),
  "ws2812.asm": protocols_bitbang.ws2812_prog(),
  "jtag_master.asm": protocols_bitbang.jtag_master_prog(),
  "swd_master.asm": protocols_bitbang.swd_master_prog(),
  "spi_target_mode0.asm": protocols_serial.spi_target_prog(0),
  "spi_target_mode3.asm": protocols_serial.spi_target_prog(3),
  "i2c_target.asm": protocols_serial.i2c_target_prog(stretch=0),
  "smbus_i2c.asm": protocols_serial.i2c_cmd_prog(26, 24),
  "smbus_crc.asm": protocols_serial.smbus_prog(),
  "dmx512_tx.asm": protocols_serial.dmx_tx_prog(96, 12, 24),
  "lin_master.asm": protocols_serial.lin_master_prog(4, 13),
  "lin_master_check.asm": protocols_serial.lin_check_prog(4),
  "lin_slave.asm": protocols_serial.lin_slave_prog(protocols_serial.lin_parity(0x2D), 4),
  "lin_slave_sum.asm": protocols_serial.lin_sum_prog(4),
  "midi_tx.asm": protocols_serial.midi_tx_prog(),
  "midi_rx.asm": protocols_serial.midi_rx_prog(),
  "irda_tx.asm": protocols_serial.irda_tx_prog(),
  "irda_rx.asm": protocols_serial.irda_rx_prog(),
  "spdif_tx.asm": protocols_pulse.spdif_prog(),
  "spdif_rx.asm": protocols_pulse.spdif_rx_prog(),
  "nec_tx.asm": protocols_pulse.nec_tx_prog(protocols_pulse.NEC_T),
  "nec_rx.asm": protocols_pulse.nec_rx_prog(),
  "dshot600.asm": protocols_pulse.dshot_prog(),
  "sent_tx.asm": protocols_pulse.sent_tx_prog(),
  "sent_rx.asm": protocols_pulse.sent_rx_prog(),
  "dali.asm": protocols_pulse.dali_prog(protocols_pulse.DALI_TE),
  "wiegand_tx.asm": protocols_pulse.wiegand_tx_prog(50, 400),
  "wiegand_rx.asm": protocols_pulse.wiegand_rx_prog(),
  "i2s_tx.asm": protocols_pulse.i2s_prog(),
  "diffmanchester_tx.asm": protocols_pulse.dm_tx_prog(protocols_pulse.DM_P),
  "diffmanchester_rx.asm": protocols_pulse.dm_rx_prog(),
  "qspi_read.asm": protocols_storage.qspi_prog(),
  "sd_spi.asm": protocols_storage.sd_spi_prog(),
  "sd_read.asm": protocols_storage.sd_seq_prog(5),
  "m1553_bc.asm": protocols_1553.bc_prog(),
  "m1553_rt.asm": protocols_1553.rt_prog(),
  "m1553_rt_rx.asm": protocols_1553.rx_prog(),
  "ssi_master.asm": protocols_biss.ssi_prog(13, 30, 1500),
  "biss_master.asm": protocols_biss.biss_prog(12, 24),
}


def assemble_file(name):
  with open(os.path.join(EXAMPLES, name)) as f:
    return asm.assemble(f.read())


class TestAsm(unittest.TestCase):
  def test_protocol_examples(self):
    for name, words in EXAMPLE_FIRMWARE.items():
      with self.subTest(name=name):
        self.assertEqual(assemble_file(name), words)

  def test_disassembler_round_trip(self):
    for name, words in EXAMPLE_FIRMWARE.items():
      with self.subTest(name=name):
        self.assertEqual(asm.assemble(disasm.render(words)), words)

  def test_operand_forms(self):
    words = asm.assemble("""
      WAIT 1, lane, underrun, tmo
      MOV x, ~y
      MOV osr, ::crc
      PUSH iffull noblock other
      LANE state, 5 delay=2 side=1,0
      IRQ wait, 3
      L: JMP pin, L pin=3
    """)
    p = protocols.Prog()
    p.wait(1, "lane", 3, tmo=True)
    p.mov("x", "invert", "y")
    p.mov("osr", "reverse", "crc")
    p.push(iffull=True, block=False, other=True)
    p.lane("state", 5, delay=2, side=(1, 0))
    p.irq("wait", 3)
    p.label("L").jmp("pin", "L", pin=3)
    self.assertEqual(words, p.words())

  def test_rejects_out_of_range(self):
    for text in [
      "SET x, 65536", "SET x, -1", "ADD x, 32768", "ADD x, -32769", "IN pins, 0", "OUT x, 33",
      "LANE state, 16", "IRQ set, 8", "WAIT 1, pin, 8", "WAIT 1, lane, 4", "L: JMP pin, L pin=8",
      "SET x, 1 side=2,0", "MOV status, x", "MOV time, x", "SET x, 1 delay=32", "SET x, 1 dly=3",
      "L:\nL: SET x, 1",
    ]:
      with self.subTest(text=text), self.assertRaises(SystemExit):
        asm.assemble(text)


if __name__ == "__main__":
  unittest.main()
