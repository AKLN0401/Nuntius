# SPDX-License-Identifier: Apache-2.0
# Chip tests of sw/protocols_serial.py: DMX512-A, LIN master and slave, MIDI, IrDA SIR, SPI target, I2C
# target, SMBus block read with PEC. Each scenario runs on the ISS and on the RTL, checked on the pads by
# models written from the protocol standards, and the observables must match.

import os
import sys

import cocotb

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "sw"))
import protocols_serial as ps  # noqa: E402
from rig import IssRig  # noqa: E402
from rig_cocotb import CocotbRig  # noqa: E402


def run_sync(coro):
  """Drive a coroutine that never suspends (the ISS rig) to completion."""
  try:
    coro.send(None)
  except StopIteration as stop:
    return stop.value
  raise RuntimeError("scenario suspended on the ISS")


async def both(dut, scn, **kw):
  expected = run_sync(scn(IssRig(lct_states=int(os.environ.get("LCT_STATES", 8)),
                                 fifo_depth=int(os.environ.get("FIFO_DEPTH", 4))), **kw))
  rig = CocotbRig(dut)
  await rig.reset()
  got = await scn(rig, **kw)
  assert got == expected, "RTL %r differs from ISS %r" % (got, expected)


@cocotb.test()
async def test_dmx_tx(dut):
  await both(dut, ps.scn_dmx_tx)


@cocotb.test()
async def test_dmx_tx_limits(dut):
  await both(dut, ps.scn_dmx_tx, break_us=88, mab_us=8)


@cocotb.test()
async def test_dmx_tx_short_break(dut):
  await both(dut, ps.scn_dmx_tx, break_us=87, frames=1)


@cocotb.test()
async def test_dmx_tx_short_mab(dut):
  await both(dut, ps.scn_dmx_tx, mab_us=7, frames=1)


@cocotb.test()
async def test_lin_master(dut):
  await both(dut, ps.scn_lin_master)


@cocotb.test()
async def test_lin_slave(dut):
  await both(dut, ps.scn_lin_slave)


@cocotb.test()
async def test_midi_tx(dut):
  await both(dut, ps.scn_midi_tx)


@cocotb.test()
async def test_midi_rx(dut):
  await both(dut, ps.scn_midi_rx)


@cocotb.test()
async def test_irda_tx(dut):
  await both(dut, ps.scn_irda_tx)


@cocotb.test()
async def test_irda_rx(dut):
  await both(dut, ps.scn_irda_rx)


@cocotb.test()
async def test_irda_rx_minimum_pulse(dut):
  await both(dut, ps.scn_irda_rx, width=ps.IR_PULSE_MIN)


@cocotb.test()
async def test_irda_rx_maximum_pulse(dut):
  await both(dut, ps.scn_irda_rx, width=ps.IR_PULSE_MAX)


@cocotb.test()
async def test_spi_target_mode0(dut):
  await both(dut, ps.scn_spi_target, mode=0)


@cocotb.test()
async def test_spi_target_mode3(dut):
  await both(dut, ps.scn_spi_target, mode=3)


@cocotb.test()
async def test_spi_target_fast_clock(dut):
  await both(dut, ps.scn_spi_target, mode=0, half=10)
  await both(dut, ps.scn_spi_target, mode=3, half=10)


@cocotb.test()
async def test_i2c_target_standard(dut):
  await both(dut, ps.scn_i2c_target)


@cocotb.test()
async def test_i2c_target_fast_stretch(dut):
  await both(dut, ps.scn_i2c_target, mode="fast", stretch=10)


@cocotb.test()
async def test_smbus_block_read(dut):
  await both(dut, ps.scn_smbus_block_read)


@cocotb.test()
async def test_smbus_wrong_pec(dut):
  await both(dut, ps.scn_smbus_block_read, pec_error=True)


@cocotb.test()
async def test_smbus_no_target(dut):
  await both(dut, ps.scn_smbus_block_read, target=0x0C)
