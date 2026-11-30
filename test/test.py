# SPDX-License-Identifier: Apache-2.0
# Chip tests, RTL and gate level. Host register access, then the protocol scenarios of
# sw/protocols.py: each runs on the ISS and on the RTL, decoded on the pads by device models written
# from the protocol definitions, and the observables must match.

import os
import sys

import cocotb

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "sw"))
import protocols  # noqa: E402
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
async def test_host_access(dut):
  rig = CocotbRig(dut)
  await rig.reset()
  # STATUS after reset: both engines halted, no error, RX FIFOs empty, TX FIFOs not full.
  assert await rig.status() == 0xA0
  for e in (0, 1):
    words = [0x12345678 ^ (e << 28), 0xDEADBEEF, 0x00000000, 0xFFFFFFFF, 0x0F0F0F0F ^ e]
    await rig.write(0x1000 * e + 0x10, words)
    assert await rig.read(0x1000 * e + 0x10, len(words)) == words
  await rig.write(0x6000, [0x5])  # OWNER[0]: engine 0, logical pin 1
  assert await rig.read(0x6000) == [0x5]
  assert await rig.read(0x8004) == [0]  # ERR


@cocotb.test()
async def test_uart_tx(dut):
  await both(dut, protocols.scn_uart_tx)


@cocotb.test()
async def test_uart_tx_115200(dut):
  await both(dut, protocols.scn_uart_tx, b=2, div=protocols.UART_BAUD_DIV)


@cocotb.test()
async def test_uart_rx(dut):
  if too_slow_for_depth_2(dut, "a received byte every 800 clocks outpaces the host drain"):
    return
  await both(dut, protocols.scn_uart_rx)


@cocotb.test()
async def test_uart_rx_115200(dut):
  await both(dut, protocols.scn_uart_rx, b=2, div=protocols.UART_BAUD_DIV)


@cocotb.test()
async def test_spi_master_mode0(dut):
  await both(dut, protocols.scn_spi_master, cpol=0, cpha=0)


@cocotb.test()
async def test_spi_master_mode1(dut):
  await both(dut, protocols.scn_spi_master, cpol=0, cpha=1)


@cocotb.test()
async def test_spi_master_mode2(dut):
  await both(dut, protocols.scn_spi_master, cpol=1, cpha=0)


@cocotb.test()
async def test_spi_master_mode3(dut):
  await both(dut, protocols.scn_spi_master, cpol=1, cpha=1)


@cocotb.test()
async def test_i2c_100khz(dut):
  await both(dut, protocols.scn_i2c, mode="standard")


@cocotb.test()
async def test_i2c_400khz(dut):
  if too_slow_for_depth_2(dut, "the host cannot refill command words at 400 kHz"):
    return
  await both(dut, protocols.scn_i2c, mode="fast")


@cocotb.test()
async def test_crc(dut):
  for case in protocols.CRC_CASES:
    await both(dut, protocols.scn_crc, case=case)


@cocotb.test()
async def test_usb_tx(dut):
  await both(dut, protocols.scn_usb_tx)


@cocotb.test()
async def test_usb_rx(dut):
  await both(dut, protocols.scn_usb_rx)


def too_slow_for_depth_2(dut, why):
  """The host moves one FIFO word per about 900 clocks; at depth 2 a scenario whose line rate needs a
  refill or drain sooner stalls the engine (R16), so the outcome measures the host, not the chip."""
  if int(os.environ.get("FIFO_DEPTH", 4)) < 4:
    dut._log.info("skipped at FIFO_DEPTH 2: " + why)
    return True
  return False


@cocotb.test()
async def test_manchester_10mbit(dut):
  if int(os.environ.get("FIFO_DEPTH", 4)) < 4:
    dut._log.info("skipped: the host cannot refill a 2-word FIFO within the 192 clocks per word at 10 Mbit/s")
    return
  await both(dut, protocols.scn_manchester_tx, p=3)


@cocotb.test()
async def test_manchester_1mbit(dut):
  await both(dut, protocols.scn_manchester_tx, p=30)


@cocotb.test()
async def test_crossbar_outputs(dut):
  await both(dut, protocols.scn_crossbar_outputs)


@cocotb.test()
async def test_crossbar_inputs(dut):
  await both(dut, protocols.scn_crossbar_inputs)


@cocotb.test()
async def test_host_errors(dut):
  await both(dut, protocols.scn_host_errors)


@cocotb.test()
async def test_uart_bridge(dut):
  if too_slow_for_depth_2(dut, "the host cannot move bridge words fast enough"):
    return
  await both(dut, protocols.scn_uart_bridge)


@cocotb.test()
async def test_irq_handshake(dut):
  await both(dut, protocols.scn_irq_handshake)


@cocotb.test()
async def test_isa(dut):
  await both(dut, protocols.scn_isa)


@cocotb.test()
async def test_spi_port_edge_cases(dut):
  """Host port behaviour with no ISS counterpart: an unknown command sets spi_err, and a partial
  word is discarded when CS_n rises (spec R2, R3)."""
  rig = CocotbRig(dut)
  await rig.reset()
  await rig.spi([0x04, 0x00, 0x00])
  assert await rig.err() == 1 << 9
  assert (await rig.status()) & 8
  await rig.write(0x8004, [1 << 9])
  assert await rig.err() == 0
  await rig.write(0x1000, [0x11223344, 0x55667788, 0x99AABBCC])
  await rig.spi([0x02, 0x10, 0x00, 0xAA, 0xBB, 0xCC])  # three bytes of word 0 only
  assert await rig.read(0x1000, 3) == [0x11223344, 0x55667788, 0x99AABBCC]
  await rig.spi([0x02, 0x10, 0x04, 0x01, 0x02, 0x03, 0x04, 0x05])  # word 1 commits, one byte of word 2 discarded
  assert await rig.read(0x1004, 2) == [0x04030201, 0x99AABBCC]


@cocotb.test()
async def test_reset_mid_run(dut):
  """rst_n in the middle of a UART byte returns the pads, the engine, and the registers to reset."""
  rig = CocotbRig(dut)
  await rig.reset()
  sink = protocols.UartSink(rig, 0, 80)
  await rig.owner(0, 0, 0)
  await rig.engine_cfg(0, 10)
  await rig.load(0, protocols.uart_tx_prog(8))
  await rig.tx_put(0, 0xA5)
  await rig.start(0)
  await rig.cycle(250)
  assert await rig.status() & 1
  await rig.reset(pulse_cycles=3)
  assert await rig.status() == 0xA0
  assert rig.uo == 0 and rig.uio_oe == 0
  assert await rig.read(0x6000) == [0]
  assert await rig.read(0x4008) == [1]
  assert await rig.err() == 0


@cocotb.test()
async def test_fifo_own(dut):
  await both(dut, protocols.scn_fifo_own)


@cocotb.test()
async def test_lane_loopback_codes(dut):
  for name in ("usb_nrzi", "can_stuff", "manchester", "biphase_mark", "nrz"):
    await both(dut, protocols.scn_lane_loopback, name=name)


@cocotb.test()
async def test_rx_resync(dut):
  if too_slow_for_depth_2(dut, "the host cannot drain the 3-word packet at 8 clocks per bit"):
    return
  await both(dut, protocols.scn_resync_sweep)


@cocotb.test()
async def test_ethernet_frame_1mbit(dut):
  """A minimum-size Ethernet frame (60 bytes plus FCS) streamed from the host at 1 Mbit/s."""
  await both(dut, protocols.scn_manchester_tx, p=30, payload=tuple((7 * i + 3) & 0xFF for i in range(60)))


@cocotb.test()
async def test_lct_ring(dut):
  await both(dut, protocols.scn_lct_ring)
