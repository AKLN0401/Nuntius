#!/usr/bin/env python3
# Run protocol scenarios in test_sigrok/, decode the pin waveforms with sigrok-cli, compare with the
# scenario's data, and write results.md.
# usage: run_sigrok.py [--reuse] [--jobs N] [id-substring ...]
import os
import re
import shutil
import subprocess
import sys
import time
from concurrent.futures import ThreadPoolExecutor

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
TEST = os.path.join(ROOT, "test_sigrok")
OUT = os.path.join(HERE, "out")
CLK_NS = 20  # cocotb clock period, test/rig_cocotb.py


def bit_ns(clocks):
  return clocks * CLK_NS


def baud(clocks_per_bit):
  return round(1e9 / bit_ns(clocks_per_bit))


def hexs(data):
  return ["%02X" % b for b in data]


# Each case is a dict: id, proto, module, test, decoders (sigrok -P string), channels (text),
# streams [(label, sigrok -A string)], expected {label: [items]}; optional ds (downsample factor),
# derive {channel: python expression over pin channels as ints}, scale (num, den) applied to the
# timestamps, tail [(channel, ps), ...]: extra edges after the last event so a decoder flushes its final item, held (channels read as 1 until their first rise: undriven before the bus model starts), mode ("contains": expected is a contiguous run of the decoded items; "equal").
CASES = []


def case(**kw):
  kw.setdefault("ds", 1000)
  kw.setdefault("mode", "contains")
  kw.setdefault("derive", {})
  kw.setdefault("scale", None)
  kw.setdefault("held", ())
  kw.setdefault("modes", {})
  kw.setdefault("drop", None)
  kw.setdefault("post", None)
  kw.setdefault("trim", None)
  kw.setdefault("tail", None)
  kw.setdefault("note", "")
  CASES.append(kw)


UART_TX = [0xA5, 0x00, 0xFF, 0x3C]
UART_RX = [0x55, 0xA5, 0x00, 0xFF, 0x01, 0x80]
for suffix, cpb in (("", 80), ("_115200", 520)):
  case(id="uart_tx" + suffix, proto="UART 8N1", module="test", test="test_uart_tx" + suffix,
       decoders="uart:rx=o0:baudrate=%d" % baud(cpb), channels="rx=o0",
       streams=[("rx", "uart=rx-data")], expected={"rx": hexs(UART_TX)})
  case(id="uart_rx" + suffix, proto="UART 8N1 (chip receives)", module="test", test="test_uart_rx" + suffix,
       decoders="uart:rx=i3:baudrate=%d" % baud(cpb), channels="rx=i3",
       streams=[("rx", "uart=rx-data")], expected={"rx": hexs(UART_RX)})

SPI_SENT = [0xA5, 0x3C, 0x00, 0xFF, 0x81]
SPI_REPLY = [0x5A, 0xC3, 0xFF, 0x00, 0x18]
for mode in range(4):
  case(id="spi_master_mode%d" % mode, proto="SPI master", module="test", test="test_spi_master_mode%d" % mode,
       decoders="spi:clk=o1:mosi=o0:cs=o2:miso=i3:cpol=%d:cpha=%d" % (mode >> 1, mode & 1),
       channels="clk=o1 mosi=o0 cs=o2 miso=i3",
       streams=[("mosi", "spi=mosi-data"), ("miso", "spi=miso-data")],
       expected={"mosi": hexs(SPI_SENT), "miso": hexs(SPI_REPLY)})

I2C_EXPECTED = ["Start", "Address write: 50", "ACK", "Data write: 12", "ACK", "Data write: 34", "ACK",
                "Start repeat", "Address read: 50", "ACK", "Data read: A5", "ACK", "Data read: 5A", "NACK",
                "Stop", "Start", "Address write: 51", "NACK", "Stop"]
I2C_ANN = "i2c=start:repeat-start:stop:address-read:address-write:data-read:data-write:ack:nack"
for name in ("i2c_100khz", "i2c_400khz"):
  case(id=name, proto="I2C master", module="test", test="test_" + name, decoders="i2c:scl=u1:sda=u0",
       channels="scl=u1 sda=u0", streams=[("txn", I2C_ANN)], expected={"txn": I2C_EXPECTED}, mode="equal")



sys.path.insert(0, os.path.join(ROOT, "sw"))
import protocols_bitbang as pb  # noqa: E402
import protocols_lane as pl  # noqa: E402
import protocols_pulse as pp  # noqa: E402
import protocols_serial as ps  # noqa: E402

L, B, S, P = "test_protocols_lane", "test_protocols_bitbang", "test_protocols_serial", "test_protocols_pulse"
NO_DECODER = []


def i2c_items(log):
  items, prev = [], None
  for e in log:
    if e == "S":
      items.append("Start" if prev in (None, "P") else "Start repeat")
    elif e == "P":
      items.append("Stop")
    elif e[0] == "A":
      items += ["Address %s: %02X" % ("read" if e[2] == "R" else "write", e[1]), "ACK" if e[3] else "NACK"]
    else:
      items += ["Data %s: %02X" % ("write" if e[0] == "W" else "read", e[1]), "ACK" if e[2] else "NACK"]
    prev = e
  return items


def smbus_log(data, pec_error=False, target=ps.SMBUS_ADDR):
  addr = ps.SMBUS_ADDR
  log = ["S", ("A", addr, "W", int(target == addr))]
  if target != addr:
    return log + ["P"]
  msg = [addr << 1, ps.SMBUS_CMD, (addr << 1) | 1, len(data)] + list(data)
  pec = ps.smbus_crc8(msg) ^ int(pec_error)
  reply = [len(data)] + list(data) + [pec]
  log += [("W", ps.SMBUS_CMD, 1), "S", ("A", addr, "R", 1)]
  log += [("R", b, int(k < len(reply) - 1)) for k, b in enumerate(reply)]
  return log + ["P"]


def can_items(frames, ack):
  items = []
  for ident, data in frames:
    line, crc = pl.can_line_bits(ident, data)
    items += ["Start of frame", "Identifier: %d (0x%x)" % (ident, ident), "Data length code: %d" % len(data)]
    items += ["Data byte %d: 0x%02x" % (k, b) for k, b in enumerate(data)]
    items += ["CRC-15 sequence: 0x%04x" % crc, "ACK slot: " + ("ACK" if ack else "NACK"), "End of frame"]
  return items


CAN_ANN = "can=sof:id:dlc:data:crc-sequence:ack-slot:eof"
for name, frames, ack in (("can_tx", pl.CAN_FRAMES, True), ("can_tx_no_ack", pl.CAN_FRAMES[:2], False)):
  case(id=name, proto="CAN 2.0A", module=L, test="test_" + name,
       decoders="can:can_rx=u0:nominal_bitrate=%d" % baud(pl.CAN_P), channels="can_rx=u0 (resolved bus)", held=("u0",),
       streams=[("frames", CAN_ANN), ("warn", "can=warnings")],
       expected={"frames": can_items(frames, ack),
                 "warn": ["Identifier bits 10..4 must not be all recessive"] if any(f[0] == 0x7FF for f in frames) else []},
       modes={"warn": "equal"},
       note="warning is sigrok's reading of the scenario ID 0x7FF (CAN 2.0A reserves IDs with the 7 high bits recessive)" if ack else "")

OW_ANN = "onewire_network=text"
rom_ok = pl.ow_rom()
for name, rom in (("onewire_read_rom", rom_ok), ("onewire_bad_crc", pl.ow_rom(bad_crc=True))):
  case(id=name, proto="1-Wire READ ROM", module=L, test="test_" + name, decoders="onewire_link:owr=u0,onewire_network",
       channels="owr=u0 (resolved bus)", held=("u0",), streams=[("net", OW_ANN)],
       expected={"net": ["Reset/presence: true", "ROM command: 0x33 'Read ROM'", "ROM: 0x%016x" % int.from_bytes(rom, "little")]},
       mode="equal", note="sigrok does not check the ROM CRC byte; the bad-CRC ROM is decoded as sent" if "bad" in name else "")
case(id="onewire_no_device", proto="1-Wire reset, no device", module=L, test="test_onewire_no_device",
     decoders="onewire_link:owr=u0,onewire_network", channels="owr=u0 (resolved bus)", held=("u0",),
     streams=[("net", OW_ANN)], expected={"net": ["Reset/presence: false"]}, mode="equal")

case(id="ps2", proto="PS/2 device frames", module=B, test="test_ps2", decoders="ps2:clk=u1:data=u0",
     channels="clk=u1 data=u0", held=("u0", "u1"), streams=[("word", "ps2=word")],
     expected={"word": ["Data: %02x" % b for b in (0xAA, 0x1C, 0xF0)]}, mode="equal",
     note="decoder limitation: it needs a 12th clock edge to finish a frame and consumes the next frame's start bit; first frame decodes")
case(id="ws2812", proto="WS2812", module=B, test="test_ws2812", decoders="rgb_led_ws281x:din=o0", channels="din=o0",
     streams=[("rgb", "rgb_led_ws281x=rgb:reset")], tail=[("o0", 200_000_000)],
     expected={"rgb": ["#%02x%02x%02x" % (r, g, b) for g, r, b in ((0x10, 0x20, 0x30), (0xFF, 0x00, 0x80), (0x00, 0xA5, 0x5A), (0x01, 0x02, 0x03))]
               + ["RESET"] + ["#%02x%02x%02x" % (r, g, b) for g, r, b in ((0x55, 0xAA, 0x0F), (0, 0, 0), (0xF0, 0x0F, 0x81))] + ["RESET"]},
     mode="equal")


def bitstr(v, n):
  return format(v, "0%db" % n)


JT = [("IR TDI", pb.JTAG_IDCODE_IR, 4), ("IR TDO", 1, 4), ("DR TDI", 0, 32), ("DR TDO", pb.JTAG_IDCODE, 32),
      ("IR TDI", pb.JTAG_BYPASS_IR, 4), ("IR TDO", 1, 4), ("DR TDI", 0xA5, 9), ("DR TDO", 0xA5 << 1, 9)]
case(id="jtag", proto="JTAG IDCODE and BYPASS", module=B, test="test_jtag", decoders="jtag:tck=o0:tms=o1:tdi=o2:tdo=i3",
     channels="tck=o0 tms=o1 tdi=o2 tdo=i3", streams=[("scans", "jtag=bitstring-tdi:bitstring-tdo")],
     expected={"scans": ["%s: %s (0x%x), %d bits" % (n, bitstr(v, w), v, w) for n, v, w in JT]}, mode="equal")
swd_item = ["IDCODE", "OK", "0x%08x" % pb.SWD_DPIDR]
case(id="swd", proto="SWD line reset, JTAG-to-SWD, DPIDR read", module=B, test="test_swd", decoders="swd:swclk=o0:swdio=u0",
     channels="swclk=o0 swdio=u0", streams=[("txn", "swd=reset:enable:read:write:ack:data")],
     expected={"txn": ["LINERESET", "JTAG->SWD", "LINERESET"] + swd_item + swd_item}, mode="equal")

DMX_UART = "uart:rx=o0:baudrate=250000:stop_bits=2.0"
for name, kw in (("dmx_tx", {}), ("dmx_tx_limits", {"break_us": 88, "mab_us": 8}),
                 ("dmx_tx_short_break", {"break_us": 87, "frames": 1}), ("dmx_tx_short_mab", {"mab_us": 7, "frames": 1})):
  frames = kw.get("frames", 2)
  slots = [ps.dmx_payload(f, 25) for f in range(frames)]
  dmx_exp = [] if name == "dmx_tx_short_break" else ["Break", "MAB", "Start code"]
  case(id=name, proto="DMX512-A", module=S, test="test_" + name, decoders="dmx512:dmx=o0", channels="dmx=o0",
       scale=(5, 6), trim="!o0", streams=[("dmx512", "dmx512=break:mab:startcode", "dmx512:dmx=o0"), ("slots", "uart=rx-data", DMX_UART)],
       expected={"dmx512": dmx_exp, "slots": [["%02X" % b for b in sl] for sl in slots]},
       modes={"dmx512": "equal" if name == "dmx_tx_short_break" else "prefix", "slots": "each"},
       note={"dmx_tx_short_break": "break of 87 us at 60 MHz timing: sigrok reports no Break (threshold 88 us); capture starts at the first falling edge because the decoder also reports long idle-high as Break",
             "dmx_tx_short_mab": "sigrok does not check MAB length; a 7 us MAB is reported as MAB"}.get(name, "slots decoded with the uart decoder (2 stop bits): dmx512 needs an idle gap between slots, the chip sends them back to back"))

LIN_ANN = "lin=data:control:error:inline_error"
LIN_DEC = "uart:rx=u0:baudrate=%d,lin" % baud(ps.LIN_BIT)


def lin_frame(ident, data, off=0, parity_ok=True):
  pid = ps.lin_parity(ident)
  out = ["Break condition", "Sync", "ID: %02X Parity: %d (ok)" % (pid & 0x3F, pid >> 6)]
  out += ["Data: 0x%02X" % b for b in data]
  if data:
    out.append("Checksum: 0x%02X" % ((ps.lin_checksum(pid, data) + off) & 0xFF))
    if off:
      out.append("Checksum invalid")
  return out


lin_m = []
for k, i in enumerate((0x21, 0x2C, 0x21)):
  lin_m += lin_frame(i, ps.LIN_DATA[i], 1 if k == 1 else 0)
case(id="lin_master", proto="LIN 2.x master", module=S, test="test_lin_master", decoders=LIN_DEC, channels="rx=u0 (resolved bus)",
     held=("u0",), streams=[("lin", LIN_ANN)], expected={"lin": lin_m}, mode="equal",
     note="decoder limitation: sigrok emits a frame at the next Break or after two UART idles, so the last frame is not shown; the uart decoder alone shows its bytes 55 61 11 22 33 44 F3")
lin_s = lin_frame(0x2D, [0xC1, 0x02, 0x7F, 0x80]) + lin_frame(0x10, []) + [
  "Break condition", "Sync", "P != 2", "ID: 2D Parity: 0 (bad)"]
pid = ps.lin_parity(0x2D)
lin_s += ["Break condition", "Sync", "ID: 2D Parity: 2 (ok)", "Data: 0x00", "Data: 0xFF", "Data: 0x55", "Data: 0xAA",
          "Data: 0x%02X" % ps.lin_checksum(pid, [0x00, 0xFF, 0x55, 0xAA]), "Data: 0x00", "Data: 0x55", "Checksum: 0x%02X" % pid,
          "Checksum invalid"]
case(id="lin_slave", proto="LIN 2.x slave", module=S, test="test_lin_slave", decoders=LIN_DEC, channels="rx=u0 (resolved bus)",
     held=("u0",), streams=[("lin", LIN_ANN)], expected={"lin": lin_s}, mode="equal",
     note="the last frame is the scenario's 9-bit break read as a 0x00 byte followed by a header; sigrok shows the PID as the checksum")


def midi_name(n):
  return "%s%d" % (("C", "C#", "D", "D#", "E", "F", "F#", "G", "G#", "A", "A#", "B")[n % 12], n // 12 - 1)


def midi_items(msgs):
  out = []
  for st, d1, d2 in msgs:
    kind = "note on" if st & 0xF0 == 0x90 and d2 else "note off"
    out.append("Channel %d: %s (note = %d '%s', velocity = %d)" % ((st & 15) + 1, kind, d1, midi_name(d1), d2))
  return out


MIDI_BAUD = baud(ps.MIDI_BIT)
case(id="midi_tx", proto="MIDI 1.0 (running status)", module=S, test="test_midi_tx", decoders="uart:rx=o0:baudrate=%d,midi" % MIDI_BAUD,
     channels="rx=o0", streams=[("msgs", "midi=text-verbose:text-error")], expected={"msgs": midi_items(ps.MIDI_MSGS)}, mode="equal",
     note="Note On with velocity 0 is shown by sigrok as note off")
case(id="midi_rx", proto="MIDI 1.0 (chip receives)", module=S, test="test_midi_rx", decoders="uart:rx=i3:baudrate=%d,midi" % MIDI_BAUD,
     channels="rx=i3", streams=[("msgs", "midi=text-verbose:text-error")], expected={"msgs": midi_items(ps.midi_messages(ps.MIDI_STREAM))},
     drop="UNHANDLED", mode="equal", note="UNHANDLED lines (stray data bytes, a status byte cut short) are dropped before comparing")

SPI_RD = [(c, a, v) for (c, a, v), n in ps.SPI_TXNS]
spi_t_mosi = [" ".join("%02X" % b for b in bytes(d)[: n // 8]) for d, n in ps.SPI_TXNS]


def spi_target_expected():
  scratch, reads = 0, []
  for (cmd, addr, val), nbits in ps.SPI_TXNS:
    if nbits == 24 and cmd == 0x03:
      reads.append("%02X" % ps.SPI_REGS.get(addr, scratch if addr == ps.SPI_SCRATCH else 0))
    if nbits == 24 and cmd == 0x02 and addr == ps.SPI_SCRATCH:
      scratch = val
  return reads


SPI_T_ANN = [("mosi", "spi=mosi-transfer"), ("miso", "spi=miso-transfer")]
for name, modes_, half in (("spi_target_mode0", (0,), 24), ("spi_target_mode3", (3,), 24), ("spi_target_fast_clock", (0, 3), 10)):
  streams, exp = [], {}
  for m in modes_:
    dec = "spi:clk=i4:mosi=i3:cs=i5:miso=b0:cpol=%d:cpha=%d" % (m >> 1, m & 1)
    streams += [("mosi_m%d" % m, "spi=mosi-transfer", dec), ("reads_m%d" % m, "spi=miso-transfer", dec)]
    exp["mosi_m%d" % m] = spi_t_mosi
    exp["reads_m%d" % m] = spi_target_expected()
  case(id=name, proto="SPI target mode%s" % "/".join(map(str, modes_)), module=S, test="test_" + name, decoders="spi",
       channels="clk=i4 mosi=i3 cs=i5 miso=b0", streams=streams, expected=exp, post="spi_target",
       note="MISO is compared on the third byte of each complete read transaction" + ("; the test runs mode 0 then mode 3 in one capture" if len(modes_) > 1 else ""))

for name, kw in (("i2c_target_standard", {}), ("i2c_target_fast_stretch", {})):
  case(note="" if name.endswith("standard") else "waveform: after the stretch ends, SCL rises at 1333.38 us and the chip drives SDA low (uio_oe[0]=1) at 1333.50 us, so sigrok sees a START and loses the read byte",
       id=name, proto="I2C target", module=S, test="test_" + name, decoders="i2c:scl=u1:sda=u0", channels="scl=u1 sda=u0 (resolved bus)",
       held=("u0", "u1"), streams=[("txn", I2C_ANN)], expected={"txn": i2c_items(ps.i2c_expected_log(ps.I2C_OPS))}, mode="equal")
for name, kw in (("smbus_block_read", {}), ("smbus_wrong_pec", {"pec_error": True}), ("smbus_no_target", {"target": 0x0C})):
  case(id=name, proto="SMBus block read with PEC", module=S, test="test_" + name, decoders="i2c:scl=u1:sda=u0",
       channels="scl=u1 sda=u0 (resolved bus)", held=("u0", "u1"), streams=[("txn", I2C_ANN)],
       expected={"txn": i2c_items(smbus_log((0x31, 0x32, 0x33, 0x34, 0x35), **kw))}, mode="equal",
       note="sigrok has no SMBus decoder; i2c decodes the bytes and the PEC is compared as a data byte")


def spdif_items(subframes, tx):
  out = []
  for name, audio, v, u, c, wrong in subframes:
    out += ["Preamble " + name, "Audio 0x%x" % audio, "E" if v else "V", "S: %d" % u]
    if not tx:
      out += ["C: %d" % c, "P: %d" % ((bin(audio).count("1") + v + u + c + int(wrong)) % 2)]
  return out


SP_TX = [("W", 0xFFFFFF, 0, 1, None, False), ("M", 0x000001, 1, 0, None, True), ("W", 0x800000, 0, 0, None, False)]
case(id="spdif_tx", proto="S/PDIF (cell 200 ns at 50 MHz)", module=P, test="test_spdif_tx", decoders="spdif:data=o0", channels="data=o0",
     trim="o0", ds=10000, streams=[("sub", "spdif=preamble:samples:validity:subcode")], expected={"sub": spdif_items(SP_TX, True)}, mode="equal",
     note="subframe 1 (preamble B) is consumed by sigrok's clock recovery; subframes 2 to 4 decode. The corrupt-parity flag is not compared")
case(id="spdif_rx", proto="S/PDIF (chip receives)", module=P, test="test_spdif_rx", decoders="spdif:data=i3", channels="data=i3",
     trim="i3", ds=10000, streams=[("sub", "spdif=preamble:samples:validity:subcode:chan_stat:parity")],
     expected={"sub": spdif_items(pp.SPDIF_RX_SUBFRAMES, False)}, mode="equal")


def nec_items(items):
  out = []
  for it in items:
    if it[0] == "repeat":
      out.append("Repeat code")
    elif it[0] == "frame":
      a, c = it[1], it[2]
      out += ["Leader code", "Address: 0x%02X" % a, "Address#: 0x%02X" % ((a ^ 0xFF) ^ (4 if "corrupt" in it else 0)),
              "Command: 0x%02X" % c, "Command#: 0x%02X" % (c ^ 0xFF)]
  return out


NEC_ANN = "ir_nec=leader-code:addr:addr-inv:cmd:cmd-inv:repeat-code:warnings"
NEC_SCALE = (pp.NEC_T_REAL * 50, pp.NEC_T * 60)
NEC_X = NEC_SCALE[0] // NEC_SCALE[1]
case(id="nec_tx", proto="IR NEC (time axis x%d)" % NEC_X, module=P, test="test_nec_tx", decoders="ir_nec:ir=o0:polarity=active-high",
     channels="ir=o0", scale=NEC_SCALE, trim="o0", ds=1_000_000, streams=[("nec", NEC_ANN)],
     expected={"nec": nec_items(pp.NEC_FRAMES_TX)}, mode="equal",
     note="scenario runs the NEC unit at %d us; the time axis is multiplied by %d so the unit is 562.5 us" % (pp.NEC_T * 20 // 1000, NEC_X))
nec_rx_items = [it for it in pp.NEC_ITEMS_RX]
case(id="nec_rx", proto="IR NEC (chip receives, x%d)" % NEC_X, module=P, test="test_nec_rx", decoders="ir_nec:ir=i3:polarity=active-high",
     channels="ir=i3", scale=NEC_SCALE, trim="i3", ds=1_000_000, streams=[("nec", NEC_ANN)],
     expected={"nec": nec_items(pp.NEC_ITEMS_RX[:5])}, mode="equal",
     note="the 8 percent short and long units are outside sigrok's 5 percent tolerance and produce no output; chip decodes them (scenario)")


def dshot_bits(throttle, telem, bad):
  v = (throttle << 1) | telem
  crc = pp.dshot_crc(v) ^ (8 if bad else 0)
  return [(v >> (11 - k)) & 1 for k in range(12)] + [(crc >> (3 - k)) & 1 for k in range(4)]


case(id="dshot_tx", proto="DShot600 (duty only)", module=P, test="test_dshot_tx", decoders="pwm:data=o0:polarity=active-high",
     channels="data=o0", streams=[("duty", "pwm=duty-cycle")],
     expected={"duty": [["%.6f%%" % (75.0 if b else 37.0) for b in dshot_bits(*f)[:12 if f[2] else 15]] for f in pp.DSHOT_FRAMES]},
     modes={"duty": "each"}, note="sigrok has no DShot decoder; pwm reports each bit's duty (75 percent = 1, 37 percent = 0), bits 1 to 15 of each frame are compared (12 for the frame with the deliberately wrong CRC, whose CRC nibble the scenario only requires to differ); the last bit's period spans the inter-frame gap, so pwm reports a wrong duty for it")

DALI_TAIL = [("o7", 4_000_000_000)]
case(id="dali_real_time", proto="DALI (Te 500 us at 50 MHz, x5/6)", module=P, test="test_dali_real_time", decoders="dali:dali=u0",
     channels="dali=u0 (resolved bus)", held=("u0",), scale=(5, 6), ds=10_000_000, tail=DALI_TAIL,
     streams=[("raw", "dali=raw:reply")], expected={"raw": []}, post="dali", dali=pp.DALI_EXCHANGES,
     note="Te scaled to the 416.7 us DALI unit (60 MHz timing)")
case(id="dali_scaled", proto="DALI (Te 5 us, x250/3)", module=P, test="test_dali_scaled", decoders="dali:dali=u0",
     channels="dali=u0 (resolved bus)", held=("u0",), scale=(250, 3), ds=10_000_000, tail=DALI_TAIL,
     streams=[("raw", "dali=raw:reply")], expected={"raw": []}, post="dali", dali=pp.DALI_EXCHANGES_FAST,
     note="scenario runs Te at 1/100 of real time; time axis scaled to the 416.7 us unit")


def wg_bits(frames, tx):
  bits = []
  for f in frames:
    bits += pp.wiegand_bits(f[0], f[1], bad_odd=f[2]) if tx else pp.wiegand_bits(f[0], f[1], bad_even=f[2], bad_odd=f[3])
  return "%d bits %s" % (len(bits), "".join(map(str, bits)))


WG_TAIL = [("o7", 3_000_000_000)]
for name, frames in (("wiegand_tx_nominal", pp.WG_FRAMES_TX[:1]), ("wiegand_tx_limits", pp.WG_FRAMES_TX[1:])):
  case(id=name, proto="Wiegand 26-bit (chip transmits)", module=P, test="test_" + name,
       decoders="wiegand:d0=d0:d1=d1:active=low:bitwidth_ms=1", channels="d0=uio0 d1=uio1 (open drain: pulled low when oe=1, out=0)",
       derive={"d0": "1-(e0&(1-b0))", "d1": "1-(e1&(1-b1))"}, tail=WG_TAIL, ds=1_000_000, streams=[("bits", "wiegand=state")],
       expected={"bits": [wg_bits(frames, True)]}, mode="equal",
       note="frames closer than 1 ms are one sigrok stream (bitwidth_ms minimum is 1)")
case(id="wiegand_rx", proto="Wiegand 26-bit (chip receives)", module=P, test="test_wiegand_rx",
     decoders="wiegand:d0=u0:d1=u1:active=low:bitwidth_ms=1", channels="d0=u0 d1=u1", held=("u0", "u1"), tail=WG_TAIL, ds=1_000_000,
     streams=[("bits", "wiegand=state")], expected={"bits": [wg_bits(pp.WG_FRAMES_RX, False)]}, mode="equal",
     note="frames closer than 1 ms are one sigrok stream (bitwidth_ms minimum is 1)")

I2S_W = []
for left, right in pp.I2S_FRAMES:
  I2S_W += ["Left channel: %08x" % left, "Right channel: %08x" % right]
case(id="i2s_tx", proto="I2S 16-bit stereo", module=P, test="test_i2s_tx", decoders="i2s:sck=o0:ws=o1:sd=o2", channels="sck=o0 ws=o1 sd=o2",
     tail=[("o1", 1_000_000), ("o0", 2_000_000), ("o0", 3_000_000)], streams=[("pcm", "i2s=left:right")], expected={"pcm": I2S_W}, mode="equal",
     note="sigrok emits a channel when WS changes; a WS edge and clock pulses are appended to the capture to flush the last word")

USB_DEC = "usb_signalling:dp=%s:dm=%s:signalling=low-speed,usb_packet:signalling=low-speed"
usb_crc = proto_crc = None
import protocols as proto  # noqa: E402
payload = (0x00, 0xFF, 0xFF, 0x7E, 0x01, 0x80, 0xFC, 0x55)
usb_exp = ["SYNC: 00000001", "PID: DATA0"] + ["Databyte: %02X" % b for b in payload] + [
  "CRC16: 0x%04X" % int.from_bytes(bytes([proto.usb_crc16(payload) >> 8 & 0xFF, proto.usb_crc16(payload) & 0xFF]), "big"),
  "DATA0 [ " + " ".join("%02X" % b for b in payload) + " ]"]
USB_ANN = "usb_packet=sync-ok:sync-err:pid:data:crc16-ok:crc16-err:packet-data0:packet-data1:packet-err"
case(id="usb_tx", proto="USB low speed (x5/6)", module="test", test="test_usb_tx", decoders=USB_DEC % ("dp", "dm"),
     channels="dp=uio0 (driven only when oe=1), dm=uio1 (J when released)", derive={"dp": "b0 & e0", "dm": "b1 | (1 - e1)"}, scale=(5, 6),
     tail=[("o7", 5_000_000)], streams=[("pkt", USB_ANN)], expected={"pkt": usb_exp}, mode="equal",
     note="bit time is 800 ns at the 50 MHz bench clock; sigrok low speed expects 666.7 ns, so the time axis is scaled to the 60 MHz design clock")
case(id="usb_rx", proto="USB low speed (chip receives, x5/6)", module="test", test="test_usb_rx", decoders=USB_DEC % ("u0", "u1"),
     channels="dp=u0 dm=u1", scale=(5, 6), tail=[("o7", 5_000_000)], streams=[("pkt", USB_ANN)], expected={"pkt": usb_exp}, mode="equal",
     note="time axis scaled to the 60 MHz design clock")

case(id="host_spi", proto="Host SPI port (STATUS read)", module="test", test="test_host_access", decoders="spi:clk=i0:mosi=i2:cs=i1:miso=o7",
     channels="clk=i0 mosi=i2 cs=i1 miso=o7", streams=[("mosi", "spi=mosi-transfer"), ("miso", "spi=miso-transfer")],
     expected={"mosi": ["05 00"], "miso": ["00 A0"]}, note="first transaction: STATUS command 0x05, reply 0xA0 (test.py:48)")

case(id="uart_bridge", proto="UART bridge (in 1.25 Mbaud, out 156.25 kbaud)", module="test", test="test_uart_bridge",
     decoders="uart:rx=i3:baudrate=%d" % baud(40), channels="in rx=i3, out rx=o0",
     streams=[("in", "uart=rx-data"), ("out", "uart=rx-data", "uart:rx=o0:baudrate=%d" % baud(320))],
     expected={"in": hexs([0x11, 0xA5, 0x5A, 0xFF, 0x00, 0x81]), "out": hexs([0x11, 0xA5, 0x5A, 0xFF, 0x00, 0x81])})

NO_DECODER[:] = [
  ("HDLC/SDLC transmit and receive (test_hdlc_tx, test_hdlc_rx, test_hdlc_rx_bad_fcs)", "sigrok has no HDLC or SDLC decoder"),
  ("IrDA SIR (test_irda_tx, test_irda_rx, test_irda_rx_minimum_pulse, test_irda_rx_maximum_pulse)", "sigrok has no IrDA decoder; the 3/16-bit pulse coding is not UART levels"),
  ("SENT SAE J2716 (test_sent_tx, test_sent_rx)", "sigrok has no SENT decoder"),
  ("Manchester IEEE 802.3 (test_manchester_10mbit, test_manchester_1mbit, test_ethernet_frame_1mbit)", "sigrok has no Manchester or 10BASE-T decoder"),
  ("Differential Manchester IEEE 802.5 (test_diff_manchester)", "sigrok has no differential Manchester decoder"),
]


PINS_VCD_HEADER = "$timescale 1ps $end\n$scope module tb $end\n"


def derive_vcd(src, dst, derive, scale, held=(), trim=None, tail=None):
  chans = []
  events = []
  with open(src) as f:
    lines = iter(f)
    for line in lines:
      tok = line.split()
      if tok[:1] == ["$var"]:
        chans.append(tok[3])
      elif tok[:1] == ["$enddefinitions"]:
        break
    t = 0
    for line in lines:
      line = line.strip()
      if line.startswith("#"):
        t = int(line[1:])
      elif line:
        events.append((t, line[1:], int(line[0])))
  state = {c: 0 for c in chans}
  waiting = set(held)
  codes = {name: compile(expr, name, "eval") for name, expr in derive.items()}
  last = {}
  t_trim = None
  if trim:
    fall = trim.startswith("!")
    trim = trim.lstrip("!")
    prev = None if fall else 0
    for t, name, v in events:
      if name != trim:
        continue
      if (fall and prev == 1 and v == 0) or (not fall and v != prev):
        t_trim = t
        break
      prev = v
    if t_trim is None:
      t_trim = 0
    events = [(max(t, t_trim) - t_trim, n, v) for t, n, v in events]
  if tail:
    final = {c: 0 for c in chans}
    for _, n, v in events:
      final[n] = v
    t_end = events[-1][0]
    for chan, delay_ps in tail:
      final[chan] = 1 - final[chan]
      events.append((t_end + delay_ps, chan, final[chan]))
  with open(dst, "w") as out:
    out.write(PINS_VCD_HEADER)
    for c in chans + list(derive):
      out.write("$var wire 1 %s %s $end\n" % (c, c))
    out.write("$upscope $end\n$enddefinitions $end\n")
    i = 0
    first = True
    while i < len(events):
      t = events[i][0]
      while i < len(events) and events[i][0] == t:
        state[events[i][1]] = events[i][2]
        if events[i][1] in waiting and events[i][2]:
          waiting.discard(events[i][1])
        i += 1
      cur = dict(state)
      for c in waiting:
        cur[c] = 1
      for name, code in codes.items():
        cur[name] = int(eval(code, {}, dict(cur))) & 1
      changes = [c for c in cur if first or last.get(c) != cur[c]]
      first = False
      if changes:
        ts = t * scale[0] // scale[1] if scale else t
        out.write("#%d\n" % ts + "".join("%d%s\n" % (cur[c], c) for c in changes))
      last = cur


def run_sim(c, reuse):
  work = os.path.join(TEST, "w_" + c["id"])
  os.makedirs(os.path.join(TEST, "vcd"), exist_ok=True)
  pins = os.path.join(TEST, "vcd", c["id"] + ".pins.vcd")
  stamp = pins + ".sec"
  if reuse and os.path.exists(stamp):
    return float(open(stamp).read())
  if not os.path.isdir(work):
    os.makedirs(work)
    for f in os.listdir(TEST):
      if f.endswith(".py") or f in ("Makefile", "tb.v", "requirements.txt"):
        shutil.copy(os.path.join(TEST, f), work)
    os.symlink(os.path.join(TEST, "sram_model"), os.path.join(work, "sram_model"))
  for d in ("src", "sw"):
    if not os.path.exists(os.path.join(TEST, d)):
      os.symlink(os.path.join(ROOT, d), os.path.join(TEST, d))
  env = dict(os.environ, PATH=os.path.join(ROOT, ".venv", "bin") + os.pathsep + os.environ["PATH"])
  cmd = ["make", "-B", "FST=", "SIM_BUILD=sim_build_sigrok", "COCOTB_RESULTS_FILE=results_sigrok.xml",
         "COCOTB_TEST_MODULES=" + c["module"], "COCOTB_TEST_FILTER='%s(?![_a-z0-9])'" % c["test"]]
  t0 = time.time()
  with open(os.path.join(work, "sim.log"), "w") as log:
    r = subprocess.run(cmd, cwd=work, env=env, stdout=log, stderr=subprocess.STDOUT)
  sec = time.time() - t0
  tail = open(os.path.join(work, "sim.log")).read()
  if r.returncode != 0 or "FAIL=0" not in tail or "PASS=1" not in tail:
    raise RuntimeError("simulation did not pass: " + os.path.join(work, "sim.log"))
  subprocess.run([sys.executable, os.path.join(HERE, "vcd_pins.py"), os.path.join(work, "tb.fst"), pins], check=True)
  os.remove(os.path.join(work, "tb.fst"))
  open(stamp, "w").write(str(sec))
  return sec


def decode(c):
  pins = os.path.join(TEST, "vcd", c["id"] + ".pins.vcd")
  vcd = pins
  if c["derive"] or c["scale"] or c["held"] or c["trim"] or c["tail"]:
    vcd = os.path.join(TEST, "vcd", c["id"] + ".d.vcd")
    derive_vcd(pins, vcd, c["derive"], c["scale"], c["held"], c["trim"], c["tail"])
  result = {}
  for label, ann, *dec in c["streams"]:
    args = ["sigrok-cli", "-I", "vcd:downsample=%d" % c["ds"], "-i", vcd, "-P", dec[0] if dec else c["decoders"], "-A", ann]
    p = subprocess.run(args, capture_output=True, text=True)
    with open(os.path.join(OUT, "%s.%s.txt" % (c["id"], label)), "w") as f:
      f.write("# " + " ".join(args) + "\n" + p.stdout + p.stderr)
    items = [l.split(": ", 1)[1] if ": " in l else l for l in p.stdout.splitlines()]
    result[label] = [i for i in items if i not in ("Read", "Write") and not (c["drop"] and c["drop"] in i)]
  return result


def contains(seq, sub):
  n = len(sub)
  return n == 0 or any(seq[i:i + n] == sub for i in range(len(seq) - n + 1))


def post_spi_target(c, got):
  for key in [k for k in got if k.startswith("mosi_")]:
    suffix = key[5:]
    mosi = [t for t in got[key] if t.strip()]
    miso = [t for t in got["reads_" + suffix] if t.strip()]
    got[key] = mosi
    got["reads_" + suffix] = [m.split()[2] for t, m in zip(mosi, miso) if t.startswith("03") and len(t.split()) == 3 and len(m.split()) == 3]
  return got


def match(mode, g, want):
  if mode == "equal":
    return g == want
  if mode == "prefix":
    return g[:len(want)] == want
  if mode == "each":
    pos = 0
    for sub in want:
      hit = next((i for i in range(pos, len(g) - len(sub) + 1) if g[i:i + len(sub)] == sub), None)
      if hit is None:
        return False
      pos = hit + len(sub)
    return True
  return contains(g, want)


def judge(c, got):
  ok = True
  if not c["expected"]:
    return None
  for label, want in c["expected"].items():
    ok = ok and match(c["modes"].get(label, c["mode"]), got[label], want)
  return ok


def short(items, limit=70):
  s = " ".join(items if not items or isinstance(items[0], str) else [x for sub in items for x in sub])
  return s if len(s) <= limit else s[:limit - 3] + "..."


def run_case(c, reuse):
  try:
    sec = run_sim(c, reuse)
    got = decode(c)
    if c["post"] == "spi_target":
      got = post_spi_target(c, got)
    return c, sec, got, None
  except Exception as e:  # report and continue with other cases
    return c, 0, None, str(e)


def main():
  args = sys.argv[1:]
  reuse = "--reuse" in args
  jobs = 6
  if "--jobs" in args:
    jobs = int(args[args.index("--jobs") + 1])
  pats = [a for a in args if not a.startswith("--") and not a.isdigit()]
  sel = [c for c in CASES if not pats or any(p in c["id"] for p in pats)]
  os.makedirs(OUT, exist_ok=True)
  t0 = time.time()
  with ThreadPoolExecutor(jobs) as ex:
    done = list(ex.map(lambda c: run_case(c, reuse), sel))
  rows = []
  total = 0
  for c, sec, got, err in done:
    total += sec
    if err:
      res, dec, exp = "FAIL", "error: " + err, ""
    else:
      j = judge(c, got)
      res = "CHECK" if j is None else "PASS" if j else "FAIL"
      dec = "; ".join("%s: %s" % (k, short(v)) for k, v in got.items())
    exp = "; ".join("%s: %s" % (k, short(v)) for k, v in c["expected"].items())
    rows.append((c["proto"], c["test"], c["decoders"], c["channels"], exp, dec, res, c["note"]))
    print(c["id"], res, "%.0fs" % sec, flush=True)
  with open(os.path.join(HERE, "results.md"), "w") as f:
    f.write("| protocol | test | sigrok decoder | channels | expected | decoded | result | note |\n|---|---|---|---|---|---|---|---|\n")
    for r in rows:
      f.write("| " + " | ".join(x.replace("|", "/") for x in r) + " |\n")
    for proto, why in NO_DECODER:
      f.write("| %s | | none | | | | NO DECODER | %s |\n" % (proto, why))
  print("cases %d, sum of sim time %.0fs, wall %.0fs" % (len(done), total, time.time() - t0))


if __name__ == "__main__":
  main()
