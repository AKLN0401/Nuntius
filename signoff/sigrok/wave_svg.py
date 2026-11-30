#!/usr/bin/env python3
# Render docs/img/wave_*.svg from RTL simulations (cocotb under Icarus) of the chip pads, decoded with sigrok-cli.
# usage: wave_svg.py [uart i2c spi usb eth]   (cocotb, Icarus and sigrok-cli on PATH, or VENV=<cocotb venv>)
import os
import re
import shutil
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
WORK = os.environ.get("WAVES_DIR", os.path.join(HERE, "waves_work"))
IMG = os.path.join(ROOT, "docs", "img")
VENV = os.environ.get("VENV", "")
CYCLE_PS = 1e12 / 60e6  # 60 MHz clock period: 16666.67 ps
SCALE = (5, 6)  # bench clock is 20 ns; time is rescaled to the 60 MHz design clock
DS = 1000  # sigrok samples at 1 ns

TEXT, MUTED, BOX = "#1a1a1a", "#555555", "#eef1f5"
ACCENTS = ["#0b6bcb", "#c2410c", "#15803d", "#7e22ce"]


def run_sim(test):
  pins = os.path.join(WORK, test + ".pins.vcd")
  if os.path.exists(pins):
    return pins
  work = os.path.join(WORK, "w_" + test)
  os.makedirs(work, exist_ok=True)
  src = os.path.join(ROOT, "test")
  for f in os.listdir(src):
    if f.endswith(".py") or f in ("Makefile", "tb.v", "requirements.txt"):
      shutil.copy(os.path.join(src, f), work)
  for name, target in (("sram_model", os.path.join(src, "sram_model")),):
    if not os.path.exists(os.path.join(work, name)):
      os.symlink(target, os.path.join(work, name))
  for name in ("src", "sw"):
    if not os.path.exists(os.path.join(WORK, name)):
      os.symlink(os.path.join(ROOT, name), os.path.join(WORK, name))
  env = dict(os.environ)
  if VENV:
    env["PATH"] = os.path.join(VENV, "bin") + os.pathsep + env["PATH"]
  cmd = "make -B FST= SIM_BUILD=sim_build_x COCOTB_RESULTS_FILE=r.xml COCOTB_TEST_MODULES=test \"COCOTB_TEST_FILTER='test_%s(?![_a-z0-9])'\"" % test
  with open(os.path.join(work, "sim.log"), "w") as log:
    subprocess.run(cmd, shell=True, cwd=work, env=env, stdout=log, stderr=subprocess.STDOUT, check=True)
  assert "PASS=1" in open(os.path.join(work, "sim.log")).read(), work
  subprocess.run([sys.executable, os.path.join(HERE, "vcd_pins.py"), os.path.join(work, "tb.fst"), pins], check=True)
  os.remove(os.path.join(work, "tb.fst"))
  return pins


def read_pins(path):
  state, events, t = {}, [], 0
  with open(path) as f:
    for line in f:
      line = line.strip()
      if line.startswith("#"):
        t = int(line[1:])
      elif line[:1] in "01" and len(line) > 1:
        events.append((t, line[1:], int(line[0])))
  return events


def derive(events, defs):
  # defs: name -> function of the pin-state dict; returns {name: [(t_scaled_ps, value)]}
  state = {}
  out = {n: [(0, 0)] for n in defs}
  for t, ch, v in events:
    state[ch] = v
    ts = t * SCALE[0] // SCALE[1]
    for n, fn in defs.items():
      nv = fn(lambda c: state.get(c, 0))
      if nv != out[n][-1][1]:
        out[n].append((ts, nv))
  return out


def write_vcd(path, sig):
  last = max(t for e in sig.values() for t, _ in e)
  ev = {}
  for n, edges in sig.items():
    for t, v in edges:
      ev.setdefault(t, []).append((n, v))
  ev.setdefault(last + 5_000_000, []).append(("end", 1))  # lets the decoder flush its last item
  with open(path, "w") as f:
    f.write("$timescale 1ps $end\n$scope module tb $end\n")
    for n in list(sig) + ["end"]:
      f.write("$var wire 1 %s %s $end\n" % (n, n))
    f.write("$upscope $end\n$enddefinitions $end\n")
    ev.setdefault(0, []).extend((n, 0) for n in ["end"])
    for t in sorted(ev):
      f.write("#%d\n" % t + "".join("%d%s\n" % (v, n) for n, v in ev[t]))


def sigrok(vcd, decoders, ann):
  args = ["sigrok-cli", "-I", "vcd:downsample=%d" % DS, "-i", vcd, "-P", decoders, "-A", ann, "--protocol-decoder-samplenum"]
  p = subprocess.run(args, capture_output=True, text=True, check=True)
  out = []
  for line in p.stdout.splitlines():
    m = re.match(r"(\d+)-(\d+) [^:]+: (.*)$", line)
    if m:
      out.append((int(m.group(1)) * DS, int(m.group(2)) * DS, m.group(3)))
  return sorted(a for a in out if a[2] not in ("Read", "Write"))


def level_at(edges, t):
  v = edges[0][1]
  for te, ve in edges:
    if te > t:
      break
    v = ve
  return v


def nice_step(span):
  for k in (1, 2, 5, 10, 20, 50, 100, 200, 500, 1000, 2000, 5000, 10000):
    if span / k <= 9:
      return k
  return 20000


def render(name, title, lanes, rows, t0, t1, caption, decoder_note):
  notes = [CAP] + ([caption] if caption else []) + [decoder_note]
  # lanes: [(label, role, edges)], rows: [(label, [(t_start, t_end, text)])]
  W, LX, PX0, PX1 = 1100, 16, 250, 1070
  lane_h, rows_h = 54, 36
  top = 56
  height = top + lane_h * len(lanes) + rows_h * len(rows) + 56 + 17 * len(notes)
  span = t1 - t0
  x = lambda t: PX0 + (t - t0) / span * (PX1 - PX0)
  s = ['<svg xmlns="http://www.w3.org/2000/svg" width="%d" height="%d" viewBox="0 0 %d %d" data-t0-ps="%d" data-t1-ps="%d" font-family="Menlo, Consolas, \'DejaVu Sans Mono\', monospace" font-size="13">' % (W, height, W, height, t0, t1),
       '<rect width="100%" height="100%" fill="#ffffff"/>',
       '<text x="%d" y="26" font-size="15" font-weight="bold" fill="%s">%s</text>' % (LX, TEXT, title)]
  y = top
  for i, (label, role, edges) in enumerate(lanes):
    col = ACCENTS[i % len(ACCENTS)]
    hi, lo = y + 8, y + 36
    pts = []
    n_edges = 0
    v = level_at(edges, t0)
    pts.append((PX0, hi if v else lo))
    for te, ve in edges:
      if t0 < te < t1:
        pts += [(x(te), hi if v else lo), (x(te), hi if ve else lo)]
        v = ve
        n_edges += 1
    pts.append((PX1, hi if v else lo))
    s.append('<text x="%d" y="%d" fill="%s" font-weight="bold">%s</text>' % (LX, y + 24, col, label))
    s.append('<text x="%d" y="%d" fill="%s">%s</text>' % (LX, y + 41, MUTED, role))
    s.append('<line x1="%d" y1="%d" x2="%d" y2="%d" stroke="#d0d4da" stroke-dasharray="2 4"/>' % (PX0, lo, PX1, lo))
    s.append('<polyline data-signal="%s" data-edges="%d" fill="none" stroke="%s" stroke-width="2" stroke-linejoin="miter" points="%s"/>' % (label, n_edges, col, " ".join("%.1f,%d" % p for p in pts)))
    y += lane_h
  for label, anns in rows:
    s.append('<text x="%d" y="%d" fill="%s">%s</text>' % (LX, y + 22, MUTED, label))
    for k, (a, b, text) in enumerate(anns):
      if b < t0 or a > t1:
        continue
      xa, xb = max(x(a), PX0), min(x(b), PX1)
      if xb - xa < 14:
        xa, xb = xa - 7, xa + 7
      s.append('<rect x="%.1f" y="%d" width="%.1f" height="26" rx="3" fill="%s" stroke="%s"/>' % (xa, y + 4, max(xb - xa, 1), BOX if k % 2 else "#dfe6ee", MUTED))
      if xb - xa > 7.8 * len(text) + 4:
        s.append('<text data-ann="%s" x="%.1f" y="%d" text-anchor="middle" fill="%s">%s</text>' % (text, (xa + xb) / 2, y + 22, TEXT, text))
      else:
        s.append('<text data-ann="%s" x="%.1f" y="%d" text-anchor="middle" font-size="13" fill="%s"></text>' % (text, (xa + xb) / 2, y + 22, TEXT))
    y += rows_h
  ay = y + 6
  s.append('<line x1="%d" y1="%d" x2="%d" y2="%d" stroke="%s"/>' % (PX0, ay, PX1, ay, TEXT))
  step = nice_step(span / CYCLE_PS)
  c = 0
  while c * CYCLE_PS <= span:
    xc = x(t0 + c * CYCLE_PS)
    s.append('<line x1="%.1f" y1="%d" x2="%.1f" y2="%d" stroke="%s"/>' % (xc, ay, xc, ay + 5, TEXT))
    s.append('<text x="%.1f" y="%d" text-anchor="middle" fill="%s">%d</text>' % (xc, ay + 20, TEXT, c))
    s.append('<text x="%.1f" y="%d" text-anchor="middle" fill="%s">%.2f</text>' % (xc, ay + 36, MUTED, c * CYCLE_PS / 1e6))
    c += step
  s.append('<text x="%d" y="%d" fill="%s">clock cycles</text>' % (LX, ay + 20, TEXT))
  s.append('<text x="%d" y="%d" fill="%s">microseconds</text>' % (LX, ay + 36, MUTED))
  for k, note in enumerate(notes):
    s.append('<text x="%d" y="%d" fill="%s">%s</text>' % (LX, height - 8 - 17 * (len(notes) - 1 - k), MUTED, note))
  s.append('<text x="%d" y="%d" text-anchor="end" fill="%s">© 2026 Khoi Nguyen</text>' % (W - LX, height - 8, MUTED))
  s.append("</svg>")
  path = os.path.join(IMG, "wave_%s.svg" % name)
  with open(path, "w") as f:
    f.write("\n".join(s) + "\n")
  print(path, os.path.getsize(path), "bytes")


CAP = "Time is scaled to the chip's 60 MHz clock (1 cycle = 16.667 ns; the simulation clock is 20 ns). Origin = window start."


def make(name, test, defs, decoders, ann, pad_ns=1500):
  pins = run_sim(test)
  sig = derive(read_pins(pins), defs)
  vcd = os.path.join(WORK, name + ".d.vcd")
  write_vcd(vcd, sig)
  return sig, sigrok(vcd, decoders, ann)


def uart():
  sig, an = make("uart", "uart_tx_115200", {"tx": lambda g: g("o0")}, "uart:rx=tx:baudrate=115385", "uart=rx-data:rx-start:rx-data-bits")
  st = an[0]
  bits = [a for a in an if a[2] in ("0", "1")][:8]
  byte = [a for a in an if len(a[2]) == 2 and a[2] != "0"][0]
  assert (st[2], byte[2], "".join(b[2] for b in bits)) == ("Start bit", "A5", "10100101"), an[:10]
  bit = bits[0][1] - bits[0][0]
  anns = [(st[0], st[1], "S"), (byte[0], byte[1], "A5")]
  t0, t1 = st[0] - 6 * CYCLE_PS, byte[1] + bit + 6 * CYCLE_PS
  render("uart", "UART 8N1 at 115200 baud, byte 0xA5 transmitted by the chip: RTL simulation of Nuntius",
         [("uo[0]  TX", "UART transmit pad", sig["tx"])], [("data bits", bits), ("sigrok uart", anns)], t0, t1,
         "S = start bit; data bits LSB first, then the stop bit.", "Test test_uart_tx_115200 (first of 4 bytes); decoded with sigrok-cli (uart decoder).")
  return an


def i2c():
  sig, an = make("i2c", "i2c_400khz", {"scl": lambda g: g("u1"), "sda": lambda g: g("u0")}, "i2c:scl=scl:sda=sda",
                 "i2c=start:repeat-start:stop:address-read:address-write:data-read:data-write:ack:nack")
  assert [a[2] for a in an[:7]] == ["Start", "Address write: 50", "ACK", "Data write: 12", "ACK", "Data write: 34", "ACK"], an[:7]
  end = an[6][1]
  anns = [(a, b, {"Start": "S"}.get(x, x.replace("Address write: ", "W ").replace("Data write: ", "")).replace("ACK", "A")) for a, b, x in an[:7]]
  t0, t1 = an[0][0] - 8 * CYCLE_PS, end + 8 * CYCLE_PS
  render("i2c", "I2C master at 400 kHz, write 0x12 0x34 to address 0x50: RTL simulation of Nuntius",
         [("uio[1]  SCL", "I2C clock (bus)", sig["scl"]), ("uio[0]  SDA", "I2C data (bus)", sig["sda"])], [("sigrok i2c", anns)], t0, t1,
         "S = START, W 50 = address 0x50 write, bare hex = data byte, A = ACK.", "Test test_i2c_400khz (first transaction); decoded with sigrok-cli (i2c decoder).")
  return an


def spi():
  sig, an = make("spi", "spi_master_mode0", {"cs": lambda g: g("o2"), "clk": lambda g: g("o1"), "mosi": lambda g: g("o0"), "miso": lambda g: g("i3")},
                 "spi:clk=clk:mosi=mosi:miso=miso:cs=cs:cpol=0:cpha=0", "spi=mosi-data:miso-data")
  mosi_a = [a for a in an if a[2] == "A5"][0]
  miso_a = [a for a in an if a[2] == "5A"][0]
  assert mosi_a[:2] == miso_a[:2], an[:4]
  fall = [t for t, v in sig["cs"] if v == 0 and t < mosi_a[0]][-1]
  t0, t1 = fall - 6 * CYCLE_PS, mosi_a[1] + 6 * CYCLE_PS
  render("spi", "SPI master mode 0: byte 0xA5 out, 0x5A in, RTL simulation of Nuntius",
         [("uo[2]  CS", "chip select, active low", sig["cs"]), ("uo[1]  SCK", "serial clock", sig["clk"]),
          ("uo[0]  MOSI", "master out", sig["mosi"]), ("ui[3]  MISO", "master in (bench drives)", sig["miso"])],
         [("MOSI byte", [mosi_a]), ("MISO byte", [miso_a])], t0, t1,
         None, "Test test_spi_master_mode0 (first byte of 5); decoded with sigrok-cli (spi decoder, mode 0).")
  return an


def usb():
  sig, an = make("usb", "usb_tx", {"dp": lambda g: g("b0") & g("e0"), "dm": lambda g: g("b1") | (1 - g("e1"))},
                 "usb_signalling:dp=dp:dm=dm:signalling=low-speed,usb_packet:signalling=low-speed",
                 "usb_packet=sync-ok:sync-err:pid:data:crc16-ok:crc16-err")
  assert an[0][2].startswith("SYNC") and an[1][2] == "PID: DATA0", an[:2]
  pkt = [a for a in an if not a[2].startswith("DATA0 [")]
  assert [a[2] for a in pkt[2:10]] == ["Databyte: %02X" % b for b in (0x00, 0xFF, 0xFF, 0x7E, 0x01, 0x80, 0xFC, 0x55)], pkt
  short = lambda x: {"SYNC: 00000001": "SYNC"}.get(x, x.replace("PID: ", "").replace("Databyte: ", "").replace("CRC16: ", "CRC16 "))
  anns = [(a, b, short(x)) for a, b, x in pkt]
  t0, t1 = pkt[0][0] - 8 * CYCLE_PS, pkt[-1][1] + 12 * CYCLE_PS
  render("usb", "USB low-speed DATA0 packet (1.5 Mbit/s signalling, NRZI) sent by the chip: RTL simulation of Nuntius",
         [("uio[0]  D+", "USB D+ (driven when oe=1)", sig["dp"]), ("uio[1]  D-", "USB D- (J when released)", sig["dm"])], [("sigrok usb", anns)], t0, t1,
         None, "Test test_usb_tx; decoded with sigrok-cli (usb_signalling + usb_packet decoders).")
  return an


def eth():
  pins = run_sim("manchester_10mbit")
  d = derive(read_pins(pins), {"m": lambda g: g("b0"), "oe": lambda g: g("e0")})
  sig = d["m"]
  half = 3 * CYCLE_PS
  start = d["oe"][1][0] + half  # the pad is enabled one idle half bit before the first bit
  bits = [level_at(sig, start + (k + 0.75) * 2 * half) for k in range(8 * 14)]
  frame = [sum(bits[8 * i + j] << j for j in range(8)) for i in range(14)]
  assert frame[:12] == [0x55] * 7 + [0xD5, 0xDE, 0xAD, 0xBE, 0xEF], [hex(b) for b in frame]
  first = 5
  a = start + first * 8 * 2 * half
  names = {7: "D5 SFD"}
  byte_anns = [(start + i * 16 * half, start + (i + 1) * 16 * half, names.get(i, "%02X" % frame[i])) for i in range(first, 10)]
  bit_anns = [(start + k * 2 * half, start + (k + 1) * 2 * half, str(bits[k])) for k in range(8 * first, 8 * 10)]
  render("eth", "10 Mbit/s Manchester (10BASE-T line code): end of preamble, SFD, first payload bytes; RTL simulation of Nuntius",
         [("uio[0]  TX", "Manchester line (pad)", sig)], [("bits, LSB first", bit_anns), ("bytes", byte_anns)], a - 2 * half, a + 5 * 16 * half + 2 * half,
         None, "Test test_manchester_10mbit; no sigrok decoder; bits read from the VCD by wave_svg.py.")
  return frame


if __name__ == "__main__":
  os.makedirs(IMG, exist_ok=True)
  for n in sys.argv[1:] or ["uart", "i2c", "spi", "usb", "eth"]:
    globals()[n]()
