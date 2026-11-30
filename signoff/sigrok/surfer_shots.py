#!/usr/bin/env python3
# Screenshots of the protocol tests in the Surfer waveform viewer (macOS: needs Screen Recording for the terminal).
# usage: surfer_shots.py <dir with <test>/tb.fst> [test ...]   -> docs/img/surfer_<test>.png
# Surfer connects to this script over its waveform control protocol (WCP); the script adds signals, zooms, and captures.
import json
import os
import socket
import subprocess
import sys
import tempfile
import time

HERE = os.path.dirname(os.path.abspath(__file__))
IMG = os.path.join(os.path.dirname(os.path.dirname(HERE)), "docs", "img")
PC = "tb.user_project.u_engine0.pc_q"

# Window per test in simulation time (ps, 20 ns bench clock): one complete transaction each.
SHOTS = {
  "uart_tx_115200": (221299200, 325539600, ["tb.uo_0", PC]),
  "i2c_400khz": (674150000, 820068400, ["tb.uio_oe_1", "tb.uio_in_1", "tb.uio_oe_0", "tb.uio_in_0", PC]),
  "spi_master_mode0": (340020000, 351060000, ["tb.uo_2", "tb.uo_1", "tb.uo_0", "tb.ui_in_3", PC]),
  "usb_tx": (2075139199, 2155530000, ["tb.uio_out_0", "tb.uio_out_1", "tb.uio_oe_0", PC]),
  "manchester_10mbit": (1612100000, 1617140000, ["tb.uio_out_0", PC]),
}

WINID = r'''
import CoreGraphics
let l = CGWindowListCopyWindowInfo([.optionOnScreenOnly], kCGNullWindowID) as! [[String: Any]]
for w in l { if (w["kCGWindowOwnerName"] as? String ?? "").lowercased().contains("surfer") {
  let b = w["kCGWindowBounds"] as! [String: Any]; print(b["X"]!, b["Y"]!, b["Width"]!); break } }
'''


def send(conn, msg):
  conn.sendall(json.dumps(msg).encode() + b"\0")


def recv(conn, buf):
  while b"\0" not in buf[0]:
    data = conn.recv(65536)
    assert data, "Surfer closed the connection"
    buf[0] += data
  msg, buf[0] = buf[0].split(b"\0", 1)
  return json.loads(msg)


def shot(root, test):
  t0, t1, signals = SHOTS[test]
  srv = socket.socket()
  srv.bind(("127.0.0.1", 0))
  srv.listen(1)
  port = srv.getsockname()[1]
  proc = subprocess.Popen(["surfer", os.path.join(root, test, "tb.fst"), "--wcp-initiate", str(port)],
                          stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
  srv.settimeout(60)
  conn, _ = srv.accept()
  buf = [b""]
  send(conn, {"type": "greeting", "version": "0", "commands": []})
  print(test, "greeting:", recv(conn, buf).get("type"))
  time.sleep(3)  # let the waveform finish loading
  send(conn, {"type": "command", "command": "add_variables", "variables": signals})
  print(test, "add:", recv(conn, buf))
  send(conn, {"type": "command", "command": "set_viewport_range", "start": t0, "end": t1})
  print(test, "viewport:", recv(conn, buf))
  time.sleep(2)
  with tempfile.NamedTemporaryFile("w", suffix=".swift") as f:
    f.write(WINID)
    f.flush()
    win = subprocess.run(["swift", f.name], capture_output=True, text=True).stdout.strip()
  x, y, w = win.split()
  out = os.path.join(IMG, "surfer_%s.png" % test)
  # Capture the window's top part only: title bar, toolbar, time axis, and the signal rows.
  rows = 125 + 22 * len(signals) + 20
  subprocess.run(["screencapture", "-x", "-R", "%s,%s,%s,%d" % (x, y, w, rows), out], check=True)
  proc.terminate()
  proc.wait()
  print(test, "->", out)


for t in sys.argv[2:] or list(SHOTS):
  shot(sys.argv[1], t)
