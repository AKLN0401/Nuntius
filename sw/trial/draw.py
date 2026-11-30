#!/usr/bin/env python3
"""Draw the flexibility-trial protocols from a public drand beacon (docs/flexibility_trial.md).

usage: python3 draw.py                 fetch round ROUND from the drand quicknet API and draw
       python3 draw.py <randomness>    draw from a randomness value (hex) obtained elsewhere
"""
import hashlib
import json
import sys
import urllib.request

CHAIN = "52db9ba70e0cc0f6eaf7803dd07447a1f5477735fd3f661792ba94600c84e971"
GENESIS = 1692803367
PERIOD = 3
ROUND = 34331812  # 2026-11-27 17:00:00 UTC
DRAWS = 3

POOL = [
  "am230x", "avr_pdi", "cec", "dcf77", "dsi", "em4100", "em4305", "flexray", "iec", "ir_rc5",
  "ir_rc6", "maple_bus", "mdio", "microwire", "miller", "morse", "qi", "rc_encode", "sda2506",
  "sdcard_sd", "swim", "t55xx", "tdm_audio", "tlc5620", "usb_power_delivery",
]


def fetch(round_no):
  url = f"https://api.drand.sh/{CHAIN}/public/{round_no}"
  with urllib.request.urlopen(url) as r:
    beacon = json.load(r)
  assert beacon["round"] == round_no
  # quicknet is unchained: randomness is defined as SHA-256 of the signature
  assert hashlib.sha256(bytes.fromhex(beacon["signature"])).hexdigest() == beacon["randomness"]
  return beacon["randomness"]


def draw(randomness):
  seed = bytes.fromhex(randomness)
  left = sorted(POOL)
  picks = []
  for i in range(DRAWS):
    h = int.from_bytes(hashlib.sha256(seed + bytes([i])).digest(), "big")
    picks.append(left.pop(h % len(left)))
  return picks


def payload(randomness, name, n=8):
  return hashlib.sha256(bytes.fromhex(randomness) + b"payload" + name.encode()).digest()[:n]


def main():
  randomness = sys.argv[1] if len(sys.argv) > 1 else fetch(ROUND)
  print(f"round {ROUND} at unix {GENESIS + (ROUND - 1) * PERIOD}, randomness {randomness}")
  for name in draw(randomness):
    print(f"{name:20s} payload {payload(randomness, name).hex()}")


if __name__ == "__main__":
  main()
