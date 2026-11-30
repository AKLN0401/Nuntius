#!/usr/bin/env python3
# Die picture: art/cat.jpg -> art/cat_bits.txt (one row per line, "1" = metal), read by make_art.py.
# Uses macOS sips to crop and scale the photo; the rest is the standard library.
import os
import struct
import subprocess
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
WIDTH = 200
CROP = (1560, 1000, 130, 50)  # height, width, y offset, x offset, in photo pixels


def read_bmp(path):
  d = open(path, "rb").read()
  off = struct.unpack_from("<I", d, 10)[0]
  w, h = struct.unpack_from("<ii", d, 18)
  step = struct.unpack_from("<H", d, 28)[0] // 8
  row = (w * step + 3) & ~3
  rows = []
  for r in range(abs(h)):
    base = off + r * row
    rows.append([0.299 * d[base + c * step + 2] + 0.587 * d[base + c * step + 1] + 0.114 * d[base + c * step]
                 for c in range(w)])
  if h > 0:
    rows.reverse()
  return rows


def sharpen(g, k):
  h, w = len(g), len(g[0])
  out = [r[:] for r in g]
  for y in range(1, h - 1):
    for x in range(1, w - 1):
      blur = (g[y - 1][x] + g[y + 1][x] + g[y][x - 1] + g[y][x + 1]) / 4
      out[y][x] = g[y][x] + k * (g[y][x] - blur)
  return out


def dither(g):
  g = sharpen(g, 1.5)
  flat = sorted(v for r in g for v in r)
  lo, hi = flat[len(flat) // 20], flat[-len(flat) // 20]
  g = [[255 * (min(1.0, max(0.0, (v - lo) / (hi - lo))) ** 1.4) for v in r] for r in g]
  h, w = len(g), len(g[0])
  out = [[0] * w for _ in range(h)]
  for y in range(h):
    for x in range(w):
      old = g[y][x]
      new = 255.0 if old >= 128 else 0.0
      out[y][x] = 1 if new else 0
      e = old - new
      if x + 1 < w:
        g[y][x + 1] += e * 7 / 16
      if y + 1 < h:
        if x > 0:
          g[y + 1][x - 1] += e * 3 / 16
        g[y + 1][x] += e * 5 / 16
        if x + 1 < w:
          g[y + 1][x + 1] += e / 16
  return out


with tempfile.TemporaryDirectory() as tmp:
  crop, bmp = os.path.join(tmp, "crop.jpg"), os.path.join(tmp, "cat.bmp")
  h, w, oy, ox = CROP
  subprocess.run(["sips", "--cropToHeightWidth", str(h), str(w), "--cropOffset", str(oy), str(ox),
                  os.path.join(HERE, "cat.jpg"), "--out", crop], check=True, capture_output=True)
  subprocess.run(["sips", "-s", "format", "bmp", "--resampleWidth", str(WIDTH), crop, "--out", bmp],
                 check=True, capture_output=True)
  bits = dither(read_bmp(bmp))

# A one-pixel hole every HOLE pixels keeps every solid Metal2 patch under the 30 um width above which the IHP
# deck requires slits (Slt.c.M2).
HOLE = 12
for y in range(HOLE // 2, len(bits), HOLE):
  for x in range(HOLE // 2, len(bits[0]), HOLE):
    bits[y][x] = 0

with open(os.path.join(HERE, "cat_bits.txt"), "w") as f:
  for r in bits:
    f.write("".join(str(b) for b in r) + "\n")
print(f"{len(bits[0])} x {len(bits)} pixels, {sum(map(sum, bits)) / (len(bits) * len(bits[0])):.1%} metal")
