# Die art for Nuntius: writes src/art/nuntius_art.{gds,lef} (text, Metal3) and src/art/nuntius_cat.{gds,lef}
# (picture on Metal2 with the designer's name under it on Metal3), pinless macros with no logic.
# Run inside the LibreLane Nix shell: klayout -b -r art/make_art.py
# The text uses a 5x7 pixel font and the picture art/cat_bits.txt (from art/cat_bits.py), so every edge is
# Manhattan (the IHP deck rejects 45-degree edges). Each pixel box overlaps its neighbours by 0.25 um per side so
# that diagonal pixels join with a 0.5 um neck instead of touching at a point.
# The picture is on Metal2 because a horizontal-layer block at the die centre would leave horizontal routes only
# Metal1; Metal4 still crosses a Metal2 block.
import os
import pya

TEXT = "NUNTIUS  JS PROTOCOL EMULATOR CHALLENGE 2027"
NAME = "KHOI NGUYEN"
TEXT_PITCH = 3200  # pixel pitch, dbu (1 nm)
CAT_PITCH = 1350
GROW = 250
MARGIN = 2000
METAL2 = (10, 0)
METAL3 = (30, 0)
ACTIV_FILLER = (1, 22)
METAL1_FILLER = (8, 22)
PR_BOUNDARY = (189, 4)  # LibreLane reads the macro outline from this layer at Magic stream-out
HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "..", "src", "art")

FONT = {
  "A": ["01110", "10001", "10001", "11111", "10001", "10001", "10001"],
  "C": ["01110", "10001", "10000", "10000", "10000", "10001", "01110"],
  "E": ["11111", "10000", "10000", "11110", "10000", "10000", "11111"],
  "G": ["01110", "10001", "10000", "10111", "10001", "10001", "01111"],
  "H": ["10001", "10001", "10001", "11111", "10001", "10001", "10001"],
  "I": ["01110", "00100", "00100", "00100", "00100", "00100", "01110"],
  "J": ["00111", "00010", "00010", "00010", "00010", "10010", "01100"],
  "K": ["10001", "10010", "10100", "11000", "10100", "10010", "10001"],
  "L": ["10000", "10000", "10000", "10000", "10000", "10000", "11111"],
  "M": ["10001", "11011", "10101", "10101", "10001", "10001", "10001"],
  "N": ["10001", "10001", "11001", "10101", "10011", "10001", "10001"],
  "O": ["01110", "10001", "10001", "10001", "10001", "10001", "01110"],
  "P": ["11110", "10001", "10001", "11110", "10000", "10000", "10000"],
  "R": ["11110", "10001", "10001", "11110", "10100", "10010", "10001"],
  "S": ["01111", "10000", "10000", "01110", "00001", "00001", "11110"],
  "T": ["11111", "00100", "00100", "00100", "00100", "00100", "00100"],
  "U": ["10001", "10001", "10001", "10001", "10001", "10001", "01110"],
  "Y": ["10001", "10001", "01010", "00100", "00100", "00100", "00100"],
  "0": ["01110", "10001", "10011", "10101", "11001", "10001", "01110"],
  "2": ["01110", "10001", "00001", "00010", "00100", "01000", "11111"],
  "7": ["11111", "00001", "00010", "00100", "01000", "01000", "01000"],
  " ": ["00000"] * 7,
}


def pixels(bits, pitch):
  region = pya.Region()
  rows = len(bits)
  for row, line in enumerate(bits):
    for col, bit in enumerate(line):
      if bit == "1":
        x = MARGIN + col * pitch
        y = MARGIN + (rows - 1 - row) * pitch
        region.insert(pya.Box(x - GROW, y - GROW, x + pitch + GROW, y + pitch + GROW))
  region.merge()
  # A GDS record length is 16 bits and readers treat it as signed, so a polygon stays under about 4,000 points.
  region.break_(4000, 0.0)
  return region


def fill(w, h, size_x, size_y, space):
  region = pya.Region()
  for x in range(MARGIN, w - MARGIN - size_x + 1, size_x + space):
    for y in range(MARGIN, h - MARGIN - size_y + 1, size_y + space):
      region.insert(pya.Box(x, y, x + size_x, y + size_y))
  return region


def write_macro(name, shapes, obs, w, h):
  layout = pya.Layout()
  layout.dbu = 0.001
  cell = layout.create_cell(name)
  for region, layer in shapes:
    cell.shapes(layout.layer(*layer)).insert(region)
  cell.shapes(layout.layer(*PR_BOUNDARY)).insert(pya.Box(0, 0, w, h))
  layout.write(os.path.join(OUT, name + ".gds"))
  obs_text = "".join(f"""    LAYER {layer_name} ;
      RECT {b.left / 1000:.3f} {b.bottom / 1000:.3f} {b.right / 1000:.3f} {b.top / 1000:.3f} ;
""" for layer_name, b in obs)
  with open(os.path.join(OUT, name + ".lef"), "w") as f:
    f.write(f"""VERSION 5.8 ;
BUSBITCHARS "[]" ;
DIVIDERCHAR "/" ;
MACRO {name}
  CLASS BLOCK ;
  ORIGIN 0 0 ;
  FOREIGN {name} 0 0 ;
  SIZE {w / 1000:.3f} BY {h / 1000:.3f} ;
  SYMMETRY X Y ;
  OBS
{obs_text}  END
END {name}
END LIBRARY
""")
  print(f"{name} {w / 1000:.3f} x {h / 1000:.3f} um, {sum(r.count() for r, _ in shapes)} polygons")


def text_bits(text):
  return ["".join(FONT[ch][row] + "0" for ch in text)[:-1] for row in range(7)]


bits = text_bits(TEXT)
w, h = 2 * MARGIN + len(bits[0]) * TEXT_PITCH, 2 * MARGIN + 7 * TEXT_PITCH
write_macro("nuntius_art", [(pixels(bits, TEXT_PITCH), METAL3)], [("Metal3", pya.Box(0, 0, w, h))], w, h)

# The picture and the name share one block: a separate name block between the picture and the text cost 0.87 ns
# of slow-corner setup slack. The name is on Metal3, so Metal3 routes still cross the picture.
# The block holds no standard cells, so it carries Activ:filler and Metal1:filler to keep the chip's global Activ
# and Metal1 densities above their 35 % minimums (AFil.g, M1.j). Signals route on Metal2 and above, so the Metal1
# obstruction costs no routing.
NAME_GAP = 6000
cat_bits = open(os.path.join(HERE, "cat_bits.txt")).read().split()
cat_w = 2 * MARGIN + len(cat_bits[0]) * CAT_PITCH
cat_h = 2 * MARGIN + len(cat_bits) * CAT_PITCH
name = text_bits(NAME)
name_w, name_h = 2 * MARGIN + len(name[0]) * TEXT_PITCH, 2 * MARGIN + 7 * TEXT_PITCH
name_x = (cat_w - name_w) // 2
cat_y = name_h + NAME_GAP
w, h = cat_w, cat_y + cat_h
write_macro("nuntius_cat",
            [(pixels(cat_bits, CAT_PITCH).moved(0, cat_y), METAL2), (pixels(name, TEXT_PITCH).moved(name_x, 0), METAL3),
             (fill(w, h, 3000, 3000, 1500), ACTIV_FILLER), (fill(w, h, 5000, 2000, 1200), METAL1_FILLER)],
            [("Metal1", pya.Box(0, 0, w, h)), ("Metal2", pya.Box(0, cat_y, w, h)),
             ("Metal3", pya.Box(name_x, 0, name_x + name_w, name_h))],
            w, h)
