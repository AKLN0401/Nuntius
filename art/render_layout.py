# Renders the watermarked docs/img/layout_{die,cells,nand2,cat}.png from a final GDS.
# klayout -b -r art/render_layout.py -rd gds=<final.gds> -rd lyp=<sg13cmos5l.lyp>
import pya

view = pya.LayoutView()
view.load_layout(gds, 0)
view.load_layer_props(lyp)
view.max_hier()
view.set_config("background-color", "#000000")
view.set_config("grid-visible", "false")
view.set_config("text-visible", "false")

def show(layers):
  it = view.begin_layers()
  while not it.at_end():
    lp = it.current()
    lp.visible = layers is None or lp.source_layer in layers
    view.set_layer_properties(it, lp)
    it.next()

IHP = "Standard cells: IHP PDK Authors, Apache License 2.0"

def mark(path, lines):
  img = pya.QImage(path)
  px = max(14, img.height() // 40)
  p = pya.QPainter(img)
  f = pya.QFont("Helvetica")
  f.setPixelSize(px)
  p.setFont(f)
  m = px // 2
  text = "\n".join(lines)
  # 0x42 = AlignRight | AlignBottom
  box = pya.QFontMetrics(f).boundingRect(pya.QRect(0, 0, img.width() - 2 * m, img.height() - 2 * m), 0x42, text)
  p.fillRect(box.adjusted(-m, -m // 2, m, m // 2), pya.QColor(0, 0, 0, 170))
  p.setPen(pya.QColor(255, 255, 255, 220))
  p.drawText(box, 0x42, text)
  p.end()
  img.save(path)

def save(path, w, h, lines):
  view.save_image(path, w, h)
  mark(path, lines)

# NWell, Activ, GatPoly, Cont, Metal1, pSD: the transistors and their first wiring.
FEOL = (31, 1, 5, 6, 8, 14)

top = view.cellview(0).layout().top_cell()
view.zoom_box(top.dbbox())
save("docs/img/layout_die.png", 2000, 1000, ["© 2026 Khoi Nguyen"])

# Placed flip-flops with everything above Metal1 hidden.
ff = next(i for i in top.each_inst() if i.cell.name == "sg13cmos5l_dfrbpq_1")
show(FEOL)
view.zoom_box(ff.dbbox().enlarged(6, 3))
save("docs/img/layout_cells.png", 1600, 1000, ["© 2026 Khoi Nguyen", IHP])

# One NAND2 cell: two PMOS in the n-well above, two NMOS below.
view.cellview(0).cell_name = "sg13cmos5l_nand2_1"
show(None)
view.zoom_fit()
save("docs/img/layout_nand2.png", 900, 1200, ["© 2026 Khoi Nguyen", IHP])

# The cat cell alone: in the full chip the routing above it hides the picture.
view.cellview(0).cell_name = "nuntius_cat"
show((10, 30))
it = view.begin_layers()
while not it.at_end():
  lp = it.current()
  if lp.source_layer in (10, 30):
    c = 0xe08a4a if lp.source_layer == 10 else 0xf2c14e
    lp.fill_color = c
    lp.frame_color = c
    lp.dither_pattern = 0
    view.set_layer_properties(it, lp)
  it.next()
view.set_config("background-color", "#0d1b2a")
b = view.cellview(0).cell.dbbox()
# Room under the name so the watermark does not cover it.
box = pya.DBox(b.left - 0.04 * b.width(), b.bottom - 0.08 * b.height(), b.right + 0.04 * b.width(), b.top + 0.02 * b.height())
view.zoom_box(box)
save("docs/img/layout_cat.png", 1000, int(1000 * box.height() / box.width()), ["© 2026 Khoi Nguyen"])
