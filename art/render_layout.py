# Renders docs/img/layout_die.png and docs/img/layout_cat.png from a final GDS.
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

# NWell, Activ, GatPoly, Cont, Metal1, pSD: the transistors and their first wiring.
FEOL = (31, 1, 5, 6, 8, 14)

top = view.cellview(0).layout().top_cell()
view.zoom_box(top.dbbox())
view.save_image("docs/img/layout_die.png", 2000, 1000)

# Placed flip-flops with everything above Metal1 hidden.
ff = next(i for i in top.each_inst() if i.cell.name == "sg13cmos5l_dfrbpq_1")
show(FEOL)
view.zoom_box(ff.dbbox().enlarged(6, 3))
view.save_image("docs/img/layout_cells.png", 1600, 1000)

# One NAND2 cell: two PMOS in the n-well above, two NMOS below.
view.cellview(0).cell_name = "sg13cmos5l_nand2_1"
show(None)
view.zoom_fit()
view.save_image("docs/img/layout_nand2.png", 900, 1200)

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
view.zoom_fit()
view.save_image("docs/img/layout_cat.png", 1000, 1300)
