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

top = view.cellview(0).layout().top_cell()
view.zoom_box(top.dbbox())
view.save_image("docs/img/layout_die.png", 2000, 1000)

# The cat cell alone: in the full chip the routing above it hides the picture.
view.cellview(0).cell_name = "nuntius_cat"
it = view.begin_layers()
while not it.at_end():
  lp = it.current()
  lp.visible = lp.source_layer == 10 or lp.source_layer == 30
  view.set_layer_properties(it, lp)
  it.next()
view.zoom_fit()
view.save_image("docs/img/layout_cat.png", 1000, 1300)
