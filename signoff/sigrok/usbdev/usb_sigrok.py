import sys, subprocess
src, dst, tmax = sys.argv[1], sys.argv[2], int(float(sys.argv[3]))
ids = {'"': "out", "#": "oe", "(": "in"}
val = {"out": 0, "oe": 0, "in": 0}
last = (None, None)
with open(src) as f, open(dst, "w") as o:
  for line in f:
    if line.startswith("$enddefinitions"):
      break
  o.write("$timescale 1ps $end\n$scope module tb $end\n$var wire 1 p dp $end\n$var wire 1 m dm $end\n$upscope $end\n$enddefinitions $end\n")
  t = 0
  pending = False
  def emit():
    global last
    dp = (val["out"] & 1) if val["oe"] & 1 else (val["in"] & 1)
    dm = ((val["out"] >> 1) & 1) if val["oe"] & 2 else ((val["in"] >> 1) & 1)
    if (dp, dm) != last:
      o.write("#%d\n%dp\n%dm\n" % (t * 5 // 6, dp, dm))
      last = (dp, dm)
  for line in f:
    if line[0] == "#":
      if pending:
        emit(); pending = False
      t = int(line[1:])
      if t > tmax:
        break
    elif line[0] == "b":
      v, i = line.split()
      if i in ids:
        s = v[1:].replace("x", "0").replace("z", "0")
        val[ids[i]] = int(s, 2)
        pending = True
