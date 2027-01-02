# export_mlp.py: write one net from weights.json in hop::learned's text format.
# Usage: export_mlp.py weights.json many out.mlp
import json, sys
w = json.load(open(sys.argv[1]))[sys.argv[2]]
sizes = [len(w["W"][0])] + [len(Wl[0]) for Wl in w["W"]]
f = lambda xs: " ".join(repr(float(x)) for x in xs)
with open(sys.argv[3], "w") as o:
    o.write("hop-learned-mlp 1\n")
    o.write("dt %r\n" % (1 / 60))
    o.write("layers %d %s\n" % (len(w["W"]), " ".join(map(str, sizes))))
    for k, name in [("xm", "in_mean"), ("xs", "in_std"), ("ym", "out_mean"), ("ys", "out_std")]:
        o.write("%s %s\n" % (name, f(w[k])))
    for Wl, bl in zip(w["W"], w["b"]):
        o.write("W %s\n" % f(x for row in Wl for x in row))
        o.write("b %s\n" % f(bl))
print("wrote", sys.argv[3], sizes)
