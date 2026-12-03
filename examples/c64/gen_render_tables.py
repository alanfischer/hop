#!/usr/bin/env python3
"""Writes render_tables.h: the C64 renderer's camera and everything about the picture
that doesn't move, worked out here in floating point once.

The camera is fixed, so:
  - the room and the trigger pad are lines in screen coordinates, drawn once;
  - each body's outline is a constant 2D shape, since lite bodies don't rotate: only
    its size changes with depth. The outline is stored at a base size in half pixels
    and scaled per body by a byte, from a table indexed by the body's depth.
  - the runtime projects one point per body (camera constants below, in fixed12).

Shapes mirror bounce_scene.h; change both together.

    python3 gen_render_tables.py > render_tables.h
"""
import math
import itertools
import sys

# -- camera (hop's z is up) ----------------------------------------------------
TARGET = (0.0, 0.0, 2.9)
AZIMUTH = math.radians(-62)    # where the eye is, around +z from +x
ELEVATION = math.radians(24)
DISTANCE = 17.0
W, H = 256, 200                # viewport: bitmap columns 4..35, all 200 rows
MARGIN = 3                     # pixels kept clear around the room
IMAGE_SCALE = 0.9              # the room drawn this much smaller than the viewport allows,
                               # so the leash and the box fit a sprite each (see below)

def sub(a, b): return tuple(x - y for x, y in zip(a, b))
def dot(a, b): return sum(x * y for x, y in zip(a, b))
def cross(a, b): return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])
def norm(a):
	l = math.sqrt(dot(a, a))
	return tuple(x / l for x in a)

ce = math.cos(ELEVATION)
EYE = (TARGET[0] + DISTANCE * ce * math.cos(AZIMUTH), TARGET[1] + DISTANCE * ce * math.sin(AZIMUTH),
	TARGET[2] + DISTANCE * math.sin(ELEVATION))
FWD = norm(sub(TARGET, EYE))
RIGHT = norm(cross(FWD, (0, 0, 1)))
UP = cross(RIGHT, FWD)

def cam(p):
	d = sub(p, EYE)
	return dot(d, RIGHT), dot(d, UP), dot(d, FWD)

ROOM = [(x, y, z) for x in (-3, 3) for y in (-3, 3) for z in (0, 6)]

# Scale and center so the room fills the viewport.
proj1 = [(c[0] / c[2], c[1] / c[2]) for c in map(cam, ROOM)]
x_lo, x_hi = min(p[0] for p in proj1), max(p[0] for p in proj1)
y_lo, y_hi = min(p[1] for p in proj1), max(p[1] for p in proj1)
F = IMAGE_SCALE * min((W - 1 - 2 * MARGIN) / (x_hi - x_lo), (H - 1 - 2 * MARGIN) / (y_hi - y_lo))
CX = (W - 1) / 2 - F * (x_lo + x_hi) / 2
CY = (H - 1) / 2 + F * (y_lo + y_hi) / 2

def screen(p):
	x, y, z = cam(p)
	return CX + F * x / z, CY - F * y / z

# -- depth table -------------------------------------------------------------------
# A body's depth picks its scale: index (Z.raw - Z0) >> 8, 1/16 m a step.
depths = [cam(c)[2] for c in ROOM]
Z_LO = math.floor((min(depths) - 0.6) * 16) / 16
Z_HI = max(depths) + 0.6
NZ = int(math.ceil((Z_HI - Z_LO) * 16))
inv = [F / (Z_LO + (i + 0.5) / 16) for i in range(NZ)]
BASE = inv[0] * 256 / 255       # outlines are stored at this many pixels per metre
SCALE = [round(255 * v / inv[0]) for v in inv]

def raw(v): return int(round(v * 4096))

# -- shapes ------------------------------------------------------------------------
# Each: list of 2D vertices (camera right, camera up; metres) and edges (a, b). The
# line drawer leaves out each line's first pixel, so that XOR-drawn outlines don't
# cancel at shared corners: every vertex must end an odd number of edges.

def project_offset(o): return dot(o, RIGHT), dot(o, UP)

def orient(nverts, edges):
	"""Direct the edges so every vertex ends an odd number of them."""
	for flips in itertools.product((False, True), repeat=len(edges)):
		ends = [0] * nverts
		out = [(b, a) if f else (a, b) for (a, b), f in zip(edges, flips)]
		for a, b in out: ends[b] += 1
		if all(e % 2 for e in ends): return out
	raise SystemExit("no orientation")

def box_shape(hx, hy, hz):
	corners = [(sx * hx, sy * hy, sz * hz) for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)]
	edges = [(i, i ^ b) for i in range(8) for b in (1, 2, 4) if i < i ^ b]
	return [project_offset(c) for c in corners], orient(8, edges)

def turned(p, about_z, about_x):
	x, y, z = p
	cz, sz, cx, sx = math.cos(about_z), math.sin(about_z), math.cos(about_x), math.sin(about_x)
	x, y = x * cz - y * sz, x * sz + y * cz
	return x, y * cx - z * sx, y * sx + z * cx

def octa_shape(r):
	# It collides as a sphere, so any orientation is honest. Square-on, from this
	# camera, a corner sits on an edge and the XOR-drawn lines cancel; turned 70°
	# (searched for), every corner is 3 pixels from the edges it isn't on, pole up.
	v = [turned(p, math.radians(70), 0) for p in
		[(r, 0, 0), (-r, 0, 0), (0, r, 0), (0, -r, 0), (0, 0, r), (0, 0, -r)]]
	edges = [(a, b) for a in range(6) for b in range(a + 1, 6) if a // 2 != b // 2]
	return [project_offset(p) for p in v], orient(6, edges)

def polygon(points):
	return points, [(i, (i + 1) % len(points)) for i in range(len(points))]

def circle_shape(r, n=12):
	return polygon([(r * math.cos(2 * math.pi * (k + 0.5) / n), r * math.sin(2 * math.pi * (k + 0.5) / n)) for k in range(n)])

def capsule_shape(axis, half, r, n=6):
	"""Outline of a capsule seen from the camera: its spine's projection grown by r."""
	a = [0, 0, 0]
	a[axis] = half
	ax, ay = project_offset(a)
	t = math.atan2(ay, ax)
	pts = []
	for end, base in ((1, t - math.pi / 2), (-1, t + math.pi / 2)):
		for k in range(n + 1):
			ang = base + math.pi * k / n
			pts.append((end * ax + r * math.cos(ang), end * ay + r * math.sin(ang)))
	return polygon(pts)

BODIES = {   # the moving bodies' half extents and radii (mirrors bounce_scene.h's sizes)
	"box": ((0.5, 0.5, 0.5), 0),
	"pendulum": ((0, 0, 0.75), 0.4),
	"leash": ((0.9, 0, 0), 0.3),
	"octa": ((0, 0, 0), 0.5),  # a sphere, drawn as an octahedron
	"partner": ((0, 0, 0), 0.4),
	"bola": ((0, 0, 0), 0.35),
}

def body_shape(name):
	h, r = BODIES[name]
	if name == "octa": return octa_shape(r)
	if not r: return box_shape(*h)
	if any(h):
		axis = max(range(3), key=lambda k: h[k])
		return capsule_shape(axis, h[axis], r)
	return circle_shape(r)

SHAPES = [(name, body_shape(name)) for name in BODIES]

# -- static lines --------------------------------------------------------------------

def box_lines(lo, hi):
	corners = [(hi[0] if i & 1 else lo[0], hi[1] if i & 2 else lo[1], hi[2] if i & 4 else lo[2]) for i in range(8)]
	edges = orient(8, [(i, i ^ b) for i in range(8) for b in (1, 2, 4) if i < i ^ b])
	pts = [tuple(int(round(v)) for v in screen(c)) for c in corners]
	return [pts[a] + pts[b] for a, b in edges]

STATIC = box_lines((-3, -3, 0), (3, 3, 6)) + box_lines((-2.8, -2.8, 0), (-0.6, -0.6, 0.2))
for x0, y0, x1, y1 in STATIC:
	assert 0 <= min(x0, x1) and max(x0, x1) < W and 0 <= min(y0, y1) and max(y0, y1) < H

ANCHORS = [("pendulum_anchor", (1.5, 0, 6)), ("leash_anchor", (-1.5, -1, 6))]

# -- output ---------------------------------------------------------------------------------
out = []
p = out.append
p("// Generated by gen_render_tables.py: edit that and rerun it.")
p("#pragma once")
p("#include <stdint.h>")
p("")
p("namespace c64r {")
p("")
p("// camera, fixed12 raw: what it looks at, from how far, and its right / up / forward")
p("// axes (right has no z). Measuring from the target keeps the multiplies small.")
p(f"constexpr int32_t target_x = {raw(TARGET[0])}, target_y = {raw(TARGET[1])}, target_z = {raw(TARGET[2])};")
p(f"constexpr int32_t distance = {raw(DISTANCE)};")
p(f"constexpr int32_t right_x = {raw(RIGHT[0])}, right_y = {raw(RIGHT[1])};")
p(f"constexpr int32_t up_x = {raw(UP[0])}, up_y = {raw(UP[1])}, up_z = {raw(UP[2])};")
p(f"constexpr int32_t fwd_x = {raw(FWD[0])}, fwd_y = {raw(FWD[1])}, fwd_z = {raw(FWD[2])};")
p(f"constexpr int32_t center_x = {raw(CX)}, center_y = {raw(CY)}; // screen position of the view axis")
p("")
p(f"// depth Z picks entry (Z.raw - depth_0) >> 8 of the tables below (1/16 m a step)")
p(f"constexpr int32_t depth_0 = {raw(Z_LO)};")
p(f"constexpr uint8_t depth_steps = {NZ};")
p("// pixels per metre at each depth / 16, fixed12 raw (under 16, for the multiply's fast path)")
p("constexpr uint16_t pixels_per_metre_16[depth_steps] = {")
for i in range(0, NZ, 8): p("\t" + " ".join(f"{raw(v / 16)}," for v in inv[i:i + 8]))
p("};")
p("// outline scale at each depth, out of 256")
p("constexpr uint8_t outline_scale[depth_steps] = {")
for i in range(0, NZ, 16): p("\t" + " ".join(f"{v}," for v in SCALE[i:i + 16]))
p("};")
p("")
p("// Outlines: vertices in half pixels at scale 256 (x right, y down), edges as index pairs.")
p("struct outline { const int8_t * xy; const uint8_t * edges; uint8_t n_verts, n_edges; };")
for name, (verts, edges) in SHAPES:
	hp = [(round(2 * BASE * x), round(-2 * BASE * y)) for x, y in verts]
	assert all(-128 <= c <= 127 for v in hp for c in v), name
	p(f"constexpr int8_t {name}_xy[] = {{ {' '.join(f'{x}, {y},' for x, y in hp)} }};")
	p(f"constexpr uint8_t {name}_edges[] = {{ {' '.join(f'{a}, {b},' for a, b in edges)} }};")
	p(f"constexpr outline {name}_outline = {{ {name}_xy, {name}_edges, {len(verts)}, {len(edges)} }};")
# The other moving bodies as sprites (render.h): each outline drawn, at the middle of
# each of 8 scale buckets (bucket = (scale - 128) >> 4), into doubled sprites, a data
# pixel 2x2 screen pixels; the pendulum, too tall for one, is split over two. offsets:
# each sprite's top left, in screen pixels from the body's center.
SPRITE_BUCKETS = 8
SPRITE_SHAPES = [("octa", [(-22, -20)]), ("pendulum", [(-22, -42), (-22, 0)]), ("leash", [(-24, -20)]), ("box", [(-24, -21)])]

# A bucket's image need only fit the sizes its body can reach. Where each body's center
# can be: in the room with its collider clear of the walls, and the leash within its
# rope of the anchor (a hard limit in lite); mirrors bounce_scene.h. Its largest scale
# there, from the nearest depth step, less one step for a body pressed into a wall.
ROPES = {"leash": (dict(ANCHORS)["leash_anchor"], 3.0)}  # anchor, length

def scale_at(p):
	i = int(math.floor((cam(p)[2] - Z_LO) * 16))
	return SCALE[max(0, min(NZ - 1, i - 1))]

def largest_scale(name):
	h, r = BODIES[name]
	rope = ROPES.get(name)
	lo = [min(c[k] for c in ROOM) + h[k] + r for k in range(3)]
	hi = [max(c[k] for c in ROOM) - h[k] - r for k in range(3)]
	n = 60
	best = 0
	for i, j, k in itertools.product(range(n + 1), repeat=3):
		q = tuple(lo[a] + (hi[a] - lo[a]) * t / n for a, t in enumerate((i, j, k)))
		if rope and math.dist(q, rope[0]) > rope[1]: continue
		best = max(best, scale_at(q))
	return best

def line_pixels(x0, y0, x1, y1):
	dx, dy = abs(x1 - x0), abs(y1 - y0)
	n = max(dx, dy)
	return [(x0 + round((x1 - x0) * k / n), y0 + round((y1 - y0) * k / n)) for k in range(n + 1)] if n else [(x0, y0)]

def hull_edges(pts):
	"""The convex hull's edges: what's left of a shape at doubled pixels' resolution."""
	order = sorted(range(len(pts)), key=lambda i: pts[i])
	def half(seq):
		h = []
		for i in seq:
			while len(h) >= 2 and ((pts[h[-1]][0] - pts[h[-2]][0]) * (pts[i][1] - pts[h[-2]][1]) -
			                        (pts[h[-1]][1] - pts[h[-2]][1]) * (pts[i][0] - pts[h[-2]][0])) <= 0:
				h.pop()
			h.append(i)
		return h
	ring = half(order)[:-1] + half(order[::-1])[:-1]
	return [(ring[k], ring[(k + 1) % len(ring)]) for k in range(len(ring))]

def sprite_images(name, offsets, scale):
	"""The images at this scale, or None if the shape doesn't fit its sprites."""
	verts, edges = dict(SHAPES)[name]
	if name == "octa":  # its inner edges would only clutter it
		edges = hull_edges(verts)
	pts = [(round(2 * BASE * x * scale / 512), round(-2 * BASE * y * scale / 512)) for x, y in verts]
	images = [bytearray(63) for _ in offsets]
	for a, b in edges:
		for x, y in line_pixels(*pts[a], *pts[b]):
			placed = False
			for img, (ox, oy) in zip(images, offsets):
				c, r = (x - ox) // 2, (y - oy) // 2
				if 0 <= c < 24 and 0 <= r < 21:
					img[r * 3 + c // 8] |= 0x80 >> (c & 7)
					placed = True
			if not placed:
				return None
	return images

def bucket_images(name, offsets):
	"""Each bucket's images, at its middle scale, or for a body that can't get that
	big, its largest; and if those don't fit its sprites, the largest that does."""
	top = largest_scale(name)
	out = []
	for b in range(SPRITE_BUCKETS):
		want = min(128 + 16 * b + 8, max(top, 128 + 16 * b))
		s = want
		while not (images := sprite_images(name, offsets, s)): s -= 1
		if s < want and want <= top:
			print(f"{name}: bucket {b} drawn at scale {s}, not {want}: {100 * s / want:.0f}% of its size", file=sys.stderr)
		out.append(images)
	print(f"{name}: scale {top} at most", file=sys.stderr)
	return out

p("// The spheres drawn as sprites: their radii, in the same half pixels at scale 256")
for name in ("partner", "bola"):
	p(f"constexpr uint8_t {name}_radius_hp = {round(2 * BASE * BODIES[name][1])};")
p("")
p("// The other moving bodies' sprites, doubled: octa; pendulum top, bottom; leash; box;")
p("// each at the middle of each scale bucket, (scale - 128) >> 4.")
p(f"constexpr uint8_t sprite_buckets = {SPRITE_BUCKETS};")
images = [img for name, offsets in SPRITE_SHAPES for img in zip(*bucket_images(name, offsets))]
p(f"constexpr uint8_t sprite_shapes[{len(images)}][sprite_buckets][63] = {{")
for per_bucket in images:
	p("\t{")
	for img in per_bucket:
		p("\t\t{ " + " ".join(f"{v}," for v in img) + " },")
	p("\t},")
p("};")
p("// Their sprites' top lefts, in screen pixels from the body's center")
p("constexpr int8_t sprite_shape_offset[][2] = { " + " ".join(f"{{ {ox}, {oy} }}," for name, offsets in SPRITE_SHAPES for ox, oy in offsets) + " };")
p("")
p("// The room and the trigger pad, drawn once: x0, y0, x1, y1")
p(f"constexpr uint8_t n_static_lines = {len(STATIC)};")
p("constexpr uint8_t static_lines[] = {")
for l in STATIC: p("\t" + " ".join(f"{v}," for v in l))
p("};")
p("")
p("// Rope and spring anchors on the ceiling, on screen")
for name, a in ANCHORS:
	x, y = screen(a)
	p(f"constexpr uint8_t {name}_x = {int(round(x))}, {name}_y = {int(round(y))};")
p("")
p("} // namespace c64r")
print("\n".join(out))

print(f"F = {F:.1f} px at 1 m depth, depth {Z_LO:.2f}..{Z_HI:.2f} m ({NZ} steps), "
	f"{BASE:.1f} px/m at the nearest", file=sys.stderr)
